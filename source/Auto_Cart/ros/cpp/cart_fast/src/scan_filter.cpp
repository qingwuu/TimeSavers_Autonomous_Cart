// C++ version of ros/scan_filter.py (same topics, same rules; see that file for the why of each rule).
// For each /scan_<corner>: /scan_<corner>/filtered (thinned to 0.225 deg, 0.2-12 m, self-box and masks dropped,
// real cart: unconfirmed near points dropped as crosstalk), and /scan: the four merged around base_link.
// Written 2026-12-07 for CPU: the Python node used 27-39 % of a core on the Jetson, mostly message handling.
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>
#include <filesystem>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

namespace {
const std::vector<std::string> CORNERS = {"front_left", "front_right", "rear_left", "rear_right"};
constexpr double RANGE_MIN = 0.2, RANGE_MAX = 12.0;
const double STEP = 0.225 * M_PI / 180.0;
constexpr double BOX_X = 0.84, BOX_Y = 0.50;
constexpr double CROSSTALK_BAND = 0.6, CONFIRM_DIST = 0.10, MERGE_MAX_AGE = 0.3;
constexpr double NO_RETURN = RANGE_MAX + 1.0;

struct Pt { double x, y; };
struct Mount { double r00, r01, r10, r11, ox, oy; };
struct Mask { double lo, hi, cut; };

// points in a CONFIRM_DIST grid: nearest-within-CONFIRM_DIST lookups (what the Python KD-tree query does)
class Grid {
 public:
  void add(const Pt &p) { cells_[key(cell(p.x), cell(p.y))].push_back(p); }
  bool near(const Pt &p) const {
    long cx = cell(p.x), cy = cell(p.y);
    for (long dx = -1; dx <= 1; ++dx)
      for (long dy = -1; dy <= 1; ++dy) {
        auto it = cells_.find(key(cx + dx, cy + dy));
        if (it == cells_.end()) continue;
        for (const auto &q : it->second)
          if ((q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y) < CONFIRM_DIST * CONFIRM_DIST) return true;
      }
    return false;
  }
  bool empty() const { return cells_.empty(); }
 private:
  static long cell(double v) { return static_cast<long>(std::floor(v / CONFIRM_DIST)); }
  static long long key(long a, long b) { return (static_cast<long long>(a) << 32) ^ (b & 0xffffffffLL); }
  std::unordered_map<long long, std::vector<Pt>> cells_;
};
}  // namespace

class ScanFilter : public rclcpp::Node {
 public:
  ScanFilter() : Node("scan_filter"), tf_(get_clock()), tfl_(tf_) {
    const char *real = std::getenv("CART_REAL");
    real_ = real && std::string(real) == "1";
    std::filesystem::path masks = std::filesystem::path(MASKS_DIR) / "lidar_masks.yaml";
    if (std::filesystem::exists(masks)) {
      YAML::Node y = YAML::LoadFile(masks.string());
      std::string info;
      for (auto it = y.begin(); y.IsMap() && it != y.end(); ++it) {
        std::vector<Mask> v;
        for (const auto &m : it->second) v.push_back({m[0].as<double>(), m[1].as<double>(), m[2].as<double>()});
        if (!v.empty()) { masks_[it->first.as<std::string>()] = v; info += " " + it->first.as<std::string>(); }
      }
      RCLCPP_INFO(get_logger(), "lidar masks from lidar_masks.yaml:%s", info.c_str());
    }
    merged_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
    for (const auto &c : CORNERS) {
      pubs_[c] = create_publisher<sensor_msgs::msg::LaserScan>("scan_" + c + "/filtered", 10);
      subs_.push_back(create_subscription<sensor_msgs::msg::LaserScan>(
          "scan_" + c, rclcpp::SensorDataQoS(),
          [this, c](sensor_msgs::msg::LaserScan::UniquePtr m) { on_scan(c, std::move(m)); }));
    }
    RCLCPP_INFO(get_logger(), "Filtering the four corner scans (C++)%s", real_ ? ", crosstalk check on" : "");
  }

 private:
  bool mount(const std::string &frame, Mount &out) {
    auto it = mounts_.find(frame);
    if (it != mounts_.end()) { out = it->second; return true; }
    try {
      auto t = tf_.lookupTransform("base_link", frame, tf2::TimePointZero);
      double x = t.transform.rotation.x, y = t.transform.rotation.y, z = t.transform.rotation.z,
             w = t.transform.rotation.w;
      Mount m{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
              t.transform.translation.x, t.transform.translation.y};
      mounts_[frame] = m;
      out = m;
      RCLCPP_INFO(get_logger(), "%s mounted at [%.3f %.3f]", frame.c_str(), m.ox, m.oy);
      return true;
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for TF of %s: %s", frame.c_str(), e.what());
      return false;
    }
  }

  void on_scan(const std::string &corner, sensor_msgs::msg::LaserScan::UniquePtr msg) {
    Mount mt;
    if (!mount(msg->header.frame_id, mt)) return;
    int k = msg->angle_increment > 0 ? std::max(1, static_cast<int>(std::lround(STEP / msg->angle_increment))) : 1;
    std::vector<float> r;
    r.reserve(msg->ranges.size() / k + 1);
    for (size_t i = 0; i < msg->ranges.size(); i += k) r.push_back(msg->ranges[i]);
    double inc = msg->angle_increment * k;
    size_t n = r.size();
    std::vector<Pt> pts(n);
    std::vector<char> bad(n, 0);
    auto mit = masks_.find(corner);
    for (size_t i = 0; i < n; ++i) {
      double a = msg->angle_min + i * inc, ri = r[i];
      double lx = ri * std::cos(a), ly = ri * std::sin(a);
      pts[i] = {mt.r00 * lx + mt.r01 * ly + mt.ox, mt.r10 * lx + mt.r11 * ly + mt.oy};
      bool inside = std::fabs(pts[i].x) < BOX_X && std::fabs(pts[i].y) < BOX_Y;
      bad[i] = !std::isfinite(ri) || ri < RANGE_MIN || ri > RANGE_MAX || inside;
      if (!bad[i] && mit != masks_.end()) {
        double deg = std::fmod(a * 180.0 / M_PI, 360.0);
        if (deg < 0) deg += 360.0;
        for (const auto &m : mit->second) {
          bool in = (deg >= m.lo && deg <= m.hi) || (deg + 360 >= m.lo && deg + 360 <= m.hi) ||
                    (deg - 360 >= m.lo && deg - 360 <= m.hi);
          if (in && ri < m.cut) { bad[i] = 1; break; }
        }
      }
    }
    double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    if (real_) crosstalk(corner, stamp, pts, bad);
    std::vector<Pt> good;
    good.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      if (bad[i]) r[i] = std::numeric_limits<float>::infinity();
      else good.push_back(pts[i]);
    }
    latest_[corner] = {stamp, std::move(good)};

    auto header_stamp = msg->header.stamp;
    float scan_time = msg->scan_time;
    if (!msg->intensities.empty()) {
      std::vector<float> in;
      for (size_t i = 0; i < msg->intensities.size() && in.size() < n; i += k) in.push_back(msg->intensities[i]);
      msg->intensities = std::move(in);
    }
    msg->ranges = std::move(r);
    msg->angle_increment = inc;
    msg->angle_max = msg->angle_min + (static_cast<double>(n) - 1) * inc;
    msg->time_increment *= k;
    msg->range_min = RANGE_MIN;
    msg->range_max = RANGE_MAX;
    pubs_[corner]->publish(std::move(msg));
    if (stamp - last_merge_ >= 0.07) publish_merged(header_stamp, stamp, inc, scan_time);
  }

  void crosstalk(const std::string &corner, double stamp, const std::vector<Pt> &pts, std::vector<char> &bad) {
    std::vector<size_t> idx;
    std::vector<Pt> near_pts;
    for (size_t i = 0; i < pts.size(); ++i)
      if (!bad[i] && std::fabs(pts[i].x) < BOX_X + CROSSTALK_BAND && std::fabs(pts[i].y) < BOX_Y + CROSSTALK_BAND) {
        idx.push_back(i);
        near_pts.push_back(pts[i]);
      }
    // references: the other lidars' latest near points and this lidar's previous scan (before the update below)
    Grid ref;
    for (const auto &kv : near_)
      if (std::fabs(stamp - kv.second.first) <= MERGE_MAX_AGE)
        for (const auto &p : kv.second.second) ref.add(p);
    near_[corner] = {stamp, near_pts};
    long dropped = 0;
    for (size_t j = 0; j < idx.size(); ++j)
      if (ref.empty() || !ref.near(near_pts[j])) { bad[idx[j]] = 1; ++dropped; }
    if (dropped) {
      total_dropped_ += dropped;
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                           "%s: dropped %ld unconfirmed point(s) near the cart (crosstalk?); %ld so far",
                           corner.c_str(), dropped, total_dropped_);
    }
  }

  void publish_merged(const builtin_interfaces::msg::Time &header_stamp, double now, double inc, float scan_time) {
    std::string stale;
    for (const auto &c : CORNERS) {
      auto it = latest_.find(c);
      if (it == latest_.end() || now - it->second.first > MERGE_MAX_AGE) stale += (stale.empty() ? "" : ", ") + c;
    }
    if (!stale.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no merged /scan: no fresh data from %s",
                           stale.c_str());
      return;
    }
    last_merge_ = now;
    int n = static_cast<int>(std::lround(2 * M_PI / inc));
    std::vector<float> ranges(n, std::numeric_limits<float>::infinity());
    for (const auto &kv : latest_)
      for (const auto &p : kv.second.second) {
        float d = static_cast<float>(std::hypot(p.x, p.y));
        long i = std::lrint((std::atan2(p.y, p.x) + M_PI) / inc) % n;
        if (i < 0) i += n;
        if (d < ranges[i]) ranges[i] = d;
      }
    for (auto &v : ranges)
      if (!std::isfinite(v)) v = NO_RETURN;
    auto out = std::make_unique<sensor_msgs::msg::LaserScan>();
    out->header.stamp = header_stamp;
    out->header.frame_id = "base_link";
    out->angle_min = -M_PI;
    out->angle_increment = 2 * M_PI / n;
    out->angle_max = out->angle_min + (n - 1) * out->angle_increment;
    out->scan_time = scan_time;
    out->range_min = std::min(BOX_X, BOX_Y);
    out->range_max = NO_RETURN + std::hypot(BOX_X, BOX_Y);
    out->ranges = std::move(ranges);
    merged_pub_->publish(std::move(out));
  }

  bool real_ = false;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tfl_;
  std::map<std::string, Mount> mounts_;
  std::map<std::string, std::vector<Mask>> masks_;
  std::map<std::string, std::pair<double, std::vector<Pt>>> latest_, near_;
  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr> pubs_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr merged_pub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> subs_;
  double last_merge_ = 0.0;
  long total_dropped_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanFilter>());
  rclcpp::shutdown();
  return 0;
}

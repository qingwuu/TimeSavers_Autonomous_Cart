// C++ version of ros/camera_persist.py (same topics, parameters and rules; the why of each rule is in that file).
//   /camera/depth/color/points -> /camera/depth/marks (points seen in 3 of the last 4 frames, 0.12-2 m up),
//   /camera/depth/clear (the raw cloud + clearing rays for brief marks), /camera/blocked ("" or why).
// Written 2026-12-07 for CPU: the Python node used 38-84 % of a core on the Jetson and fell behind the camera.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace {
constexpr double PATH_HALF = 0.52;
constexpr double VIEW_H = 43.0 * M_PI / 180.0, VIEW_V = 28.5 * M_PI / 180.0;
constexpr int64_t OFFSET = 1 << 20;
constexpr double FLOOR_LOW = -0.5, FLOOR_HIGH = 0.08;
constexpr double WALL_MATCH = 0.15, WALL_SPAN = 0.6, SCAN_FRESH = 0.5;
constexpr double CLEAR_EVERY = 0.5;
constexpr double NEAR_HOLD = 3.0;   // s: max all-motion hold for near points the lidars also see
constexpr size_t MAX_RAYS = 300;

struct V3 { float x, y, z; };
struct M3 {  // rotation + origin: p' = R p + o
  double r[3][3]; double o[3];
  V3 apply(const V3 &p) const {
    return {static_cast<float>(r[0][0] * p.x + r[0][1] * p.y + r[0][2] * p.z + o[0]),
            static_cast<float>(r[1][0] * p.x + r[1][1] * p.y + r[1][2] * p.z + o[1]),
            static_cast<float>(r[2][0] * p.x + r[2][1] * p.y + r[2][2] * p.z + o[2])};
  }
  V3 inverse(const V3 &p) const {  // R^T (p - o)
    double d[3] = {p.x - o[0], p.y - o[1], p.z - o[2]};
    return {static_cast<float>(r[0][0] * d[0] + r[1][0] * d[1] + r[2][0] * d[2]),
            static_cast<float>(r[0][1] * d[0] + r[1][1] * d[1] + r[2][1] * d[2]),
            static_cast<float>(r[0][2] * d[0] + r[1][2] * d[1] + r[2][2] * d[2])};
  }
};

M3 from_tf(const geometry_msgs::msg::TransformStamped &t) {
  double x = t.transform.rotation.x, y = t.transform.rotation.y, z = t.transform.rotation.z, w = t.transform.rotation.w;
  M3 m{{{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
        {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
        {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}},
       {t.transform.translation.x, t.transform.translation.y, t.transform.translation.z}};
  return m;
}

int64_t voxel_key(double x, double y, double z, double voxel) {
  int64_t a = static_cast<int64_t>(std::floor(x / voxel)) + OFFSET, b = static_cast<int64_t>(std::floor(y / voxel)) + OFFSET,
          c = static_cast<int64_t>(std::floor(z / voxel)) + OFFSET;
  return (a << 42) | (b << 21) | c;
}
V3 voxel_centre(int64_t k, double voxel) {
  const int64_t m = (1 << 21) - 1;
  return {static_cast<float>((((k >> 42) & m) - OFFSET + 0.5) * voxel),
          static_cast<float>((((k >> 21) & m) - OFFSET + 0.5) * voxel),
          static_cast<float>(((k & m) - OFFSET + 0.5) * voxel)};
}

double median(std::deque<double> d) {
  std::sort(d.begin(), d.end());
  size_t n = d.size();
  return n % 2 ? d[n / 2] : 0.5 * (d[n / 2 - 1] + d[n / 2]);
}

// is the camera's view blocked? (BlockCheck in the Python file)
struct BlockCheck {
  double near_range, blind_count, floor_frac, sparse_frac = 0.6, relearn_s = 5.0;
  int near_points;
  size_t history = 45;
  std::deque<double> counts, floors;
  bool floor_held = false;
  double floor_since = 0.0;

  std::string check(size_t n, double near_min, int near_count, long floor, double now) {
    char buf[200];
    if (near_count >= near_points) {
      snprintf(buf, sizeof buf, "something %.2f m from the camera, in front of the cart", near_min);
      return buf;
    }
    double usual = counts.size() >= 5 ? median(counts) : 0.0;
    if (usual > 0 && n < blind_count * usual) {
      snprintf(buf, sizeof buf, "camera covered or blind (%zu points with depth instead of about %.0f)", n, usual);
      return buf;
    }
    double usual_floor = floors.size() >= 5 ? median(floors) : 0.0;
    if (floor >= 0 && usual_floor >= 50 && floor < floor_frac * usual_floor && usual > 0 && n < sparse_frac * usual) {
      if (!floor_held) { floor_held = true; floor_since = now; }
      if (now - floor_since < relearn_s) {
        snprintf(buf, sizeof buf, "the floor in front is hidden (%ld floor points instead of about %.0f) and the view "
                 "is sparse (%zu points instead of about %.0f)", floor, usual_floor, n, usual);
        return buf;
      }
    }
    floor_held = false;
    counts.push_back(n);
    if (counts.size() > history) counts.pop_front();
    if (floor >= 0) {
      floors.push_back(floor);
      if (floors.size() > history) floors.pop_front();
    }
    return "";
  }
};

struct Entry { int frames; double last; int sends; };
}  // namespace

class CameraPersist : public rclcpp::Node {
 public:
  CameraPersist() : Node("camera_persist"), tf_(get_clock()), tfl_(tf_) {
    auto in = declare_parameter<std::string>("input", "/camera/depth/color/points");
    auto out = declare_parameter<std::string>("output", "/camera/depth/marks");
    fixed_ = declare_parameter<std::string>("fixed_frame", "odom");
    voxel_ = declare_parameter<double>("voxel", 0.05);
    hits_ = declare_parameter<int>("hits", 3);
    window_ = declare_parameter<int>("window", 4);
    min_z_ = declare_parameter<double>("min_z", 0.12);
    max_z_ = declare_parameter<double>("max_z", 2.0);
    max_range_ = declare_parameter<double>("max_range", 3.2);
    min_range_ = declare_parameter<double>("min_range", 0.45);
    block_.near_range = declare_parameter<double>("near_range", 0.45);
    block_.near_points = declare_parameter<int>("near_points", 30);
    block_.blind_count = declare_parameter<double>("blind_count", 0.25);
    block_.floor_frac = declare_parameter<double>("floor_frac", 0.4);
    auto blocked_out = declare_parameter<std::string>("blocked_output", "/camera/blocked");
    auto clear_out = declare_parameter<std::string>("clear_output", "/camera/depth/clear");
    brief_ = declare_parameter<int>("brief_frames", 10);
    expire_ = declare_parameter<double>("expire_s", 3.0);
    blocked_pub_ = create_publisher<std_msgs::msg::String>(blocked_out, 10);
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(out, rclcpp::SensorDataQoS());
    clear_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(clear_out, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        in, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { on_cloud(*m); });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { on_scan(*m); });
    timer_ = create_wall_timer(std::chrono::seconds(30), [this] { report(); });
    RCLCPP_INFO(get_logger(), "camera_persist (C++) on %s", in.c_str());
  }

 private:
  static double mono() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void on_scan(const sensor_msgs::msg::LaserScan &m) {
    lidar_.clear();
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      float r = m.ranges[i];
      if (!std::isfinite(r) || r <= 0.05f || r >= 3.0f) continue;
      double a = m.angle_min + m.angle_increment * i;
      lidar_.push_back({r * std::cos(a), r * std::sin(a)});
    }
    lidar_t_ = mono();
  }

  // do the lidars see something WALL_SPAN or wider under these near points (base_link xy)? (lidar_wall in Python)
  // wall: the lidars see something WALL_SPAN or wider under the near points; seen: they see anything there (3+ points)
  bool lidar_wall(const std::vector<std::pair<double, double>> &near, bool *seen = nullptr) const {
    if (seen) *seen = false;
    if (near.empty() || lidar_.empty()) return false;
    size_t step = near.size() > 400 ? near.size() / 400 + 1 : 1;
    double lox = 1e9, loy = 1e9, hix = -1e9, hiy = -1e9;
    for (size_t i = 0; i < near.size(); i += step) {
      lox = std::min(lox, near[i].first); hix = std::max(hix, near[i].first);
      loy = std::min(loy, near[i].second); hiy = std::max(hiy, near[i].second);
    }
    std::vector<std::pair<double, double>> under;
    for (const auto &l : lidar_) {
      if (l.first < lox - WALL_MATCH || l.first > hix + WALL_MATCH || l.second < loy - WALL_MATCH ||
          l.second > hiy + WALL_MATCH) continue;
      for (size_t i = 0; i < near.size(); i += step)
        if (std::hypot(l.first - near[i].first, l.second - near[i].second) < WALL_MATCH) { under.push_back(l); break; }
    }
    if (under.size() < 3) return false;
    if (seen) *seen = true;
    double mx = 1e9, my = 1e9, Mx = -1e9, My = -1e9, far0 = 0;
    for (const auto &u : under) {
      mx = std::min(mx, u.first); Mx = std::max(Mx, u.first); my = std::min(my, u.second); My = std::max(My, u.second);
      far0 = std::max(far0, std::hypot(u.first - under[0].first, u.second - under[0].second));
    }
    return far0 >= WALL_SPAN / 2 && std::hypot(Mx - mx, My - my) >= WALL_SPAN;
  }

  sensor_msgs::msg::PointCloud2::UniquePtr cloud(const std_msgs::msg::Header &h, const std::vector<V3> &pts) {
    auto c = std::make_unique<sensor_msgs::msg::PointCloud2>();
    c->header = h;
    c->height = 1;
    c->width = pts.size();
    const char *names[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      sensor_msgs::msg::PointField f;
      f.name = names[i]; f.offset = 4 * i; f.datatype = sensor_msgs::msg::PointField::FLOAT32; f.count = 1;
      c->fields.push_back(f);
    }
    c->is_bigendian = false;
    c->point_step = 12;
    c->row_step = 12 * pts.size();
    c->is_dense = true;
    c->data.resize(c->row_step);
    if (!pts.empty()) std::memcpy(c->data.data(), pts.data(), c->row_step);
    return c;
  }

  void publish_blocked(const std::string &why) {
    std_msgs::msg::String s;
    s.data = why;
    blocked_pub_->publish(s);
    if (!why.empty() && was_blocked_.empty()) RCLCPP_WARN(get_logger(), "camera view blocked: %s", why.c_str());
    else if (!was_blocked_.empty() && why.empty()) RCLCPP_INFO(get_logger(), "camera view clear again");
    was_blocked_ = why;
  }

  void report() {
    if (!frames_ && covered_)
      RCLCPP_WARN(get_logger(), "all %ld frames of the last 30 s blocked: %s", covered_, was_blocked_.c_str());
    if (frames_) {
      std::string extra;
      if (covered_) extra += "; " + std::to_string(covered_) + " frames blocked (not marked)";
      if (cleared_) extra += "; " + std::to_string(cleared_) + " clearing rays for brief marks";
      RCLCPP_INFO(get_logger(), "%ld frames: %ld of %ld high points passed (%.0f %%)%s", frames_, passed_, seen_pts_,
                  100.0 * passed_ / std::max<long>(seen_pts_, 1), extra.c_str());
    }
    frames_ = passed_ = seen_pts_ = covered_ = cleared_ = 0;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2 &msg) {
    int ox = -1, oy = -1, oz = -1;
    for (const auto &f : msg.fields) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) continue;
      if (f.name == "x") ox = f.offset; else if (f.name == "y") oy = f.offset; else if (f.name == "z") oz = f.offset;
    }
    if (ox < 0 || oy < 0 || oz < 0) return;
    std::vector<V3> raw;
    raw.reserve(msg.width * msg.height);
    const uint8_t *d = msg.data.data();
    size_t n_all = static_cast<size_t>(msg.width) * msg.height;
    for (size_t i = 0; i < n_all; ++i) {
      const uint8_t *p = d + i * msg.point_step;
      V3 v;
      std::memcpy(&v.x, p + ox, 4); std::memcpy(&v.y, p + oy, 4); std::memcpy(&v.z, p + oz, 4);
      if (std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)) raw.push_back(v);
    }
    const size_t n = raw.size();
    std::vector<float> dist(n);
    for (size_t i = 0; i < n; ++i) dist[i] = std::sqrt(raw[i].x * raw[i].x + raw[i].y * raw[i].y + raw[i].z * raw[i].z);

    bool have_t = false;
    M3 T{};
    try {
      T = from_tf(tf_.lookupTransform(fixed_, msg.header.frame_id, rclcpp::Time(msg.header.stamp)));
      have_t = true;
    } catch (const std::exception &) {
      try {
        T = from_tf(tf_.lookupTransform(fixed_, msg.header.frame_id, tf2::TimePointZero));
        have_t = true;
      } catch (const std::exception &e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                             "no %s <- %s transform (%s); passing the camera points on unfiltered", fixed_.c_str(),
                             msg.header.frame_id.c_str(), e.what());
      }
    }
    // the near test: points closer than near_range in the cart's path (base_link), unless a wall the lidars see
    int near_count = 0;
    double near_min = 1e9;
    bool have_base = cam_base_ok_;
    if (!have_base) {
      try {
        cam_base_ = from_tf(tf_.lookupTransform("base_link", msg.header.frame_id, tf2::TimePointZero));
        cam_base_ok_ = have_base = true;
      } catch (const std::exception &) {}
    }
    std::vector<std::pair<double, double>> near_xy;
    for (size_t i = 0; i < n; ++i) {
      if (have_base) {
        if (dist[i] >= block_.near_range) continue;
        V3 b = cam_base_.apply(raw[i]);
        if (!(std::fabs(b.y) < PATH_HALF && b.z > 0.05 && b.x > 0.0)) continue;
        near_xy.push_back({b.x, b.y});
      } else if (dist[i] >= block_.near_range) {
        continue;
      }
      ++near_count;
      near_min = std::min<double>(near_min, dist[i]);
    }
    if (have_base && near_count >= block_.near_points && mono() - lidar_t_ < SCAN_FRESH) {
      bool seen = false;
      if (lidar_wall(near_xy, &seen)) {
        near_count = 0;  // a wall the lidars see: theirs to handle
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                             "near points are a wall the lidars see: not holding all motion for it");
      } else if (seen) {
        // something narrower the lidars also see (a post, a chair, someone standing still): hold all motion for
        // NEAR_HOLD s, then leave it to the lidar stops (no driving into it; turning / backing away allowed).
        // Before (2026-12-07, run explore_20261207_1920) a narrow thing 0.38 m from the lens held the cart for good.
        if (near_seen_since_ < 0) near_seen_since_ = mono();
        if (mono() - near_seen_since_ > NEAR_HOLD) {
          near_count = 0;
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                               "something the lidars also see has stayed %.0f s at the camera: leaving it to the "
                               "lidar stops", NEAR_HOLD);
        }
      } else {
        near_seen_since_ = -1.0;
      }
    } else {
      near_seen_since_ = -1.0;
    }
    std::vector<V3> fixed_all;
    long floor = -1;
    if (have_t) {
      fixed_all.resize(n);
      floor = 0;
      for (size_t i = 0; i < n; ++i) {
        V3 f = T.apply(raw[i]);
        fixed_all[i] = f;
        double flat = std::hypot(f.x - T.o[0], f.y - T.o[1]);
        if (f.z > FLOOR_LOW && f.z < FLOOR_HIGH && flat > 0.9 && flat < 3.0) ++floor;
      }
    }
    double now = mono();
    std::string why = n ? block_.check(n, near_min, near_count, floor, now) : "camera blind (no points with depth)";
    publish_blocked(why);
    if (!why.empty()) {
      ++covered_;
      history_.clear();
      pub_->publish(cloud(msg.header, {}));
      clear_pub_->publish(cloud(msg.header, raw));
      return;
    }
    if (!have_t) {
      std::vector<V3> pts;
      for (size_t i = 0; i < n; ++i)
        if (dist[i] < max_range_ && dist[i] >= min_range_) pts.push_back(raw[i]);
      pub_->publish(cloud(msg.header, pts));
      clear_pub_->publish(cloud(msg.header, raw));
      return;
    }
    // high points in range, and their voxels (fixed frame)
    std::vector<size_t> high;
    std::vector<int64_t> keys;
    for (size_t i = 0; i < n; ++i) {
      if (!(dist[i] < max_range_ && dist[i] >= min_range_)) continue;
      const V3 &f = fixed_all[i];
      if (f.z < min_z_ || f.z > max_z_) continue;
      high.push_back(i);
      keys.push_back(voxel_key(f.x, f.y, f.z, voxel_));
    }
    std::vector<int64_t> uniq(keys);
    std::sort(uniq.begin(), uniq.end());
    uniq.erase(std::unique(uniq.begin(), uniq.end()), uniq.end());
    std::vector<int> count(uniq.size(), 1);
    for (const auto &old : history_)
      for (size_t j = 0; j < uniq.size(); ++j)
        if (std::binary_search(old.begin(), old.end(), uniq[j])) ++count[j];
    history_.push_back(uniq);
    while (history_.size() > static_cast<size_t>(window_ - 1)) history_.pop_front();
    std::vector<V3> out;
    std::vector<int64_t> kept_keys;
    for (size_t h = 0; h < high.size(); ++h) {
      size_t j = std::lower_bound(uniq.begin(), uniq.end(), keys[h]) - uniq.begin();
      if (count[j] >= hits_) {
        out.push_back(raw[high[h]]);
        kept_keys.push_back(keys[h]);
      }
    }
    // remember what was passed on (Memory.note: once per voxel per frame)
    std::sort(kept_keys.begin(), kept_keys.end());
    kept_keys.erase(std::unique(kept_keys.begin(), kept_keys.end()), kept_keys.end());
    for (int64_t k : kept_keys) {
      auto it = seen_.find(k);
      if (it == seen_.end()) seen_[k] = {1, now, 0};
      else { it->second.frames++; it->second.last = now; it->second.sends = 0; }
    }
    std::vector<V3> clear = raw;
    if (now - last_clear_ >= CLEAR_EVERY) {
      last_clear_ = now;
      auto ends = clearing_points(T, msg.header.frame_id.find("optical") != std::string::npos, now);
      cleared_ += ends.size();
      for (const auto &e : ends) clear.push_back(T.inverse(e));
    }
    clear_pub_->publish(cloud(msg.header, clear));
    ++frames_;
    seen_pts_add(high.size(), out.size());
    pub_->publish(cloud(msg.header, out));
  }

  void seen_pts_add(size_t seen, size_t passed) { seen_pts_ += seen; passed_ += passed; }

  bool in_view(const M3 &T, bool optical, const V3 &c) const {
    V3 p = T.inverse(c);
    double fwd = optical ? p.z : p.x, side = optical ? p.x : p.y, up = optical ? -p.y : p.z;
    double r = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    return fwd > 0 && std::fabs(std::atan2(side, fwd)) < VIEW_H && std::fabs(std::atan2(up, fwd)) < VIEW_V &&
           r > min_range_ && r < max_range_;
  }

  // points just behind each expired brief voxel inside the view, on the line from the camera (Memory.clearing_points)
  std::vector<V3> clearing_points(const M3 &T, bool optical, double now, double behind = 0.15) {
    if (now - last_sweep_ > 10.0) {
      last_sweep_ = now;
      for (auto it = seen_.begin(); it != seen_.end();)
        it = now - it->second.last > 900.0 ? seen_.erase(it) : std::next(it);
    }
    std::vector<int64_t> due;
    for (const auto &kv : seen_) {
      if (kv.second.frames < brief_ && now - kv.second.last > expire_ &&
          in_view(T, optical, voxel_centre(kv.first, voxel_))) {
        due.push_back(kv.first);
        if (due.size() >= MAX_RAYS) break;
      }
    }
    std::vector<V3> ends;
    if (due.empty()) return ends;
    std::vector<int64_t> long_seen;
    for (const auto &kv : seen_)
      if (kv.second.frames >= brief_) long_seen.push_back(kv.first);
    std::sort(long_seen.begin(), long_seen.end());
    std::vector<int64_t> off;
    for (int64_t dx = -1; dx <= 1; ++dx)
      for (int64_t dy = -1; dy <= 1; ++dy)
        for (int64_t dz = -2; dz <= 2; ++dz) off.push_back(dx * (int64_t(1) << 42) + dy * (int64_t(1) << 21) + dz);
    V3 org{static_cast<float>(T.o[0]), static_cast<float>(T.o[1]), static_cast<float>(T.o[2])};
    for (int64_t k : due) {
      V3 c = voxel_centre(k, voxel_);
      double dx = c.x - org.x, dy = c.y - org.y, dz = c.z - org.z;
      double len = std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 1e-6);
      double ux = dx / len, uy = dy / len, uz = dz / len;
      bool ok = true;
      if (!long_seen.empty()) {
        for (double t = 0.0; ok && t < len + behind; t += voxel_ / 2) {
          int64_t kk = voxel_key(org.x + ux * t, org.y + uy * t, org.z + uz * t, voxel_);
          for (int64_t o : off)
            if (std::binary_search(long_seen.begin(), long_seen.end(), kk + o)) { ok = false; break; }
        }
      }
      auto &e = seen_[k];
      e.sends++;
      if (ok) ends.push_back({static_cast<float>(c.x + ux * behind), static_cast<float>(c.y + uy * behind),
                              static_cast<float>(c.z + uz * behind)});
      if (e.sends >= 5 || !ok) seen_.erase(k);
    }
    return ends;
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tfl_;
  std::string fixed_;
  double voxel_, min_z_, max_z_, max_range_, min_range_, expire_;
  int hits_, window_, brief_;
  BlockCheck block_{};
  M3 cam_base_{};
  bool cam_base_ok_ = false;
  std::deque<std::vector<int64_t>> history_;
  std::unordered_map<int64_t, Entry> seen_;
  std::vector<std::pair<double, double>> lidar_;
  double near_seen_since_ = -1.0;
  double lidar_t_ = -1e9, last_clear_ = -1e9, last_sweep_ = -1e9;
  std::string was_blocked_;
  long frames_ = 0, passed_ = 0, seen_pts_ = 0, covered_ = 0, cleared_ = 0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr blocked_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_, clear_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  // real cart: wall clock (CART_REAL=1); the sim uses /clock (as the Python node)
  const char *real = std::getenv("CART_REAL");
  bool sim = !(real && std::string(real) == "1");
  std::vector<std::string> args(argv, argv + argc);
  args.insert(args.end(), {"--ros-args", "-p", std::string("use_sim_time:=") + (sim ? "true" : "false")});
  std::vector<const char *> cargs;
  for (auto &a : args) cargs.push_back(a.c_str());
  rclcpp::init(static_cast<int>(cargs.size()), cargs.data());
  rclcpp::spin(std::make_shared<CameraPersist>());
  rclcpp::shutdown();
  return 0;
}

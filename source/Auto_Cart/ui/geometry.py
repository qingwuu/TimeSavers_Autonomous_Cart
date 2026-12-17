"""Map, cart footprint, planning and parking-spot selection for the UI draft.

Pure Python + numpy, no ROS. The same functions can later run inside the ROS
parking node, fed with the Nav2 global costmap instead of a map file.
"""
import base64
import heapq
import math
import os

import numpy as np

# ---- Cart geometry (from Full Assembly.STEP) --------------------------------
# base_link = ground point under the drive-axle midpoint, x forward, y left.
# Front is not decided yet: flip FRONT/REAR if the camera goes on the other end.
FRONT, REAR, HALF_W = 0.732, 0.787, 0.380
PADDING = 0.05                      # covers caster swing (up to ~48 mm)
ROT_RADIUS = math.hypot(max(FRONT, REAR), HALF_W)   # 0.874 m sweep when turning in place
LIDARS = [(0.680, 0.331), (0.680, -0.331), (-0.735, 0.331), (-0.735, -0.331)]

# ---- Planning / decision parameters -----------------------------------------
PLAN_INFLATE = 0.36     # the drive-axle midpoint must stay this far from obstacles while driving
SEARCH_R_MAX = 1.5      # look for a replacement parking spot up to this far from the chosen point
SEARCH_R_STEP = 0.1
W_DIST, W_YAW, W_COST = 1.0, 0.3, 0.3

FREE, OCC, UNKNOWN = 0, 100, -1
SQ2 = math.sqrt(2.0)


class Grid:
    """Occupancy grid, row 0 = lowest y (same layout as nav_msgs/OccupancyGrid)."""

    def __init__(self, data, res, origin):
        self.data = data.astype(np.int8)
        self.res = float(res)
        self.ox, self.oy = float(origin[0]), float(origin[1])
        self.h, self.w = self.data.shape

    def cell(self, x, y):
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def center(self, i, j):
        return self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res

    def inside(self, i, j):
        return 0 <= i < self.w and 0 <= j < self.h

    def to_msg(self):
        raw = self.data.astype(np.uint8).tobytes()          # -1 becomes 255
        return {"resolution": self.res, "origin": [self.ox, self.oy],
                "width": self.w, "height": self.h,
                "data_b64": base64.b64encode(raw).decode("ascii")}


def load_map_yaml(path):
    """Load a map_server / slam_toolbox map (.yaml + .pgm) without extra dependencies."""
    meta = {}
    with open(path) as f:
        for line in f:
            if ":" in line:
                k, v = line.split(":", 1)
                meta[k.strip()] = v.strip()
    img_path = os.path.join(os.path.dirname(path), meta["image"])
    origin = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
    res = float(meta["resolution"])
    negate = int(meta.get("negate", 0))
    occ_t, free_t = float(meta.get("occupied_thresh", 0.65)), float(meta.get("free_thresh", 0.25))

    with open(img_path, "rb") as f:
        raw = f.read()
    # Binary PGM (P5) header: magic, width, height, maxval, then pixels.
    tokens, pos = [], 0
    while len(tokens) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b"#":
            pos = raw.index(b"\n", pos) + 1
            continue
        end = pos
        while not raw[end:end + 1].isspace():
            end += 1
        tokens.append(raw[pos:end])
        pos = end
    assert tokens[0] == b"P5", "only binary PGM maps are supported"
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    px = np.frombuffer(raw[pos + 1:pos + 1 + w * h], np.uint8).reshape(h, w).astype(float) / maxval

    p = px if negate else 1.0 - px                       # probability of occupied
    data = np.full((h, w), UNKNOWN, np.int8)
    data[p > occ_t] = OCC
    data[p < free_t] = FREE
    if meta.get("mode", "trinary") == "trinary":
        # map_saver writes unknown as exactly 205, which would otherwise pass free_thresh 0.25.
        pix = np.frombuffer(raw[pos + 1:pos + 1 + w * h], np.uint8).reshape(h, w)
        data[pix == 205] = UNKNOWN
    return Grid(np.flipud(data), res, origin)            # image row 0 is the top (max y)


def remove_specks(grid, max_cells):
    """Clear isolated occupied blobs of at most max_cells cells (scan noise, chair legs, ...).

    Real maps from slam_toolbox are full of 1-5 cell specks. Inflated by the cart's size they
    block most of the floor, so the map should be cleaned before Nav2 uses it as a static layer.
    Returns (new grid, number of blobs removed).
    """
    data = grid.data.copy()
    occ = data == OCC
    seen = np.zeros_like(occ)
    H, W = occ.shape
    removed = 0
    for j0, i0 in zip(*np.nonzero(occ)):
        if seen[j0, i0]:
            continue
        stack, blob = [(j0, i0)], []
        seen[j0, i0] = True
        while stack:
            j, i = stack.pop()
            blob.append((j, i))
            for dj in (-1, 0, 1):
                for di in (-1, 0, 1):
                    a, b = j + dj, i + di
                    if 0 <= a < H and 0 <= b < W and occ[a, b] and not seen[a, b]:
                        seen[a, b] = True
                        stack.append((a, b))
        if len(blob) <= max_cells:
            removed += 1
            for j, i in blob:
                data[j, i] = FREE
    return Grid(data, grid.res, (grid.ox, grid.oy)), removed


def downsample(grid, factor):
    """Coarser grid for planning: occupied if any cell is, free if any cell is free."""
    if factor <= 1:
        return grid
    h, w = grid.h // factor * factor, grid.w // factor * factor
    blocks = grid.data[:h, :w].reshape(h // factor, factor, w // factor, factor)
    occ = (blocks == OCC).any(axis=(1, 3))
    free = (blocks == FREE).any(axis=(1, 3))
    out = np.full(occ.shape, UNKNOWN, np.int8)
    out[free] = FREE
    out[occ] = OCC
    return Grid(out, grid.res * factor, (grid.ox, grid.oy))


def dilate(mask, r):
    out = mask.copy()
    H, W = mask.shape
    for dj in range(-r, r + 1):
        for di in range(-r, r + 1):
            if di * di + dj * dj > r * r or (di == 0 and dj == 0):
                continue
            src = mask[max(dj, 0):H + min(dj, 0), max(di, 0):W + min(di, 0)]
            out[max(-dj, 0):H + min(-dj, 0), max(-di, 0):W + min(-di, 0)] |= src
    return out


def _footprint_points(step=0.05, pad=PADDING):
    xs = np.linspace(-REAR - pad, FRONT + pad, int(math.ceil((FRONT + REAR + 2 * pad) / step)) + 1)
    ys = np.linspace(-HALF_W - pad, HALF_W + pad, int(math.ceil((2 * HALF_W + 2 * pad) / step)) + 1)
    return np.array([(x, y) for x in xs for y in ys])


FOOTPRINT_PTS = _footprint_points()


def _disk_points(radius, step=0.05):
    pts = [(0.0, 0.0)]
    r = step
    while r <= radius + 1e-9:
        n = max(8, int(2 * math.pi * r / step))
        pts += [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]
        r += step
    return np.array(pts)


ROT_DISK_PTS = _disk_points(ROT_RADIUS + 0.03)


class World:
    """Planning grid plus temporary obstacles (people, boxes) reported by the lidars."""

    def __init__(self, grid):
        self.grid = grid
        self.boxes = []                 # temporary obstacles: (x0, y0, x1, y1)
        self.rebuild()

    def rebuild(self):
        g = self.grid
        occ = (g.data == OCC) | (g.data == UNKNOWN)
        for x0, y0, x1, y1 in self.boxes:
            i0, j0 = g.cell(x0, y0)
            i1, j1 = g.cell(x1, y1)
            occ[max(j0, 0):max(j1 + 1, 0), max(i0, 0):max(i1 + 1, 0)] = True
        r = lambda m: max(1, int(math.ceil(m / g.res)))
        cost = np.zeros(occ.shape, np.int16)
        cost[dilate(occ, r(0.70))] = 10
        cost[dilate(occ, r(0.35))] = 40
        cost[dilate(occ, r(0.15))] = 70
        cost[occ] = 100
        plan_block = dilate(occ, r(PLAN_INFLATE))
        # Swap in all at once so readers never see a half-built world.
        self.lethal, self.cost, self.plan_block = occ, cost, plan_block
        self.plan_block_list = plan_block.flatten().tolist()
        self.step_cost_list = (1.0 + cost.astype(float) / 20.0).flatten().tolist()

    def _cells(self, pts, x, y, yaw):
        g = self.grid
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * pts[:, 0] - s * pts[:, 1]
        wy = y + s * pts[:, 0] + c * pts[:, 1]
        i = np.floor((wx - g.ox) / g.res).astype(int)
        j = np.floor((wy - g.oy) / g.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < g.w) & (j < g.h)
        return i, j, ok.all()

    def pose_cost(self, x, y, yaw):
        """Highest cost under the padded footprint. 100 = the cart would touch something."""
        i, j, ok = self._cells(FOOTPRINT_PTS, x, y, yaw)
        return 100 if not ok else int(self.cost[j, i].max())

    def rotation_clear(self, x, y):
        """Can the cart turn in place here without any corner touching something?"""
        i, j, ok = self._cells(ROT_DISK_PTS, x, y, 0.0)
        return bool(ok and not self.lethal[j, i].any())


# ---- Planning ---------------------------------------------------------------

class Reach:
    """Cheapest cost from the cart to every cell (one Dijkstra run per decision)."""

    def __init__(self, world, start_xy):
        g = world.grid
        W, H = g.w, g.h
        blocked, step = world.plan_block_list, world.step_cost_list
        si, sj = g.cell(*start_xy)
        si, sj = min(max(si, 0), W - 1), min(max(sj, 0), H - 1)
        esc = int(math.ceil(0.5 / g.res))          # let the cart drive out if it starts close to something
        dist = [math.inf] * (W * H)
        parent = [-1] * (W * H)
        s = sj * W + si
        dist[s] = 0.0
        heap = [(0.0, s)]
        nbrs = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]

        def is_blocked(i, j):
            return blocked[j * W + i] and (i - si) ** 2 + (j - sj) ** 2 > esc * esc

        while heap:
            d, u = heapq.heappop(heap)
            if d > dist[u]:
                continue
            ui, uj = u % W, u // W
            for di, dj, m in nbrs:
                vi, vj = ui + di, uj + dj
                if vi < 0 or vj < 0 or vi >= W or vj >= H or is_blocked(vi, vj):
                    continue
                if di and dj and (is_blocked(vi, uj) or is_blocked(ui, vj)):
                    continue
                v = vj * W + vi
                nd = d + m * step[v]
                if nd < dist[v]:
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(heap, (nd, v))
        self.world, self.start, self.dist, self.parent = world, start_xy, dist, parent

    def reachable(self, x, y):
        g = self.world.grid
        i, j = g.cell(x, y)
        return g.inside(i, j) and self.dist[j * g.w + i] < math.inf

    def path_to(self, x, y):
        g = self.world.grid
        i, j = g.cell(x, y)
        if not g.inside(i, j):
            return None
        v = j * g.w + i
        if self.dist[v] == math.inf:
            return None
        cells = []
        while v != -1:
            cells.append(v)
            v = self.parent[v]
        cells.reverse()
        pts = [tuple(self.start)] + [g.center(c % g.w, c // g.w) for c in cells[1:-1]] + [(x, y)]
        return _shortcut(self.world, pts)


def _line_free(world, a, b):
    g = world.grid
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (g.res * 0.5)))
    for k in range(n + 1):
        i, j = g.cell(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
        if not g.inside(i, j) or world.plan_block_list[j * g.w + i]:
            return False
    return True


def _shortcut(world, pts):
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = i + 1
        while j + 1 < len(pts) and _line_free(world, pts[i], pts[j + 1]):
            j += 1
        out.append(pts[j])
        i = j
    return [(round(x, 3), round(y, 3)) for x, y in out]


def _approach_heading(path, back=0.6):
    """Direction the cart is driving at the end of a path."""
    if not path or len(path) < 2:
        return None
    ex, ey = path[-1]
    acc = 0.0
    for k in range(len(path) - 2, -1, -1):
        px, py = path[k]
        acc += math.hypot(path[k + 1][0] - px, path[k + 1][1] - py)
        if acc >= back or k == 0:
            if math.hypot(ex - px, ey - py) < 1e-6:
                return None
            return math.atan2(ey - py, ex - px)
    return None


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---- Parking decision -------------------------------------------------------

def propose_parking(world, robot, tx, ty, yaw_req=None):
    """Turn the operator's chosen point into a parking pose the cart can actually reach.

    1. Heading: the operator's drag direction, else the direction the cart arrives from.
    2. Check the whole padded footprint at the chosen point; if it collides, search rings
       around it (and a few headings) and score by distance, heading change and clearance.
    3. Keep the best candidate that the planner can reach.
    """
    reach = Reach(world, (robot["x"], robot["y"]))

    if yaw_req is None:
        # Plan toward the chosen point (or the closest reachable cell near it) to get the approach heading.
        approach = reach.path_to(tx, ty)
        if approach is None:
            best = None
            g = world.grid
            r_cells = int(SEARCH_R_MAX / g.res)
            ci, cj = g.cell(tx, ty)
            for dj in range(-r_cells, r_cells + 1):
                for di in range(-r_cells, r_cells + 1):
                    i, j = ci + di, cj + dj
                    if g.inside(i, j) and reach.dist[j * g.w + i] < math.inf:
                        d = di * di + dj * dj
                        if best is None or d < best[0]:
                            best = (d, g.center(i, j))
            approach = reach.path_to(*best[1]) if best else None
        yaw0 = _approach_heading(approach)
        if yaw0 is None:
            yaw0 = math.atan2(ty - robot["y"], tx - robot["x"]) if math.hypot(tx - robot["x"], ty - robot["y"]) > 0.3 else robot["yaw"]
        offsets, w_yaw = [0.0, 0.26, -0.26, 0.52, -0.52, 0.79, -0.79], W_YAW
    else:
        yaw0 = yaw_req
        offsets, w_yaw = [0.0, 0.17, -0.17, 0.35, -0.35], 1.0      # respect the operator's heading more

    cands, best_score = [], math.inf
    r = 0.0
    while r <= SEARCH_R_MAX + 1e-9:
        if W_DIST * r > best_score:
            break                                    # anything farther out can only score worse
        n = 1 if r == 0 else max(8, int(round(2 * math.pi * r / SEARCH_R_STEP)))
        for k in range(n):
            a = 2 * math.pi * k / n
            x, y = tx + r * math.cos(a), ty + r * math.sin(a)
            for d in offsets:
                c = world.pose_cost(x, y, yaw0 + d)
                if c >= 100:
                    continue
                score = W_DIST * r + w_yaw * abs(d) + W_COST * c / 100.0
                cands.append((score, r, d, x, y, wrap(yaw0 + d)))
                best_score = min(best_score, score)
        r += SEARCH_R_STEP
    cands.sort()

    target = {"x": round(tx, 3), "y": round(ty, 3), "yaw": None if yaw_req is None else round(yaw_req, 4)}
    for score, r, d, x, y, yaw in cands[:40]:
        path = reach.path_to(x, y) if reach.reachable(x, y) else None
        if path is None:
            continue
        moved = r > 1e-9 or abs(d) > 1e-9
        rot_ok = world.rotation_clear(x, y)
        if not moved:
            msg = "The cart fits at the selected point."
        elif r < 1e-9:
            msg = f"The cart fits at the selected point only if turned {abs(math.degrees(d)):.0f}°."
        else:
            msg = f"The cart does not fit at the selected point. Suggested spot is {r:.2f} m away"
            msg += f" and turned {abs(math.degrees(d)):.0f}°." if abs(d) > 1e-9 else "."
        return {"reason": "moved" if moved else "clear", "message": msg, "target": target,
                "pose": {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 4)},
                "offset_m": round(r, 2), "yaw_offset_deg": round(math.degrees(d), 1),
                "rotation_clear": rot_ok, "path": path}
    return {"reason": "unreachable", "target": target, "pose": None, "path": [],
            "offset_m": None, "yaw_offset_deg": None, "rotation_clear": False,
            "message": f"No reachable spot within {SEARCH_R_MAX:.1f} m of the selected point where the whole cart fits."}


def robot_config():
    return {"footprint": [[FRONT, HALF_W], [FRONT, -HALF_W], [-REAR, -HALF_W], [-REAR, HALF_W]],
            "padding": PADDING, "rot_radius": round(ROT_RADIUS, 3), "lidars": LIDARS}

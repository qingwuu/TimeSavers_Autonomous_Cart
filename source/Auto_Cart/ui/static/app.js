// Cart Navigation UI (draft). Talks to the Flask backend over plain JSON polling.
(() => {
  const $ = (id) => document.getElementById(id);
  const canvas = $("map");
  const ctx = canvas.getContext("2d");
  const live = document.body.dataset.mode === "live";
  const TONE = {
    IDLE: "", PROPOSED: "tone-busy", NAVIGATING: "tone-busy", WAITING_OBSTACLE: "tone-warn",
    SETTLING: "tone-busy", PARKED: "tone-ok", ACCEPTED_WITH_ERROR: "tone-warn", BLOCKED: "tone-err",
    CANCELED: "", STOPPED: "tone-warn", FAILED: "tone-err",
  };

  let MAP = null, CFG = null, mapImg = null, S = null;
  let view = { scale: 1, ox: 0, oy: 0, w: 0, h: 0 };
  let bounds = null;              // world rect of the known part of the map
  let drag = null;                // {sx, sy, cx, cy} while choosing a destination
  let pending = false;            // waiting for a proposal from the backend
  let taskKey = "", logSeq = -1;
  let drawPending = false;
  let pollTimer, polling = false, nextFullPoll = 0;
  const colors = {};

  // ---------- helpers ----------
  const deg = (r) => (r * 180 / Math.PI);
  const fmtDeg = (r) => `${((deg(r) + 540) % 360 - 180).toFixed(0)}°`;
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

  function readColors() {
    const cs = getComputedStyle(document.documentElement);
    for (const k of ["text", "muted", "border", "accent", "map-free", "map-occ", "map-unk", "grid", "box", "spot", "moved", "mem", "cam", "bad", "panel"]) {
      colors[k] = cs.getPropertyValue("--" + k).trim();
    }
  }
  function hexRgb(h) {
    const m = h.replace("#", "");
    return [0, 2, 4].map((i) => parseInt(m.slice(i, i + 2), 16));
  }

  async function post(path, body) {
    if (live) throw new Error("Live telemetry is read-only.");
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) });
    const j = await r.json().catch(() => ({}));
    if (!r.ok) throw new Error(j.error || r.statusText);
    return j;
  }
  function toast(msg) {
    const t = $("toast");
    t.textContent = msg; t.hidden = false;
    clearTimeout(toast.timer);
    toast.timer = setTimeout(() => { t.hidden = true; }, 5000);
  }

  // ---------- map ----------
  function buildMapImage() {
    const { width: w, height: h } = MAP;
    const off = document.createElement("canvas");
    off.width = w; off.height = h;
    const c = off.getContext("2d");
    const img = c.createImageData(w, h);
    const free = hexRgb(colors["map-free"]), occ = hexRgb(colors["map-occ"]), unk = hexRgb(colors["map-unk"]);
    for (let j = 0; j < h; j++) {
      for (let i = 0; i < w; i++) {
        const v = MAP.cells[j * w + i];
        const col = v === 255 ? unk : (v >= 50 ? occ : free);
        const p = ((h - 1 - j) * w + i) * 4;
        img.data[p] = col[0]; img.data[p + 1] = col[1]; img.data[p + 2] = col[2]; img.data[p + 3] = 255;
      }
    }
    c.putImageData(img, 0, 0);
    mapImg = off;
  }

  function knownBounds() {
    const { width: w, height: h, resolution: r } = MAP;
    let i0 = w, i1 = -1, j0 = h, j1 = -1;
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) {
      if (MAP.cells[j * w + i] !== 255) { if (i < i0) i0 = i; if (i > i1) i1 = i; if (j < j0) j0 = j; if (j > j1) j1 = j; }
    }
    const margin = i1 < 0 ? 0 : 0.8;
    if (i1 < 0) [i0, i1, j0, j1] = [0, w - 1, 0, h - 1];
    const corners = [[i0, j0], [i1 + 1, j0], [i0, j1 + 1], [i1 + 1, j1 + 1]]
      .map(([i, j]) => mapToWorld(i * r, j * r));
    const xs = corners.map(([x]) => x), ys = corners.map(([, y]) => y);
    return { x0: Math.min(...xs) - margin, y0: Math.min(...ys) - margin,
             x1: Math.max(...xs) + margin, y1: Math.max(...ys) + margin };
  }

  function mapToWorld(x, y) {
    const [ox, oy, yaw = 0] = MAP.origin;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    return [ox + c * x - s * y, oy + s * x + c * y];
  }

  function loadMap(grid) {
    MAP = grid;
    if (MAP) {
      MAP.cells = Uint8Array.from(atob(MAP.data_b64), (c) => c.charCodeAt(0));
      bounds = knownBounds();
      buildMapImage();
    } else {
      mapImg = bounds = null;
    }
    resize();
  }

  function resize() {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    view.w = rect.width; view.h = rect.height;
    if (live) scheduleDraw();
    if (!bounds) return;
    const bw = bounds.x1 - bounds.x0, bh = bounds.y1 - bounds.y0;
    const s = Math.min(rect.width / bw, rect.height / bh);
    view.scale = s;
    view.ox = (rect.width - bw * s) / 2;
    view.oy = (rect.height - bh * s) / 2;
  }
  const w2s = (x, y) => [view.ox + (x - bounds.x0) * view.scale, view.oy + (bounds.y1 - y) * view.scale];
  const s2w = (px, py) => [bounds.x0 + (px - view.ox) / view.scale, bounds.y1 - (py - view.oy) / view.scale];

  // ---------- drawing ----------
  function poly(pose, pts) {
    const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
    ctx.beginPath();
    pts.forEach(([px, py], k) => {
      const [sx, sy] = w2s(pose.x + c * px - s * py, pose.y + s * px + c * py);
      k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy);
    });
    ctx.closePath();
  }
  function arrow(x0, y0, x1, y1, color, width = 2) {
    const a = Math.atan2(y1 - y0, x1 - x0), L = 9;
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width;
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x1, y1);
    ctx.lineTo(x1 - L * Math.cos(a - 0.45), y1 - L * Math.sin(a - 0.45));
    ctx.lineTo(x1 - L * Math.cos(a + 0.45), y1 - L * Math.sin(a + 0.45));
    ctx.closePath(); ctx.fill();
  }
  function headingArrow(pose, color) {
    const front = CFG.footprint[0][0];
    const [x0, y0] = w2s(pose.x, pose.y);
    const [x1, y1] = w2s(pose.x + Math.cos(pose.yaw) * (front + 0.35), pose.y + Math.sin(pose.yaw) * (front + 0.35));
    arrow(x0, y0, x1, y1, color, 2);
  }

  function drawGrid() {
    ctx.strokeStyle = colors.grid; ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = Math.ceil(bounds.x0); x <= bounds.x1; x++) { const [sx] = w2s(x, 0); ctx.moveTo(sx, 0); ctx.lineTo(sx, view.h); }
    for (let y = Math.ceil(bounds.y0); y <= bounds.y1; y++) { const [, sy] = w2s(0, y); ctx.moveTo(0, sy); ctx.lineTo(view.w, sy); }
    ctx.stroke();
  }
  function drawScale() {
    const px = view.scale, x = view.w - 20 - px, y = view.h - 18;
    ctx.strokeStyle = colors.text; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(x, y - 4); ctx.lineTo(x, y); ctx.lineTo(x + px, y); ctx.lineTo(x + px, y - 4); ctx.stroke();
    ctx.fillStyle = colors.text; ctx.font = "12px system-ui, sans-serif"; ctx.textAlign = "center";
    ctx.fillText("1 m", x + px / 2, y - 7);
  }

  function scheduleDraw() {
    if (drawPending) return;
    drawPending = true;
    requestAnimationFrame(draw);
  }

  function drawPath(path, color, dash = []) {
    if (!path || path.length < 2) return;
    ctx.strokeStyle = color; ctx.lineWidth = 3; ctx.globalAlpha = 0.85;
    ctx.setLineDash(dash);
    ctx.beginPath();
    path.forEach(([x, y], k) => { const [sx, sy] = w2s(x, y); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
    ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
  }

  function draw() {
    drawPending = false;
    if (!live) requestAnimationFrame(draw);
    ctx.clearRect(0, 0, view.w, view.h);
    ctx.fillStyle = colors["map-unk"]; ctx.fillRect(0, 0, view.w, view.h);
    if (!MAP || !mapImg || !CFG) return;
    ctx.imageSmoothingEnabled = false;
    const [mx, my] = w2s(...mapToWorld(0, MAP.height * MAP.resolution));
    ctx.save();
    ctx.translate(mx, my);
    ctx.rotate(-(MAP.origin[2] || 0));
    ctx.drawImage(mapImg, 0, 0, MAP.width * MAP.resolution * view.scale, MAP.height * MAP.resolution * view.scale);
    ctx.restore();
    drawGrid();
    drawScale();
    if (!S || (live && MAP.revision !== S.map_revision)) return;

    // temporary obstacles
    ctx.fillStyle = colors.box;
    for (const [x0, y0, x1, y1] of S.boxes) {
      const [a, b] = w2s(x0, y1), [c, d] = w2s(x1, y0);
      ctx.fillRect(a, b, c - a, d - b);
    }

    // obstacles the local costmap remembers (/costmap_points; the ones without red lidar dots on them are the
    // camera's memory), toggled in the legend
    const memBox = $("memToggle");
    if (live && S.memory && S.memory.length && (!memBox || memBox.checked)) {
      ctx.fillStyle = colors.mem; ctx.globalAlpha = 0.5;
      const d = Math.max(2, 0.05 * view.scale);
      for (let k = 0; k + 1 < S.memory.length; k += 2) {
        const [sx, sy] = w2s(S.memory[k], S.memory[k + 1]);
        ctx.fillRect(sx - d / 2, sy - d / 2, d, d);
      }
      ctx.globalAlpha = 1;
    }

    // obstacles the camera layer remembers (/api/camera_marks: the global costmap's camera_layer, e.g. table tops
    // above the lidars), toggled in the legend
    const camBox = $("camToggle");
    if (live && cameraMarks.points.length && (!camBox || camBox.checked)) {
      ctx.fillStyle = colors.cam; ctx.globalAlpha = 0.75;
      const d = Math.max(2, (cameraMarks.cell || 0.05) * view.scale);
      const P = cameraMarks.points;
      for (let k = 0; k + 1 < P.length; k += 2) {
        const [sx, sy] = w2s(P[k], P[k + 1]);
        ctx.fillRect(sx - d / 2, sy - d / 2, d, d);
      }
      ctx.globalAlpha = 1;
    }

    // live lidar points (map frame)
    if (live && S.scan && S.scan.length) {
      ctx.fillStyle = colors.bad; ctx.globalAlpha = 0.8;
      const d = Math.max(1.5, Math.min(3, 0.03 * view.scale));
      for (let k = 0; k + 1 < S.scan.length; k += 2) {
        const [sx, sy] = w2s(S.scan[k], S.scan[k + 1]);
        ctx.fillRect(sx - d / 2, sy - d / 2, d, d);
      }
      ctx.globalAlpha = 1;
    }

    // saved places (A = where exploration started), from maps/places.yaml via /api/explore/status
    if (live && (lastExplore?.places || lastAB?.B)) {
      const places = { ...(lastExplore?.places || {}) };
      if (lastAB?.B) places.B = lastAB.B;   // B from maps/places.yaml via /api/ab/status
      for (const [name, pl] of Object.entries(places)) {
        if (!Number.isFinite(pl?.x) || !Number.isFinite(pl?.y)) continue;
        const [px, py] = w2s(pl.x, pl.y);
        if (Number.isFinite(pl.yaw)) {
          const [hx, hy] = w2s(pl.x + Math.cos(pl.yaw) * 0.6, pl.y + Math.sin(pl.yaw) * 0.6);
          arrow(px, py, hx, hy, colors.box, 2);
        }
        ctx.fillStyle = colors.box;
        ctx.beginPath(); ctx.arc(px, py, 11, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = "#fff"; ctx.font = "bold 13px system-ui, sans-serif";
        ctx.textAlign = "center"; ctx.textBaseline = "middle";
        ctx.fillText(name, px, py + 0.5);
        ctx.textAlign = "start"; ctx.textBaseline = "alphabetic";
      }
    }

    // current navigation goal
    if (live && S.goal) {
      const [gx, gy] = w2s(S.goal.x, S.goal.y);
      ctx.strokeStyle = colors.spot; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(gx, gy, 8, 0, Math.PI * 2); ctx.stroke();
      const [ex, ey] = w2s(S.goal.x + Math.cos(S.goal.yaw) * 0.6, S.goal.y + Math.sin(S.goal.yaw) * 0.6);
      arrow(gx, gy, ex, ey, colors.spot, 2);
    }

    // path
    if (live) drawPath(S.trail, colors.accent);
    drawPath(S.path, live ? colors.spot : colors.accent, S.active ? [] : [8, 6]);

    // parking spot (suggested or active goal)
    const p = S.proposal;
    const spot = S.active ? S.goal : (p && p.pose);
    if (spot) {
      const tone = (p && p.reason === "moved") ? colors.moved : colors.spot;
      const showTurn = !S.active || S.phase === "Aligning heading";
      if (showTurn) {
        const [cx, cy] = w2s(spot.x, spot.y);
        ctx.strokeStyle = (p && !p.rotation_clear) ? colors.bad : colors.muted;
        ctx.globalAlpha = 0.7; ctx.lineWidth = 1; ctx.setLineDash([3, 4]);
        ctx.beginPath(); ctx.arc(cx, cy, CFG.rot_radius * view.scale, 0, Math.PI * 2); ctx.stroke();
        ctx.setLineDash([]); ctx.globalAlpha = 1;
      }
      poly(spot, CFG.footprint);
      ctx.fillStyle = tone; ctx.globalAlpha = 0.14; ctx.fill(); ctx.globalAlpha = 1;
      ctx.strokeStyle = tone; ctx.lineWidth = 2; ctx.setLineDash([7, 5]); ctx.stroke(); ctx.setLineDash([]);
      headingArrow(spot, tone);
    }

    // operator's chosen point
    const t = p && p.target;
    if (t && !S.active) {
      const [sx, sy] = w2s(t.x, t.y);
      ctx.strokeStyle = colors.text; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(sx, sy, 6, 0, Math.PI * 2); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(sx - 10, sy); ctx.lineTo(sx + 10, sy); ctx.moveTo(sx, sy - 10); ctx.lineTo(sx, sy + 10); ctx.stroke();
      if (t.yaw !== null) {
        const [ex, ey] = w2s(t.x + Math.cos(t.yaw) * 0.8, t.y + Math.sin(t.yaw) * 0.8);
        arrow(sx, sy, ex, ey, colors.text, 2);
      }
    }

    // cart
    const r = S.robot;
    if (!r) return;
    poly(r, CFG.footprint);
    ctx.fillStyle = colors.accent; ctx.globalAlpha = 0.25; ctx.fill(); ctx.globalAlpha = 1;
    ctx.strokeStyle = colors.accent; ctx.lineWidth = 2; ctx.stroke();
    const f = CFG.footprint[0][0];
    poly(r, [[f - 0.05, 0], [f - 0.32, 0.2], [f - 0.32, -0.2]]);
    ctx.fillStyle = colors.accent; ctx.fill();
    for (const [lx, ly] of CFG.lidars) {
      const c = Math.cos(r.yaw), s = Math.sin(r.yaw);
      const [sx, sy] = w2s(r.x + c * lx - s * ly, r.y + s * lx + c * ly);
      ctx.fillStyle = colors.text;
      ctx.beginPath(); ctx.arc(sx, sy, Math.max(2, 0.04 * view.scale), 0, Math.PI * 2); ctx.fill();
    }
    const [bx, by] = w2s(r.x, r.y);
    ctx.fillStyle = colors.panel; ctx.strokeStyle = colors.accent; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(bx, by, 3.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

    // destination being chosen
    if (drag) {
      ctx.strokeStyle = colors.text; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(drag.sx, drag.sy, 6, 0, Math.PI * 2); ctx.stroke();
      if (Math.hypot(drag.cx - drag.sx, drag.cy - drag.sy) > 14) arrow(drag.sx, drag.sy, drag.cx, drag.cy, colors.text, 2);
    }
  }

  // ---------- choosing a destination ----------
  function local(e) { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }
  canvas.addEventListener("pointerdown", (e) => {
    if (live || !S || S.active || pending || !bounds) return;
    const [x, y] = local(e);
    drag = { sx: x, sy: y, cx: x, cy: y };
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener("pointermove", (e) => { if (drag) { [drag.cx, drag.cy] = local(e); } });
  canvas.addEventListener("pointercancel", () => { drag = null; });
  canvas.addEventListener("pointerup", async () => {
    if (!drag) return;
    const d = drag; drag = null;
    const [wx, wy] = s2w(d.sx, d.sy);
    let yaw = null;
    if (Math.hypot(d.cx - d.sx, d.cy - d.sy) > 14) yaw = Math.atan2(-(d.cy - d.sy), d.cx - d.sx);
    pending = true; renderTask(true);
    try { await post("/api/propose", { x: wx, y: wy, yaw }); }
    catch (err) { toast(err.message); }
    finally { pending = false; taskKey = ""; }
  });

  // ---------- panel ----------
  function kvRows(rows) {
    return `<dl class="kv">${rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("")}</dl>`;
  }
  const IDLE_HELP = `<p class="muted">Tap a spot on the map. Drag before releasing to choose which way the cart should face.</p>`;

  function renderTask(force) {
    const key = [S && S.state, S && S.proposal && S.proposal.id, S && S.result && S.result.pos_err_cm, pending].join("|");
    if (!force && key === taskKey) return;
    taskKey = key;
    const el = $("taskCard");
    if (pending) { el.innerHTML = `<h3><span class="spinner"></span>Checking the spot…</h3><p class="muted">Looking for a place where the whole cart fits.</p>`; return; }
    if (!S) { el.innerHTML = `<h3>Connecting…</h3>`; return; }
    const p = S.proposal;
    let h = "";
    switch (S.state) {
      case "PROPOSED": {
        const badge = { clear: ["ok", "Spot is clear"], moved: ["warn", "Spot adjusted"], unreachable: ["err", "No spot available"] }[p.reason];
        h = `<span class="badge ${badge[0]}">${badge[1]}</span><h3>Confirm destination</h3><p>${esc(p.message)}</p>`;
        if (p.pose) {
          h += kvRows([
            ["Parking spot", `${p.pose.x.toFixed(2)}, ${p.pose.y.toFixed(2)} m`],
            ["Facing", fmtDeg(p.pose.yaw)],
            ["Moved from your point", `${p.offset_m.toFixed(2)} m`],
            ["Turn in place there", p.rotation_clear ? "Room to turn" : "Not enough room — heading is set on the way in"],
          ]);
          h += `<div class="row"><button class="btn primary" data-act="go">Go</button><button class="btn" data-act="cancel">Cancel</button></div>`;
        } else {
          h += `<div class="row"><button class="btn primary" data-act="cancel">Choose again</button></div>`;
        }
        break;
      }
      case "NAVIGATING":
      case "SETTLING":
        h = `<span class="badge busy">${esc(S.label)}</span><h3 id="phase">${esc(S.phase || "Driving")}</h3>
             <div class="progress"><i id="prog"></i></div>
             <p class="muted">Remaining: <b id="remain">—</b></p>
             <div class="row"><button class="btn" data-act="cancel">Cancel trip</button></div>`;
        break;
      case "WAITING_OBSTACLE":
        h = `<span class="badge warn">Waiting</span><h3>Parking spot is occupied</h3>
             <p>Something is in the parking spot. The cart has stopped and will continue when it clears.</p>
             <p class="muted">Giving up in <b id="waitLeft">—</b> s</p>
             <div class="row"><button class="btn" data-act="cancel">Cancel trip</button></div>`;
        break;
      case "BLOCKED":
        h = `<span class="badge err">Blocked</span><h3>Parking spot blocked</h3><p>${esc(S.message)}</p>
             <div class="row"><button class="btn primary" data-act="again">Find another spot</button><button class="btn" data-act="cancel">Cancel</button></div>`;
        break;
      case "PARKED":
      case "ACCEPTED_WITH_ERROR": {
        const ok = S.state === "PARKED";
        h = `<span class="badge ${ok ? "ok" : "warn"}">${ok ? "Parked" : "Parked with offset"}</span>
             <h3>${ok ? "Arrived" : "Stopped near the spot"}</h3>
             ${S.result ? kvRows([["Position error", `${S.result.pos_err_cm} cm`], ["Heading error", `${S.result.yaw_err_deg}°`]]) : ""}
             ${ok ? "" : `<p class="muted">The cart stops instead of making many small corrections.</p>`}
             ${IDLE_HELP}`;
        break;
      }
      case "CANCELED":
      case "STOPPED":
      case "FAILED":
        h = `<span class="badge ${S.state === "FAILED" ? "err" : "warn"}">${esc(S.label)}</span><h3>${esc(S.message)}</h3>${IDLE_HELP}`;
        break;
      default:
        h = `<h3>Choose a destination</h3>${IDLE_HELP}`;
    }
    el.innerHTML = h;
  }

  $("taskCard")?.addEventListener("click", async (e) => {
    const act = e.target.closest("[data-act]")?.dataset.act;
    if (!act) return;
    try {
      if (act === "go") await post("/api/confirm", { id: S.proposal.id });
      if (act === "cancel") await post("/api/cancel");
      if (act === "again" && S.proposal) {
        const t = S.proposal.target;
        pending = true; renderTask(true);
        try { await post("/api/propose", { x: t.x, y: t.y, yaw: t.yaw }); } finally { pending = false; taskKey = ""; }
      }
    } catch (err) { toast(err.message); }
  });
  $("stopBtn")?.addEventListener("click", () => post("/api/stop").catch((err) => toast(err.message)));
  document.querySelectorAll("[data-sim]").forEach((b) => b.addEventListener("click", () =>
    post(`/api/sim/${b.dataset.sim}`).catch((err) => toast(err.message))));

  function updateLive() {
    const chip = $("stateChip");
    chip.textContent = S.label;
    chip.className = "chip " + (TONE[S.state] || "");
    const r = S.robot;
    $("kvPos").textContent = `${r.x.toFixed(2)}, ${r.y.toFixed(2)} m`;
    $("kvYaw").textContent = fmtDeg(r.yaw);
    $("kvSpeed").textContent = `${Math.abs(r.v).toFixed(2)} m/s · ${deg(Math.abs(r.w)).toFixed(0)}°/s`;
    if ($("remain")) $("remain").textContent = S.remaining > 0 ? `${S.remaining.toFixed(1)} m` : (S.phase || "—");
    if ($("phase")) $("phase").textContent = S.phase || "Driving";
    if ($("prog")) $("prog").style.width = S.total > 0 ? `${Math.max(0, Math.min(100, 100 * (1 - S.remaining / S.total)))}%` : "0%";
    if ($("waitLeft") && S.wait_left !== null) $("waitLeft").textContent = S.wait_left.toFixed(0);
    canvas.classList.toggle("locked", S.active);
    $("mapHint").textContent = S.active
      ? "Map is locked while the cart is moving · Cancel or STOP to interrupt"
      : "Tap the map to choose a destination · drag before releasing to set the heading";
    if (S.log_seq !== logSeq) {
      logSeq = S.log_seq;
      $("log").innerHTML = S.log.map((l) => `<li><time>${l.t}</time><span class="${l.level}">${esc(l.text)}</span></li>`).join("");
    }
  }

  function setConn(on) {
    $("conn").classList.toggle("on", on);
    $("connText").textContent = on ? "Connected" : "Connection lost";
  }

  function renderDeviceRows(id, rows, empty) {
    const container = $(id);
    const key = JSON.stringify([rows, empty]);
    if (container.dataset.healthKey === key) return;
    container.dataset.healthKey = key;
    if (!rows?.length) {
      container.textContent = empty;
      return;
    }
    container.replaceChildren(...rows.map((row) => {
      const item = document.createElement("div");
      item.className = "device-row";
      const identity = document.createElement("div");
      const name = document.createElement("strong");
      name.textContent = row.label;
      identity.append(name);
      if (row.topic) {
        const topic = document.createElement("small");
        topic.className = "device-topic";
        topic.textContent = row.topic;
        identity.append(topic);
      }
      const status = document.createElement("span");
      status.className = "badge";
      const tone = { ok: "ok", warn: "warn", error: "err" }[row.level];
      if (tone) status.classList.add(tone);
      status.textContent = row.status;
      item.append(identity, status);
      if (row.detail) {
        const detail = document.createElement("small");
        detail.className = "device-detail muted";
        detail.textContent = row.detail;
        item.append(detail);
      }
      return item;
    }));
  }

  function updateMonitor(previous) {
    const pose = S?.robot, velocity = S?.velocity, battery = S?.battery;
    const devices = S?.device_health;
    const reports = S?.reports;
    const stop = reports?.stop;
    $("stopReason").textContent = stop ? [stop.motion, stop.reason].filter(Boolean).join(" · ") : "Waiting for motion telemetry";
    $("stopDetail").textContent = stop ? [stop.detail, stop.source].filter(Boolean).join(" · ") : "";
    const alertRows = reports?.active.map((row) => ({
      ...row, status: row.status || (row.level === "error" ? "Error" : "Warning"),
    }));
    renderDeviceRows("activeAlerts", alertRows, S ? "No active alerts" : "Connection lost");
    if (!previous || !S || reports?.recent !== previous.reports?.recent) {
      const eventRows = reports?.recent?.map((event) => ({
        ...event,
        topic: new Date(event.at * 1000).toLocaleTimeString(),
        status: { error: "Error", warn: "Warning", info: "Info" }[event.level],
      }));
      renderDeviceRows("recentEvents", eventRows, S ? "No events in the past five minutes" : "Connection lost");
    }
    renderDeviceRows("buttonHealth", devices?.buttons, S ? "No button telemetry" : "Connection lost");
    const sensorRows = devices?.sensors?.filter((row) =>
      row.topic !== "/scan" && row.topic !== "/slam_toolbox/scan_visualization");
    renderDeviceRows("sensorHealth", sensorRows, S ? "No sensor streams discovered" : "Connection lost");
    $("healthError").textContent = devices?.error || "";
    $("healthError").hidden = !devices?.error;
    const format = (value, digits, unit) => Number.isFinite(value) ? `${value.toFixed(digits)} ${unit}` : "—";
    const mapAge = Number.isFinite(S?.map_age_s) ? ` · mapping: map age ${Math.round(S.map_age_s)} s` : "";
    const scanInfo = (S?.scan?.length ? ` · ${S.scan.length / 2} lidar points` : "")
      + (S?.memory?.length ? ` · ${S.memory.length / 2} remembered cells` : "");
    $("mapHint").textContent = S ? `${S.map_status}${mapAge} · ${S.pose_status}${scanInfo}` : "Telemetry connection lost";
    $("poseSource").textContent = S ? `${S.pose_status} · ${S.odom_status}` : "Telemetry connection lost";
    $("kvPos").textContent = pose ? `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} m` : "—";
    $("kvYaw").textContent = pose ? fmtDeg(pose.yaw) : "—";
    $("kvSpeed").textContent = velocity
      ? `${format(velocity.speed, 2, "m/s")} · ${format(deg(velocity.w), 0, "°/s")}` : "—";
    $("navStatus").textContent = S?.nav_status?.label || "—";
    if (battery) {
      const state = battery.manual ? "Manual snapshot" : battery.stale ? "Stale sample" : "Live";
      const sampleAge = battery.age_s === null ? "time unavailable" : `${Math.round(battery.age_s)} s ago`;
      $("batterySource").textContent = `${state} · ${battery.source} · ${sampleAge}`;
    } else {
      $("batterySource").textContent = S ? "Waiting for battery telemetry" : "Telemetry connection lost";
    }
    $("batterySoc").textContent = format(battery?.soc_pct, 0, "%");
    $("batteryVoltage").textContent = format(battery?.voltage_v, 2, "V");
    $("batteryCurrent").textContent = format(battery?.current_a, 1, "A");
    $("batteryPower").textContent = format(battery?.power_w, 1, "W");
    $("batteryTemperature").textContent = format(battery?.temperature_c, 1, "°C");
    $("batteryRemaining").textContent = format(battery?.remaining_ah, 1, "Ah");
    $("batteryCells").textContent = Number.isFinite(battery?.min_cell_v) && Number.isFinite(battery?.max_cell_v)
      ? `${battery.min_cell_v.toFixed(3)}–${battery.max_cell_v.toFixed(3)} V` : "—";
    $("batteryHealth").textContent = [battery?.status, battery?.health].filter(Boolean).join(" · ") || "—";
    const poseChanged = (before, after) => before?.x !== after?.x || before?.y !== after?.y || before?.yaw !== after?.yaw;
    const layersChanged = ["scan", "path", "trail", "memory"].some((key) =>
      previous?.[key] !== S?.[key] && (previous?.[key]?.length || S?.[key]?.length));
    if (previous?.map_revision !== S?.map_revision || poseChanged(previous?.robot, pose)
        || poseChanged(previous?.goal, S?.goal) || layersChanged) scheduleDraw();
  }

  async function getJson(path) {
    const response = await fetch(path, { cache: "no-store" });
    if (!response.ok) throw new Error(response.statusText);
    return response.json();
  }

  async function poll() {
    if (polling || (live && document.hidden)) return;
    polling = true;
    const previous = S;
    try {
      const full = !live || !previous || performance.now() >= nextFullPoll;
      const state = await getJson(full ? "/api/state" : "/api/state?compact=1");
      if (live && document.hidden) return;
      if (!full && "scan_current" in state) {
        S = {
          ...previous, ...state,
          reports: { ...previous.reports, ...state.reports },
          scan: state.scan_current ? previous.scan : [],
          path: state.path_current ? previous.path : [],
          memory: state.memory_current ? previous.memory : [],
        };
      } else {
        S = state;
        nextFullPoll = performance.now() + 2500;
      }
      if (live && S.map_revision !== (MAP?.revision ?? null)) {
        loadMap(S.map_revision === null ? null : await getJson("/api/map"));
      }
      setConn(true);
      if (live) {
        updateMonitor(previous);
      } else {
        renderTask(false);
        updateLive();
      }
    } catch (e) {
      setConn(false);
      if (live) {
        S = null;
        updateMonitor(previous);
      }
    } finally {
      polling = false;
      if (!live || !document.hidden) pollTimer = setTimeout(poll, live ? 600 : 150);
    }
  }

  // ---------- exploration control (live mode) ----------
  const EXPLORE_TONE = { idle: "", starting: "busy", exploring: "busy", stopped: "warn", error: "err" };
  let exploreBusy = false;
  function fmtDur(s) {
    const m = Math.floor(s / 60), sec = Math.floor(s % 60);
    return m ? `${m} min ${sec} s` : `${sec} s`;
  }
  function exploreMsg(text, tone) {
    const el = $("exploreMsg");
    el.hidden = !text; el.textContent = text || ""; el.className = "explore-msg " + (tone || "muted");
  }
  function renderExplore(E) {
    if (live && JSON.stringify(lastExplore?.places) !== JSON.stringify(E.places)) scheduleDraw();
    lastExplore = E;
    const st = E.state || "idle";
    $("exploreBadge").textContent = st.toUpperCase();
    $("exploreBadge").className = "badge " + (EXPLORE_TONE[st] || "");
    let text = { idle: "Idle", starting: "Starting…", exploring: "Exploring", stopped: "Stopped", error: "Error" }[st] || st;
    if (E.reason && st !== "exploring") text += ": " + E.reason;
    // explore.py stopped itself because the cart is stuck or every frontier left is blacklisted: say so loudly
    const why = (st === "stopped" && E.reason) || "";
    if (why.startsWith("stuck") || why.startsWith("all frontiers blacklisted")) {
      $("exploreBadge").textContent = why.startsWith("stuck") ? "STUCK" : "BLACKLISTED";
      $("exploreBadge").className = "badge err";
    }
    if (st === "exploring" && E.paused) {
      $("exploreBadge").textContent = "PAUSED";
      $("exploreBadge").className = "badge warn";
      text = "Paused: " + (E.pause_reason || "someone close") + " · continues 3 s after the way is clear";
    }
    $("exploreText").textContent = text;
    const rows = [];
    if (st === "exploring" && Number.isFinite(E.elapsed_s)) rows.push(["Elapsed", fmtDur(E.elapsed_s) + (E.max_hours ? ` of ${Math.round(E.max_hours * 60)} min` : "")]);
    if (E.goal && st === "exploring") rows.push(["Current goal", E.goal]);
    if (E.last && st === "exploring") rows.push(["Last step", E.last]);
    if (E.places?.A) rows.push(["Position A (start)", `${E.places.A.x.toFixed(2)}, ${E.places.A.y.toFixed(2)} m`]);
    if (E.name) rows.push(["Map name", E.name]);
    rows.push(["Cart driver", E.base_running ? "running" : "not running"]);
    if (st === "exploring") rows.push(["Watchdog", E.guard_running ? "running" : "NOT running"]);
    $("exploreKv").innerHTML = rows.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join("");
    const running = st === "exploring" || st === "starting";
    $("exploreStart").disabled = exploreBusy || running;
    $("exploreReset").disabled = exploreBusy;
  }
  async function exploreCall(what) {
    exploreBusy = true;
    exploreMsg(what === "start" ? "Checking lidars, Nav2, map, E-stop…" : what === "reset" ? "Stopping and clearing the map…" : "Stopping…", "muted");
    try {
      const r = await fetch(`/api/explore/${what}`, { method: "POST" });
      const j = await r.json().catch(() => ({ ok: false, message: r.statusText }));
      exploreMsg(j.message, j.ok ? "ok" : "err");
      if (j.status) renderExplore(j.status);
    } catch (e) {
      exploreMsg("No answer from the UI server: " + e.message, "err");
    } finally {
      exploreBusy = false;
    }
  }
  async function pollExplore() {
    try { if (!exploreBusy) renderExplore(await getJson("/api/explore/status")); }
    catch (e) { $("exploreText").textContent = "No status (UI server?)"; }
    finally { setTimeout(pollExplore, 2000); }
  }
  async function pollCheck() {
    const st = lastExplore?.state || "idle";
    try {
      if (!exploreBusy && st !== "exploring" && st !== "starting") {
        const c = await getJson("/api/explore/check");
        const el = $("exploreReady");
        el.hidden = false;
        el.className = "explore-ready " + (c.ready ? "ok" : "warn");
        el.innerHTML = c.ready ? "Ready to start." : "Not ready to start:<ul>" + c.problems.map((p) => `<li>${esc(p)}</li>`).join("") + "</ul>";
      } else if (st === "exploring" || st === "starting") {
        $("exploreReady").hidden = true;
      }
    } catch (e) { /* the status line shows connection problems */ }
    finally { setTimeout(pollCheck, 15000); }
  }
  let lastExplore = null;
  function initCartEnable() {
    const b = $("cartEnable");
    if (!b) return;
    b.onclick = async () => {
      const m = $("cartEnableMsg");
      b.disabled = true; m.hidden = false; m.className = "explore-msg muted"; m.textContent = "Re-enabling…";
      try {
        const r = await fetch("/api/cart/enable", { method: "POST" });
        const j = await r.json().catch(() => ({ ok: false, message: r.statusText }));
        m.className = "explore-msg " + (j.ok ? "ok" : "err"); m.textContent = j.message;
      } catch (e) {
        m.className = "explore-msg err"; m.textContent = "No answer from the UI server: " + e.message;
      } finally { b.disabled = false; }
    };
  }
  function initExplore() {
    initCartEnable();
    if (!$("exploreCard")) return;
    $("exploreStart").onclick = () => exploreCall("start");
    $("exploreStop").onclick = $("exploreStopTop").onclick = () => { $("exploreConfirm").hidden = true; exploreCall("stop"); };
    $("exploreReset").onclick = () => { $("exploreConfirm").hidden = false; };
    $("exploreResetNo").onclick = () => { $("exploreConfirm").hidden = true; };
    $("exploreResetYes").onclick = () => { $("exploreConfirm").hidden = true; exploreCall("reset"); };
    pollExplore();
    pollCheck();
  }

  // ---------- A to B (live mode): ros/goto_ab.py ----------
  let lastAB = null, abBusy = false;
  const AB_TONE = { idle: "", driving: "busy", arrived: "ok", failed: "err", refused: "warn", "not running": "warn" };
  function abMsg(text, tone) {
    const el = $("abMsg");
    el.hidden = !text; el.textContent = text || ""; el.className = "explore-msg " + (tone || "muted");
  }
  function renderAB(B) {
    const hadB = JSON.stringify(lastAB?.B), hadA = JSON.stringify(lastAB?.A);
    lastAB = B;
    const st = B.state || "idle";
    $("abBadge").textContent = st === "driving" ? `TO ${B.target}` : st.toUpperCase();
    $("abBadge").className = "badge " + (AB_TONE[st] || "");
    $("abText").textContent = B.message || "";
    const xy = (p) => `${p.x.toFixed(2)}, ${p.y.toFixed(2)} m`;
    const rows = [];
    rows.push(["A" + (B.A_source === "exploration start" ? " (exploration start)" : ""), B.A ? xy(B.A) : "not recorded yet"]);
    rows.push(["B", B.B ? xy(B.B) : "not recorded yet"]);
    if (B.can_go_b && B.B) rows.push(["Go to B", B.can_go_b]);
    $("abKv").innerHTML = rows.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join("");
    const driving = st === "driving", exploring = ["starting", "exploring", "paused"].includes(B.exploration);
    $("abRecordB").disabled = abBusy || driving || exploring;
    $("abGoB").disabled = abBusy || !!B.can_go_b;
    $("abGoA").disabled = abBusy || !!B.can_go_a;
    $("abCancel").disabled = abBusy || !driving;
    $("abGoB").title = B.can_go_b || "Drive to B.";
    $("abGoA").title = B.can_go_a || "Drive to A. Same as pressing either button on the cart.";
    if (JSON.stringify(B.B) !== hadB || JSON.stringify(B.A) !== hadA) scheduleDraw();
  }
  async function abCall(cmd) {
    abBusy = true;
    abMsg({ record_b: "Recording B…", go_a: "Sending the cart to A…", go_b: "Sending the cart to B…", cancel: "Cancelling…" }[cmd], "muted");
    try {
      const r = await fetch(`/api/ab/${cmd}`, { method: "POST" });
      const j = await r.json().catch(() => ({ ok: false, message: r.statusText }));
      abMsg(j.message, j.ok ? "ok" : "err");
      abBusy = false;
      if (j.status) renderAB(j.status);
    } catch (e) {
      abMsg("No answer from the UI server: " + e.message, "err");
    } finally {
      abBusy = false;
    }
  }
  async function pollAB() {
    try { if (!abBusy) renderAB(await getJson("/api/ab/status")); }
    catch (e) { $("abText").textContent = "No status (UI server?)"; }
    finally { setTimeout(pollAB, 2000); }
  }
  function initAB() {
    if (!$("abCard")) return;
    $("abRecordB").onclick = () => abCall("record_b");
    $("abGoB").onclick = () => abCall("go_b");
    $("abGoA").onclick = () => abCall("go_a");
    $("abCancel").onclick = () => abCall("cancel");
    pollAB();
  }

  // camera-layer marks: polled on their own every 2 s (only while the overlay is on and the page is visible)
  let cameraMarks = { points: [], cell: null }, cameraBusy = false;
  async function pollCameraMarks() {
    const box = $("camToggle");
    if (!live || cameraBusy || document.hidden || (box && !box.checked)) return;
    cameraBusy = true;
    try {
      const m = await getJson("/api/camera_marks");
      const changed = m.points.length !== cameraMarks.points.length
        || m.points.some((v, k) => v !== cameraMarks.points[k]);
      cameraMarks = m;
      const info = $("camCount");
      if (info) info.textContent = m.points.length ? ` (${m.points.length / 2})` : "";
      if (changed) scheduleDraw();
    } catch (e) { /* the next poll tries again */ }
    finally { cameraBusy = false; }
  }

  async function init() {
    initExplore();
    initAB();
    const camBox = $("camToggle");
    if (camBox) {
      camBox.checked = localStorage.getItem("cartCamOverlay") !== "off";
      camBox.onchange = () => {
        localStorage.setItem("cartCamOverlay", camBox.checked ? "on" : "off");
        if (camBox.checked) pollCameraMarks(); else scheduleDraw();
      };
      setInterval(pollCameraMarks, 2000);
    }
    const memBox = $("memToggle");
    if (memBox) {
      memBox.checked = localStorage.getItem("cartMemOverlay") !== "off";
      memBox.onchange = () => {
        localStorage.setItem("cartMemOverlay", memBox.checked ? "on" : "off");
        if (live) scheduleDraw();
      };
    }
    readColors();
    new ResizeObserver(resize).observe(canvas);
    window.matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => {
      readColors();
      if (MAP) buildMapImage();
      if (live) scheduleDraw();
    });
    if (live) {
      canvas.classList.add("locked");
      CFG = await getJson("/api/config");
      resize();
      document.addEventListener("visibilitychange", () => {
        clearTimeout(pollTimer);
        nextFullPoll = 0;
        if (!document.hidden) poll();
      });
    } else {
      renderTask(true);
      const [grid, config] = await Promise.all([getJson("/api/map"), getJson("/api/config")]);
      CFG = config;
      loadMap(grid);
      requestAnimationFrame(draw);
    }
    poll();
  }
  init().catch((e) => { setConn(false); toast("Could not load the map: " + e.message); });
})();

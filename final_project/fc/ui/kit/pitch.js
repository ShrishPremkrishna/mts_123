// The overhead view: field (drawn pitch, or the field camera image with the calibrated overlays), robots,
// ball, targets, plans, predicted ball path. One canvas, redrawn every animation frame.
//
//   const pitch = createPitch(canvas, { state: () => S, view: () => "camera" | "map" });
//   pitch.goal("blue")       // ripple out of the net that blue scored into
//   pitch.camOk()            // true while the field camera picture is arriving
//
// Motion is snapshot interpolation: each object keeps its last timestamped observations (server clock minus
// the observation's age) and a playhead ~0.11 s behind the newest one, so 10 Hz state draws smoothly at 60 fps.
// Past the newest sample it extrapolates at most 0.15 s, then holds: a robot that is not seen stops on screen.
// Colours come from the CSS tokens, so the canvas and the HTML always agree.
//
// Needs: nothing from the kit (no imports). Colours and the display font are read once from the CSS tokens
// (tokens.css) in createPitch. Talks to the app only for the picture: GET /view.jpg (the clean camera frame), one
// request at a time, at most every 66 ms; everything else comes from the page's last /state through opts.state().
// Units: /state positions are metres in the play frame: origin at the field centre, x along the length (the west
// goal at -x is blue's own, the east at +x red's), y across, yaw in rad (0 = facing +x, positive toward +y). The
// canvas is in device pixels (CSS px * devicePixelRatio). mapping() builds the transform between them (M.p, M.s).
// Exports: fieldUi (view state shared with robots.js), FIELD_SHIFT, fieldKeys(ops), createPitch(canvas, opts).
// App not reachable: the page keeps handing over its last /state, so objects stop where they were last seen. After
// a failed picture request the drawn pitch takes the picture's place (a request that never ends leaves it up).
//
// Field overlay (Dec 1 floor ask): fence, keep-in band (the brain's wall margin, dashed), goal mouths with both posts,
// centre line / circle / spot and kickoff spots, from /state goals.geom (play frame, app.goals_state). Full and labelled
// while idle or editing, faint during a match / test, hidden with F (fieldUi.show). Edit goals (L, fieldKeys): the
// arrows move the selected goal the way they point on the picture, +/- the mouth width, X the other goal, Enter saves.

// View state shared by the pitch, the field keys and the Camera card (robots.js). show: lines visible (F); editing:
// Edit goals on (L); sel: the goal being edited (west | east); axes: where field +x / +y point on the picture, in px
// (draw() sets it every frame, fieldDir() reads it).
// pick(u, v): next camera click; big: the goal edit's 5 cm step (Shift with a key does the same once)
export const fieldUi = { show: true, editing: false, sel: "west", big: false, axes: null, pick: null };
// Shift+arrow = the big step: merge into bindKeys({ shift })
export const FIELD_SHIFT = Object.fromEntries(["left", "right", "up", "down"].map((d) => [`goals.${d}`, { big: true }]));

// the field axis (+-x or +-y, camera field frame) whose picture direction best matches an arrow key
function fieldDir(dir) {
  const want = { left: [-1, 0], right: [1, 0], up: [0, -1], down: [0, 1] }[dir];
  const A = fieldUi.axes || { ex: [1, 0], ey: [0, -1] };
  let best = null;
  for (const [fx, fy, v] of [[1, 0, A.ex], [-1, 0, [-A.ex[0], -A.ex[1]]], [0, 1, A.ey], [0, -1, [-A.ey[0], -A.ey[1]]]]) {
    const d = (v[0] * want[0] + v[1] * want[1]) / (Math.hypot(v[0], v[1]) || 1);
    if (!best || d > best.d) best = { d, f: [fx, fy] };
  }
  return best.f;
}

// keys for the field overlay and Edit goals (screen-local ops; the edits themselves are the goals.* server ops,
// idle + camera only). Returns ops for chaining.
// Keys: F lines, L edit / done, arrows move, X other goal, = or + wider, - or _ narrower (the same physical keys with
// and without Shift: kit names a key by the character typed), Enter save. All but F and L work only while editing.
export function fieldKeys(ops) {
  const G = (s) => (s && s.goals) || {};
  const editing = () => fieldUi.editing ? {} : { reason: "Arrow keys move a goal only while editing goals (Camera card: Edit goals)" };
  const step = (s, a) => { const st = G(s).step || [0.01, 0.05]; return (a && a.big) || fieldUi.big ? st[1] : st[0]; };
  const move = (dir) => (s, a) => { const [fx, fy] = fieldDir(dir), k = step(s, a);
    return ops.run("goals.nudge", { goal: fieldUi.sel, dx: fx * k, dy: fy * k }); };
  const width = (k) => (s) => ops.run("goals.nudge", { goal: fieldUi.sel, dw: k * step(s) });
  const toggle = (s) => {
    if (fieldUi.editing) {
      fieldUi.editing = false;
      if (!G(s).saved) ops.toast("Goal edit is live but NOT saved: Edit goals, then Save (Reset goes back to the fit)", "bad");
      return;
    }
    if (!G(s).editable) { ops.toast(G(s).reason || "Edit goals: camera only, idle only", "bad"); return; }
    fieldUi.editing = true; fieldUi.show = true;
  };
  ops.local({ name: "field.lines", label: "Lines", key: "F", run: () => { fieldUi.show = !fieldUi.show; },
              avail: () => ({ label: fieldUi.show ? "Hide lines" : "Show lines" }) })
     .local({ name: "goals.edit", label: "Edit goals", key: "L", run: toggle,
              avail: (s) => fieldUi.editing ? { label: "Done", state: "on" } : G(s).editable ? { label: "Edit goals" }
                : { reason: G(s).reason || "camera only", label: "Edit goals" } });
  for (const d of ["left", "right", "up", "down"])
    ops.local({ name: `goals.${d}`, label: "Move goal", key: `Arrow${d[0].toUpperCase()}${d.slice(1)}`, run: move(d), avail: editing });
  ops.local({ name: "goals.switch", label: "Other goal", key: "X", run: () => { fieldUi.sel = fieldUi.sel === "west" ? "east" : "west"; }, avail: editing })
     .local({ name: "goals.wider", label: "Wider", key: "=", run: width(1), avail: editing })
     .local({ name: "goals.wider2", label: "Wider", key: "+", run: width(1), avail: editing })
     .local({ name: "goals.narrower", label: "Narrower", key: "-", run: width(-1), avail: editing })
     .local({ name: "goals.narrower2", label: "Narrower", key: "_", run: width(-1), avail: editing })
     .local({ name: "goals.enter", label: "Save goals", key: "Enter", avail: editing,
              run: async () => { const r = await ops.run("goals.save", {}, { done: "Goals saved to field.json" }); if (r && r.ok) fieldUi.editing = false; } });
  return ops;
}

// D: how far the playhead runs behind the newest observation (s). EXTRAP: longest extrapolation past it (s). TRAIL_S:
// length of a robot's tail (s). PRED_H / PRED_STEP: horizon and step of the predicted ball path (s).
const D = 0.11, EXTRAP = 0.15, TRAIL_S = 1.4, PRED_H = 3.0, PRED_STEP = 0.1, TAU = Math.PI * 2;
const CORNER_R = 0.23;   // m (3/4 ft): the out-of-bounds corner marking. Visual only, not the brain's corner rule

// createPitch(canvas, opts) starts the frame loop at once and returns {canvas, goal(team), camOk()} (no current page
// reads canvas or camOk). opts.state(): the page's last /state (null before the first answer: nothing is drawn).
// opts.view(): "camera" = draw on the camera picture while the source is the camera and frames arrive; anything
// else = always the drawn pitch.
export function createPitch(cv, opts) {
  const css = getComputedStyle(document.documentElement), tok = (n) => css.getPropertyValue(n).trim();
  // The token colours are #rrggbb: the code appends two hex digits for alpha (COL[team] + "40"). CALM: the OS asks for
  // reduced motion, so most marching and pulsing is skipped (the kickoff spots still breathe, the goal ripple plays).
  const COL = { blue: tok("--c-blue"), red: tok("--c-red") }, SOFT = { blue: tok("--c-blue-soft"), red: tok("--c-red-soft") };
  const DEEP = { blue: tok("--c-blue-deep"), red: tok("--c-red-deep") }, VOLT = tok("--c-volt"), CHALK = tok("--c-ink"), STOP = tok("--c-stop");
  const DISPLAY = tok("--f-display"), CALM = matchMedia("(prefers-reduced-motion: reduce)").matches;
  let cx = cv.getContext("2d"), S = null, M = null, goalFx = null, last = performance.now();
  const tracks = {}, trails = {};
  const dpr = () => devicePixelRatio || 1;
  const teamOf = (rid) => ((S.robots.find((q) => q.id === rid)) || {}).team || "blue";

  // ---- motion ----
  // One observation into a track (tracks[key]). ts: the server time it was made (s). The last 10 are kept; a jump of
  // more than 0.8 m starts the track again, so a moved object does not slide across the field.
  function feed(key, ts, o) {
    let tr = tracks[key];
    if (!tr) tr = tracks[key] = { s: [], ph: null, at: 0 };
    const s = tr.s, l = s[s.length - 1];
    if (l && ts <= l.ts + 1e-4) return;                                             // same observation again
    if (l && Math.hypot(o.x - l.x, o.y - l.y) > 0.8) { s.length = 0; tr.ph = null; }   // teleport: no slide
    s.push({ ts, x: o.x, y: o.y, yaw: o.yaw }); if (s.length > 10) s.shift();
    tr.at = performance.now() / 1000;
  }
  const angLerp = (a, b, u) => a + Math.atan2(Math.sin(b - a), Math.cos(b - a)) * u;
  // The track's pose at its playhead. The playhead (tr.ph, server time) runs with the frame clock and is pulled toward
  // "newest observation + time since it arrived - D", so an early or late poll does not make the motion jump; more
  // than 0.4 s off, it snaps. Between two observations: linear (yaw the short way round); past the newest: extrapolated.
  function sample(key, nowS, dt) {
    const tr = tracks[key]; if (!tr || !tr.s.length) return null;
    const s = tr.s, n = s[s.length - 1], want = n.ts + (nowS - tr.at) - D;
    if (tr.ph === null || Math.abs(want - tr.ph) > 0.4) tr.ph = want;
    else tr.ph += dt + (want - tr.ph) * Math.min(1, dt * 5);
    const t = tr.ph;
    if (s.length === 1 || t <= s[0].ts) return { ...s[0] };
    for (let i = 1; i < s.length; i++) {
      if (t <= s[i].ts) {
        const a = s[i - 1], b = s[i], u = (t - a.ts) / Math.max(1e-6, b.ts - a.ts);
        return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, yaw: a.yaw === undefined ? undefined : angLerp(a.yaw, b.yaw, u) };
      }
    }
    const p = s[s.length - 2], g = Math.min(t - n.ts, EXTRAP) / Math.max(1e-3, n.ts - p.ts);
    return { x: n.x + (n.x - p.x) * g, y: n.y + (n.y - p.y) * g,
             yaw: n.yaw === undefined ? undefined : angLerp(n.yaw, n.yaw + Math.atan2(Math.sin(n.yaw - p.yaw), Math.cos(n.yaw - p.yaw)), g) };
  }
  // Once per new /state object: world (what the brain sees; each entry carries its age) into tracks w:<id> and wb, the
  // sim's truth (no age: it is of now) into t:<id> and tb. Tracks of objects the state no longer has are dropped.
  let ingested = null;
  function ingest(s) {
    if (s === ingested) return; ingested = s;
    const w = s.world || { robots: {} }, T = s.truth, keys = new Set();
    for (const [rid, o] of Object.entries(w.robots || {})) { feed("w:" + rid, s.t - (o.age || 0), o); keys.add("w:" + rid); }
    if (w.ball) { feed("wb", s.t - (w.ball.age || 0), w.ball); keys.add("wb"); }
    if (T) {
      for (const [rid, o] of Object.entries(T.robots || {})) { feed("t:" + rid, s.t, o); keys.add("t:" + rid); }
      if (T.ball) { feed("tb", s.t, T.ball); keys.add("tb"); }
    }
    for (const k of Object.keys(tracks)) if (!keys.has(k)) delete tracks[k];
  }

  // Pick colour (the Camera card: robots.js ballRow): the next click on the camera picture goes to fieldUi.pick(u, v),
  // u, v in [0, 1] of the camera frame. A click outside the picture, or on the drawn pitch, is ignored.
  cv.addEventListener("click", (e) => {
    if (!fieldUi.pick || !M || !M.cam) return;
    const rc = cv.getBoundingClientRect(), [ix, iy, iw, ih] = M.img;
    const u = ((e.clientX - rc.left) / rc.width * cv.width - ix) / iw, v = ((e.clientY - rc.top) / rc.height * cv.height - iy) / ih;
    if (u >= 0 && u <= 1 && v >= 0 && v <= 1) fieldUi.pick(u, v);
  });

  // ---- field camera picture ----
  // pollCam() runs every frame: GET /view.jpg, one request at a time, at most every 66 ms. A failed one (404: no frame
  // yet; app gone) clears camOk, so the drawn pitch shows, and the next try waits about a second.
  let camImg = null, camBusy = false, camT = 0, camOk = false;
  const camOn = () => opts.view() === "camera" && S && S.source === "camera" && camOk;
  function pollCam() {
    if (!S || S.source !== "camera" || camBusy || performance.now() - camT < 66) return;
    camBusy = true; camT = performance.now();
    const n = new Image();
    n.onload = () => { camImg = n; camOk = true; camBusy = false; };
    n.onerror = () => { camOk = false; camBusy = false; camT += 900; };
    n.src = "/view.jpg?t=" + Date.now();
  }

  // ---- mapping field (x, y) -> canvas px ----
  // M = {cam, ok, p(x, y, tag) -> [px, py], s, img}. On the camera picture: the picture is fitted into the canvas,
  // centred (img = [x, y, w, h] px), and a point goes through a homography from /state play.overlay (field m ->
  // picture 0..1): "floor" for things on the floor, "tag" for the plane at the robots' tag height (p's third
  // argument), so a token sits on the robot and not at its feet. No overlay (camera not calibrated): ok false, p gives
  // NaN and only the picture is drawn. Drawn pitch: one scale, origin at the canvas centre, y up, 0.36 m around the
  // field. s: px per metre; on the picture measured at the field centre (0.5 m along x), so sizes there are approximate.
  function mapping(W, H) {
    const F = S.field, ov = S.play.overlay;
    if (camOn() && camImg) {
      const ar = camImg.naturalWidth / camImg.naturalHeight, s = Math.min(W / ar, H);
      const iw = s * ar, ih = s, ix = (W - iw) / 2, iy = (H - ih) / 2;
      const hp = (h, x, y) => { const w = h[2][0] * x + h[2][1] * y + h[2][2];
        return [ix + iw * (h[0][0] * x + h[0][1] * y + h[0][2]) / w, iy + ih * (h[1][0] * x + h[1][1] * y + h[1][2]) / w]; };
      const p = (x, y, tag) => ov ? hp(tag ? ov.tag : ov.floor, x, y) : [NaN, NaN];
      const a = p(0, 0), b = p(0.5, 0);
      return { cam: true, img: [ix, iy, iw, ih], ok: !!ov, p, s: ov ? 2 * Math.hypot(b[0] - a[0], b[1] - a[1]) : 100 };
    }
    const m = 0.36, s = Math.min(W / (F.length + 2 * m), H / (F.width + 2 * m));
    return { cam: false, ok: true, s, p: (x, y) => [W / 2 + x * s, H / 2 - y * s] };
  }
  // poly: a path through field points (m), mapped by M.p; a list marked by tagged() uses the tag-height plane.
  // circlePts: a circle as field points, so on the picture it is drawn in perspective.
  const tagged = (pts, tag) => { pts.tag = tag; return pts; };
  function poly(pts, close = true) { cx.beginPath(); pts.forEach(([x, y], i) => i ? cx.lineTo(...M.p(x, y, pts.tag)) : cx.moveTo(...M.p(x, y, pts.tag))); if (close) cx.closePath(); }
  const circlePts = (x, y, r, n = 28) => Array.from({ length: n }, (_, i) => [x + r * Math.cos(i / n * TAU), y + r * Math.sin(i / n * TAU)]);
  const px = (m) => m * M.s;   // metres -> canvas px (approximate on the camera image)

  // The four corners are out of bounds (owner, Dec 3): a faint red quarter disc with small crosses, centred on each
  // corner of rect (4 points in order, field m: the field lines, or the fence on the camera picture) and inside it.
  // Display only; under the lines, robots and ball. Hidden with the lines (F) on the camera picture.
  function drawCorners(rect) {
    if (!Array.isArray(rect) || rect.length !== 4) return;
    const r = CORNER_R, step = r / 4, k = step * .22;
    cx.save(); cx.setLineDash([]); cx.lineWidth = Math.max(1, dpr()); cx.strokeStyle = STOP + "73"; cx.fillStyle = STOP + "26";
    rect.forEach((c, i) => {
      const a = rect[(i + 3) % 4], b = rect[(i + 1) % 4];   // the two neighbours: unit vectors u, v run along the edges
      const du = Math.hypot(a[0] - c[0], a[1] - c[1]) || 1, dv = Math.hypot(b[0] - c[0], b[1] - c[1]) || 1;
      const u = [(a[0] - c[0]) / du, (a[1] - c[1]) / du], v = [(b[0] - c[0]) / dv, (b[1] - c[1]) / dv];
      const at = (p, q) => [c[0] + u[0] * p + v[0] * q, c[1] + u[1] * p + v[1] * q];
      const arc = Array.from({ length: 13 }, (_, n) => at(r * Math.cos(n / 48 * TAU), r * Math.sin(n / 48 * TAU)));
      cx.save(); poly([c, ...arc]); cx.fill(); cx.clip(); cx.beginPath();
      for (let p = step / 2; p < r; p += step) for (let q = step / 2; q < r; q += step) {
        cx.moveTo(...M.p(...at(p - k, q - k))); cx.lineTo(...M.p(...at(p + k, q + k)));
        cx.moveTo(...M.p(...at(p - k, q + k))); cx.lineTo(...M.p(...at(p + k, q - k)));
      }
      cx.stroke(); cx.restore();
      poly(arc, false); cx.stroke();
    });
    cx.restore();
  }

  // ---- the drawn pitch, cached offscreen per size ----
  let pitchCache = null, pitchKey = "";
  // Paints the whole drawn pitch (background, grass stripes, light pools, goals, corners, lines, vignette) into the
  // context cx points at: drawField swaps cx to the offscreen cache for this call.
  function drawPitch(W, H) {
    const F = S.field, L = F.length / 2, Wd = F.width / 2, G = F.goal_width / 2, Dp = F.goal_depth, [ox, oy] = M.p(0, 0);
    const bg = cx.createRadialGradient(ox, oy, 0, ox, oy, Math.max(W, H) * .7);
    bg.addColorStop(0, "#123049"); bg.addColorStop(1, "#08131f"); cx.fillStyle = bg; cx.fillRect(0, 0, W, H);
    const ap = 0.16;
    cx.fillStyle = "#1a5a35"; poly([[-L - ap, Wd + ap], [L + ap, Wd + ap], [L + ap, -Wd - ap], [-L - ap, -Wd - ap]]); cx.fill();
    for (let i = 0, n = 12; i < n; i++) {
      const x0 = -L + i * 2 * L / n;
      cx.fillStyle = i % 2 ? "#1f6b3e" : "#237546";
      poly([[x0, Wd], [x0 + 2 * L / n + 0.002, Wd], [x0 + 2 * L / n + 0.002, -Wd], [x0, -Wd]]); cx.fill();
    }
    for (const [sx, sy] of [[-1, 1], [1, 1], [-1, -1], [1, -1]]) {   // floodlight pools
      const [lx, ly] = M.p(sx * L * .8, sy * Wd * .8), g = cx.createRadialGradient(lx, ly, 0, lx, ly, px(1.3));
      g.addColorStop(0, "#ffffff10"); g.addColorStop(1, "#ffffff00"); cx.fillStyle = g; cx.fillRect(0, 0, W, H);
    }
    cx.strokeStyle = "#c7d3df55"; cx.lineWidth = Math.max(2, px(0.02));
    poly([[-L - ap, Wd + ap], [L + ap, Wd + ap], [L + ap, -Wd - ap], [-L - ap, -Wd - ap]]); cx.stroke();
    for (const [sx, team] of [[-1, "blue"], [1, "red"]]) {          // goals: net + posts in the keeper's kit
      const box = [[sx * L, G], [sx * (L + Dp), G], [sx * (L + Dp), -G], [sx * L, -G]];
      cx.fillStyle = "#0b1726"; poly(box); cx.fill();
      cx.fillStyle = COL[team] + "40"; poly(box); cx.fill();
      cx.save(); poly(box); cx.clip(); cx.strokeStyle = "#ffffff26"; cx.lineWidth = 1;
      for (let k = -2; k <= 2; k += 0.06) { poly([[sx * L, -G + k], [sx * (L + Dp), -G + k + Dp * 1.2]], false); cx.stroke(); poly([[sx * L, G - k], [sx * (L + Dp), G - k - Dp * 1.2]], false); cx.stroke(); }
      cx.restore();
      cx.strokeStyle = CHALK + "aa"; cx.lineWidth = Math.max(1.5, px(0.012)); poly(box.slice(), false); cx.stroke();
      cx.strokeStyle = COL[team]; cx.lineWidth = Math.max(4, px(0.035)); cx.lineCap = "round"; poly([[sx * L, G], [sx * L, -G]], false); cx.stroke(); cx.lineCap = "butt";
    }
    drawCorners([[-L, Wd], [L, Wd], [L, -Wd], [-L, -Wd]]);
    cx.strokeStyle = CHALK + "e6"; cx.lineWidth = Math.max(2, px(0.018)); cx.shadowColor = "#ffffff55"; cx.shadowBlur = 6 * dpr();
    poly([[-L, Wd], [L, Wd], [L, -Wd], [-L, -Wd]]); cx.stroke();
    poly([[0, Wd], [0, -Wd]], false); cx.stroke();
    poly(circlePts(0, 0, 0.25, 64)); cx.stroke();
    cx.shadowBlur = 0; cx.fillStyle = CHALK; poly(circlePts(0, 0, 0.018, 12)); cx.fill();
    const v = cx.createRadialGradient(ox, oy, Math.min(W, H) * .35, ox, oy, Math.max(W, H) * .75);
    v.addColorStop(0, "#00000000"); v.addColorStop(1, "#00000070"); cx.fillStyle = v; cx.fillRect(0, 0, W, H);
  }
  // ---- field overlay ----
  // 0 hidden (F), 1 faint (a match / test runs), 2 full + labels (idle, or editing goals)
  function overlayLevel() {
    if (fieldUi.editing) return 2;
    if (!fieldUi.show) return 0;
    return S.mode === "idle" && !S.play.flow ? 2 : 1;
  }
  function tagText(text, at, col, fs, sel) {   // a label in screen space on a dark pill, kept inside the canvas
    const [x0, y0] = M.p(at[0], at[1]);
    if (!isFinite(x0) || !isFinite(y0)) return;
    cx.save(); cx.font = `700 ${fs}px ${DISPLAY}`; cx.textBaseline = "middle";
    const w = cx.measureText(text).width + fs * .9, h = fs * 1.45;
    const x = Math.max(2, Math.min(cv.width - w - 2, x0 - w / 2)), y = Math.max(2, Math.min(cv.height - h - 2, y0 - h / 2));
    cx.fillStyle = sel ? VOLT : "#08131fd9"; cx.beginPath(); cx.roundRect(x, y, w, h, h * .25); cx.fill();
    if (!sel) { cx.strokeStyle = col; cx.lineWidth = Math.max(1, fs * .08); cx.stroke(); }
    cx.fillStyle = sel ? "#08131f" : col; cx.fillText(text, x + fs * .45, y + h / 2 + fs * .06); cx.restore();
  }
  // The calibrated field overlay from /state goals.geom (play frame, m): level 1 = fence and goal lines, faint;
  // level 2 = everything with labels, and the edit HUD while editing. Returns false when the state has no geom, so
  // drawField can fall back.
  function drawOverlay(level, now) {
    const g = S.goals && S.goals.geom;
    if (!g) return false;
    const lw = (k) => Math.max(1, k * dpr()), full = level === 2, edit = fieldUi.editing;
    const stroke2 = (pts, col, w, close) => {   // dark outline under a bright line: readable on any floor
      cx.strokeStyle = "#000000b3"; cx.lineWidth = w + lw(3); poly(pts, close); cx.stroke();
      cx.strokeStyle = col; cx.lineWidth = w; poly(pts, close); cx.stroke();
    };
    cx.save(); cx.lineJoin = "round"; cx.lineCap = "round";
    if (!full) {                                  // during play: faint fence + goal lines only
      cx.globalAlpha = .5;
      cx.strokeStyle = CHALK; cx.lineWidth = lw(1.5); poly(g.fence); cx.stroke();
      for (const gl of Object.values(g.goals)) { cx.strokeStyle = COL[gl.team]; cx.lineWidth = lw(3); poly(gl.posts, false); cx.stroke(); }
      cx.restore(); return true;
    }
    for (const gl of Object.values(g.goals)) { cx.fillStyle = COL[gl.team] + "44"; poly(gl.box); cx.fill(); }
    stroke2(g.fence, CHALK, lw(3), true);
    cx.save(); cx.setLineDash([lw(11), lw(7)]); cx.lineCap = "butt"; cx.strokeStyle = "#000000a0"; cx.lineWidth = lw(5); poly(g.keepin); cx.stroke();
    cx.strokeStyle = VOLT; cx.lineWidth = lw(2.5); poly(g.keepin); cx.stroke(); cx.restore();
    stroke2(g.centre, CHALK, lw(2.5), false);
    stroke2(circlePts(0, 0, g.circle_r, 48), CHALK, lw(2.5), true);
    cx.fillStyle = CHALK; poly(circlePts(0, 0, 0.025, 14)); cx.fill();
    for (const [team, [x, y]] of Object.entries(g.kickoff)) {   // kickoff spots: a cross in the kit colour
      const k = 0.07;
      stroke2([[x - k, y], [x + k, y]], SOFT[team], lw(2.5), false); stroke2([[x, y - k], [x, y + k]], SOFT[team], lw(2.5), false);
    }
    const fs = Math.max(11 * dpr(), Math.min(17 * dpr(), cv.width / 75));
    for (const [name, gl] of Object.entries(g.goals)) {
      const sel = edit && fieldUi.sel === name, col = COL[gl.team];
      if (sel) { cx.save(); cx.globalAlpha = CALM ? .7 : .45 + .35 * Math.sin(now / 220); cx.strokeStyle = VOLT; cx.lineWidth = lw(16); poly(gl.posts, false); cx.stroke(); cx.restore(); }
      stroke2(gl.posts, col, lw(sel ? 7 : 6), false);
      for (const [px0, py0] of gl.posts) {        // both posts: white disc, kit ring
        const [qx, qy] = M.p(px0, py0), R = lw(6.5);
        cx.fillStyle = "#fff"; cx.beginPath(); cx.arc(qx, qy, R, 0, TAU); cx.fill();
        cx.strokeStyle = col; cx.lineWidth = lw(2.5); cx.stroke();
      }
      const bx = gl.box, out = [(bx[1][0] + bx[2][0]) / 2, 0];
      tagText(`${gl.team.toUpperCase()} GOAL${sel ? " · EDITING" : ""}`, out, gl.team === "blue" ? SOFT.blue : SOFT.red, fs, sel);
    }
    const fl = g.fence, kp = g.keepin;
    tagText("FENCE", [(fl[0][0] + fl[1][0]) / 2, (fl[0][1] + fl[1][1]) / 2], CHALK, fs * .85);
    tagText(`KEEP-IN ${g.margin.toFixed(2)} m`, [(kp[2][0] + kp[3][0]) / 2, kp[2][1]], VOLT, fs * .85);
    for (const [team, [x, y]] of Object.entries(g.kickoff)) tagText("KICKOFF", [x, y - 0.13], SOFT[team], fs * .75);
    cx.restore();
    if (edit) drawEditHud(fs);
    return true;
  }
  function drawEditHud(fs) {   // what is selected, the edit so far, the keys
    const G = S.goals || {}, e = G.edit || {}, sel = fieldUi.sel, cm = (v) => { const c = Math.round((v || 0) * 100); return `${c >= 0 ? "+" : "−"}${Math.abs(c)} cm`; };
    const team = sel === "west" ? "BLUE" : "RED", wd = (e.goal_width != null ? e.goal_width : G.default_width || 0).toFixed(2);
    const lines = [[`EDIT GOALS · ${team} GOAL (${sel})`, VOLT],
      [`line ${cm(e[sel + "_dx"])} · mouth ${cm(e[sel + "_dy"])} · width ${wd} m · ${G.saved ? "saved" : "NOT SAVED"}`, G.saved ? CHALK : "#ffb020"],
      ["Buttons: top right of the picture · keys: ←→↑↓ move (Shift ×5) · +/− width · X other goal · Enter save · L done", "#a9b8c9"]];
    const x0 = (M.img ? M.img[0] : 0) + fs * .8, y0 = (M.img ? M.img[1] : 0) + fs * 3, lh = fs * 1.4;   // below the chips
    cx.save(); cx.font = `700 ${fs}px ${DISPLAY}`; cx.textBaseline = "middle";
    const w = Math.max(...lines.map(([t]) => cx.measureText(t).width)) + fs * 1.4;
    cx.fillStyle = "#08131fe6"; cx.beginPath(); cx.roundRect(x0, y0, w, lh * lines.length + fs * .6, fs * .4); cx.fill();
    cx.fillStyle = VOLT; cx.fillRect(x0, y0, fs * .25, lh * lines.length + fs * .6);
    lines.forEach(([t, c], i) => { cx.fillStyle = c; cx.fillText(t, x0 + fs * .8, y0 + fs * .3 + lh * (i + .5)); });
    cx.restore();
  }
  // The field for this frame. Camera picture: the frame, then the corner marks and the overlay (if calibrated and not
  // hidden). Drawn pitch: it does not change between frames, so it is painted once into an offscreen canvas and
  // copied; repainted when the canvas size or the field dimensions change. Then, on either, the match's floor marks:
  // kickoff spots and the first-ball spot (phase kickoff), the free kick's kicker spot (stages walk, place) and the
  // ring where the ball goes (stage place).
  function drawField(W, H, now) {
    const F = S.field, L = F.length / 2, Wd = F.width / 2, G = F.goal_width / 2, Dp = F.goal_depth;
    if (M.cam) {
      cx.drawImage(camImg, ...M.img);
      if (!M.ok) return;
      const lv = overlayLevel(), gm = S.goals && S.goals.geom;
      if (lv) drawCorners(gm ? gm.fence : [[-L, Wd], [L, Wd], [L, -Wd], [-L, -Wd]]);
      if (lv && !drawOverlay(lv, now)) {   // (an app without goals.geom: the old thin lines)
        cx.strokeStyle = "#ffffff66"; cx.lineWidth = 1.5 * dpr();
        poly([[-L, Wd], [L, Wd], [L, -Wd], [-L, -Wd]]); cx.stroke();
        poly([[0, Wd], [0, -Wd]], false); cx.stroke(); poly(circlePts(0, 0, 0.25, 48)); cx.stroke();
        for (const [sx, team] of [[-1, "blue"], [1, "red"]]) {
          cx.fillStyle = COL[team] + "38"; poly([[sx * L, G], [sx * (L + Dp), G], [sx * (L + Dp), -G], [sx * L, -G]]); cx.fill();
          cx.strokeStyle = COL[team]; cx.lineWidth = 5 * dpr(); poly([[sx * L, G], [sx * L, -G]], false); cx.stroke();
        }
      }
    } else {
      const key = [W, H, F.length, F.width, F.goal_width, F.goal_depth].join();
      if (key !== pitchKey) {
        pitchKey = key; pitchCache = pitchCache || document.createElement("canvas"); pitchCache.width = W; pitchCache.height = H;
        const keep = cx; cx = pitchCache.getContext("2d"); drawPitch(W, H); cx = keep;
      }
      cx.drawImage(pitchCache, 0, 0);
      if (fieldUi.editing) drawOverlay(2, now);
    }
    const f = S.play.flow;
    if (f && f.phase === "kickoff") {        // kickoff spots, breathing
      const fr = S.params.kickoff_x_frac || 0.27;
      for (const rid of f.playing) {
        const team = teamOf(rid), x = (team === "blue" ? -1 : 1) * fr * F.length;
        cx.save(); cx.setLineDash([6 * dpr(), 5 * dpr()]); cx.lineDashOffset = CALM ? 0 : -now / 60; cx.strokeStyle = SOFT[team]; cx.lineWidth = 2.5 * dpr();
        cx.globalAlpha = .6 + .4 * Math.sin(now / 300); poly(circlePts(x, 0, F.robot_radius)); cx.stroke(); cx.restore();
      }
      const bs = f.ball_spot;
      if (Array.isArray(bs) && (bs[0] || bs[1])) {   // after a free kick: the ball spot nearer the winner, a ring
        cx.save(); cx.strokeStyle = VOLT; cx.lineWidth = Math.max(2, px(0.012)); cx.globalAlpha = CALM ? .9 : .65 + .35 * Math.sin(now / 300);
        poly(circlePts(bs[0], bs[1], F.ball_radius * 1.5, 28)); cx.stroke(); cx.restore();
      }
    }
    const fk = f && f.phase === "free_kick" ? f.free_kick : null;
    if (fk && (fk.stage === "walk" || fk.stage === "place") && Array.isArray(fk.spot)) {   // free kick: the kicker's spot, breathing, with its heading
      const [x, y, yaw] = fk.spot, team = fk.kicker === "red" ? "red" : "blue", r = F.robot_radius;
      cx.save(); cx.setLineDash([6 * dpr(), 5 * dpr()]); cx.lineDashOffset = CALM ? 0 : -now / 60; cx.strokeStyle = SOFT[team]; cx.lineWidth = 2.5 * dpr();
      cx.globalAlpha = .6 + .4 * Math.sin(now / 300); poly(circlePts(x, y, r)); cx.stroke();
      if (isFinite(yaw)) { cx.setLineDash([]); poly([[x + Math.cos(yaw) * r * .6, y + Math.sin(yaw) * r * .6], [x + Math.cos(yaw) * r * 1.35, y + Math.sin(yaw) * r * 1.35]], false); cx.stroke(); }
      cx.restore();
    }
    if (fk && fk.stage === "place" && Array.isArray(fk.ball_target)) {   // where the ball goes: a ring at the paw
      const [x, y] = fk.ball_target, r = F.ball_radius;
      cx.save(); cx.strokeStyle = VOLT; cx.lineWidth = Math.max(2, px(0.012)); cx.globalAlpha = CALM ? .9 : .65 + .35 * Math.sin(now / 300);
      poly(circlePts(x, y, r * 1.5, 28)); cx.stroke();
      cx.setLineDash([px(0.02), px(0.015)]); cx.lineDashOffset = CALM ? 0 : -now / 60; poly(circlePts(x, y, r * 2.2, 36)); cx.stroke(); cx.restore();
    }
  }

  // ---- objects ----
  function drawToken(p, team, alpha, hollow, tag) {     // kit-coloured token with a nose where it faces
    const r = S.field.robot_radius * 0.86, yaw = p.yaw || 0, c = Math.cos(yaw), s = Math.sin(yaw);
    const T = (u, v) => [p.x + c * u - s * v, p.y + s * u + c * v];
    const [qx, qy] = M.p(p.x, p.y, tag), R = px(r);
    cx.save(); cx.globalAlpha = alpha;
    if (!hollow) { cx.fillStyle = "#0000004d"; cx.beginPath(); cx.ellipse(qx + R * .12, qy + R * .18, R * 1.02, R * .96, 0, 0, TAU); cx.fill(); }
    const disk = tagged(circlePts(p.x, p.y, r, 40), tag);
    if (hollow) { cx.fillStyle = COL[team] + "40"; poly(disk); cx.fill(); }
    else { const g = cx.createRadialGradient(qx - R * .3, qy - R * .35, R * .1, qx, qy, R * 1.05); g.addColorStop(0, SOFT[team]); g.addColorStop(.55, COL[team]); g.addColorStop(1, DEEP[team]);
           cx.fillStyle = g; poly(disk); cx.fill(); }
    cx.strokeStyle = "#ffffff"; cx.lineWidth = Math.max(2, R * .1); poly(disk); cx.stroke();
    if (hollow) { cx.strokeStyle = COL[team]; cx.lineWidth = Math.max(1.5, R * .06); poly(disk); cx.stroke(); }
    if (p.yaw !== undefined) {
      const nose = tagged([T(r * 1.55, 0), T(r * 1.02, r * .42), T(r * 1.02, -r * .42)], tag);
      cx.fillStyle = hollow ? COL[team] : "#ffffff"; cx.strokeStyle = hollow ? "#fff" : DEEP[team]; cx.lineWidth = Math.max(1, R * .05);
      poly(nose); cx.fill(); cx.stroke();
      const chev = tagged([T(-r * .25, r * .42), T(r * .45, 0), T(-r * .25, -r * .42), T(-r * .02, 0)], tag);
      cx.fillStyle = hollow ? "#ffffffdd" : "#ffffffee"; poly(chev); cx.fill();
    }
    cx.restore();
  }
  function drawSeen(p, team) {   // sim only: where the camera thinks it is
    const r = S.field.robot_radius;
    cx.save(); cx.strokeStyle = SOFT[team]; cx.globalAlpha = .85; cx.lineWidth = Math.max(1.5, px(0.012));
    cx.setLineDash([px(0.035), px(0.025)]); poly(circlePts(p.x, p.y, r, 40)); cx.stroke(); cx.setLineDash([]);
    if (p.yaw !== undefined) { poly([[p.x + Math.cos(p.yaw) * r * .7, p.y + Math.sin(p.yaw) * r * .7], [p.x + Math.cos(p.yaw) * r * 1.2, p.y + Math.sin(p.yaw) * r * 1.2]], false); cx.stroke(); }
    cx.restore();
  }
  // a robot the camera lost (its pose older than stale_stop_s): a grey dashed ring where it was last seen
  function drawLost(p, tag) {
    cx.save(); cx.strokeStyle = "#c7d3df"; cx.globalAlpha = .7; cx.lineWidth = Math.max(2, px(0.014)); cx.setLineDash([px(0.03), px(0.03)]);
    poly(tagged(circlePts(p.x, p.y, S.field.robot_radius, 40), tag)); cx.stroke(); cx.restore();
  }
  // name + role tag above the robot (screen space, upright on the camera image); placed tags are returned so
  // the next one moves up instead of covering it
  function drawLabel(p, rid, team, tag, lost, placed) {
    const pr = S.play.robots[rid] || {}, role = lost ? "NOT SEEN" : pr.playing ? (pr.role === "attack" ? "ATTACK" : pr.role === "defend" ? "DEFEND" : "") : "";
    const [x, y0] = M.p(p.x, p.y, tag), fs = Math.max(13 * dpr(), Math.min(26 * dpr(), px(0.075)));
    cx.save(); cx.font = `700 ${fs}px ${DISPLAY}`; cx.textBaseline = "middle";
    const name = rid.toUpperCase(), pad = fs * .45, w1 = cx.measureText(name).width + 2 * pad, w2 = role ? cx.measureText(role).width + 2 * pad : 0, h = fs * 1.25;
    const x0 = x - (w1 + w2) / 2, sk = h * .22;
    let y = y0 - px(S.field.robot_radius) * 1.15 - fs * .5;
    for (const b of placed) if (x0 < b.x1 && x0 + w1 + w2 > b.x0 && y > b.y0 - h && y - h < b.y1) y = b.y0 - 2;
    placed.push({ x0, x1: x0 + w1 + w2, y0: y - h, y1: y });
    const para = (a, wd, fill) => { cx.beginPath(); cx.moveTo(a + sk, y - h); cx.lineTo(a + wd + sk, y - h); cx.lineTo(a + wd - sk, y); cx.lineTo(a - sk, y); cx.closePath(); cx.fillStyle = fill; cx.fill(); };
    cx.shadowColor = "#0008"; cx.shadowBlur = 8 * dpr(); cx.shadowOffsetY = 2 * dpr();
    para(x0, w1, lost ? "#5f7590" : COL[team]); cx.shadowBlur = 0; cx.shadowOffsetY = 0;
    if (role) para(x0 + w1, w2, lost ? "#2a3a4d" : "#ffffff");
    cx.fillStyle = "#fff"; cx.fillText(name, x0 + pad, y - h / 2 + fs * .08);
    if (role) { cx.fillStyle = lost ? "#c7d3df" : DEEP[team]; cx.fillText(role, x0 + w1 + pad, y - h / 2 + fs * .08); }
    cx.restore();
  }
  // ghost: rings, no disc: the ball as the brain sees it, over the sim's true ball or over the real one in the picture
  function drawBall(b, ghost) {
    const r = S.field.ball_radius, pts = circlePts(b.x, b.y, r, 28), [qx, qy] = M.p(b.x, b.y), R = px(r);
    cx.save();
    if (ghost) { cx.setLineDash([px(0.025), px(0.018)]); cx.strokeStyle = M.cam ? "#fff" : VOLT; cx.lineWidth = Math.max(2, R * .16); poly(pts); cx.stroke();
                 if (M.cam) { cx.setLineDash([]); cx.strokeStyle = VOLT; cx.lineWidth = Math.max(1.5, R * .08); poly(circlePts(b.x, b.y, r * 1.25, 28)); cx.stroke(); } }
    else {
      cx.fillStyle = "#0000005a"; cx.beginPath(); cx.ellipse(qx + R * .25, qy + R * .3, R, R * .92, 0, 0, TAU); cx.fill();
      cx.shadowColor = VOLT; cx.shadowBlur = R * 1.2;
      const g = cx.createRadialGradient(qx - R * .35, qy - R * .4, R * .1, qx, qy, R); g.addColorStop(0, "#fff6c8"); g.addColorStop(.5, VOLT); g.addColorStop(1, "#d39b00");
      cx.fillStyle = g; poly(pts); cx.fill(); cx.shadowBlur = 0;
      cx.strokeStyle = "#5a4100aa"; cx.lineWidth = Math.max(1, R * .07);
      cx.beginPath(); cx.arc(qx, qy, R * .55, -.6, 1.9); cx.stroke();
    }
    cx.restore();
  }
  function drawTarget(tgt, team, now) {   // a slowly turning reticle with a ping
    const [x, y] = M.p(tgt[0], tgt[1]), R = Math.max(9 * dpr(), px(0.07)), col = SOFT[team], rot = CALM ? 0 : now / 1400;
    cx.save(); cx.strokeStyle = col; cx.lineWidth = Math.max(2, R * .14); cx.shadowColor = "#000a"; cx.shadowBlur = 4 * dpr();
    cx.beginPath(); cx.arc(x, y, R, 0, TAU); cx.stroke();
    for (let k = 0; k < 4; k++) { const a = rot + k * Math.PI / 2; cx.beginPath(); cx.moveTo(x + Math.cos(a) * R * 1.25, y + Math.sin(a) * R * 1.25); cx.lineTo(x + Math.cos(a) * R * 1.7, y + Math.sin(a) * R * 1.7); cx.stroke(); }
    cx.fillStyle = col; cx.beginPath(); cx.arc(x, y, R * .22, 0, TAU); cx.fill();
    if (!CALM) { const u = (now % 1400) / 1400; cx.globalAlpha = .6 * (1 - u); cx.lineWidth = Math.max(1.5, R * .08); cx.beginPath(); cx.arc(x, y, R * (1 + 1.4 * u), 0, TAU); cx.stroke(); }
    cx.restore();
  }
  function curve(q) {   // a smooth curve through screen points (midpoint quadratic spline)
    cx.beginPath(); cx.moveTo(...q[0]);
    for (let i = 1; i < q.length - 1; i++) cx.quadraticCurveTo(q[i][0], q[i][1], (q[i][0] + q[i + 1][0]) / 2, (q[i][1] + q[i + 1][1]) / 2);
    cx.lineTo(...q[q.length - 1]);
  }
  function drawPlan(p, team, plan, now) {   // the brain's committed path (debug "plan": [[x, y], ...])
    const pts = plan.filter((q) => Array.isArray(q) && isFinite(q[0]) && isFinite(q[1]));
    if (!pts.length) return;
    const q = [M.p(p.x, p.y, M.cam), ...pts.map((v) => M.p(v[0], v[1]))];
    cx.save(); cx.lineCap = "round"; cx.lineJoin = "round";
    cx.strokeStyle = COL[team] + "55"; cx.lineWidth = Math.max(6, px(0.05)); curve(q); cx.stroke();
    cx.strokeStyle = SOFT[team]; cx.lineWidth = Math.max(2.5, px(0.016));
    cx.setLineDash([px(0.05), px(0.035)]); cx.lineDashOffset = CALM ? 0 : -now / 25; curve(q); cx.stroke();
    cx.restore();
  }
  function drawAim(p, team, tgt, now) {    // no plan: a faint marching line to the target
    cx.save(); cx.strokeStyle = SOFT[team]; cx.globalAlpha = .7; cx.lineWidth = Math.max(1.5, px(0.012)); cx.lineCap = "round";
    cx.setLineDash([px(0.02), px(0.045)]); cx.lineDashOffset = CALM ? 0 : -now / 30;
    cx.beginPath(); cx.moveTo(...M.p(p.x, p.y, M.cam)); cx.lineTo(...M.p(tgt[0], tgt[1])); cx.stroke(); cx.restore();
  }
  function drawTrail(rid, p, team, nowS, tag) {   // a short comet tail behind each robot
    const tr = trails[rid] || (trails[rid] = []);
    if (p && (!tr.length || nowS - tr[tr.length - 1].t > 0.033)) {
      if (tr.length && Math.hypot(p.x - tr[tr.length - 1].x, p.y - tr[tr.length - 1].y) > 0.5) tr.length = 0;
      tr.push({ x: p.x, y: p.y, t: nowS });
    }
    while (tr.length && nowS - tr[0].t > TRAIL_S) tr.shift();
    if (tr.length < 2) return;
    const q = tr.map((v) => M.p(v.x, v.y, tag)), wmax = px(S.field.robot_radius) * 1.1;
    cx.save(); cx.lineCap = "round"; cx.strokeStyle = COL[team];
    for (let i = 1; i < q.length; i++) {
      const u = 1 - (nowS - tr[i].t) / TRAIL_S;
      cx.globalAlpha = .32 * u * u; cx.lineWidth = Math.max(1, wmax * u);
      cx.beginPath(); cx.moveTo(...q[i - 1]); cx.lineTo(...q[i]); cx.stroke();
    }
    cx.restore();
  }
  // predicted ball path: the brain's rolling model (straight line, deceleration ball_decel, kept on the field)
  function ballPath(b, v) {
    const sp = Math.hypot(v.vx || 0, v.vy || 0);
    if (sp < 0.05) return [];
    const a = Math.max(1e-6, +S.params.ball_decel || 0.45), F = S.field, r = F.ball_radius, out = [];
    const lx = F.length / 2 - r, ly = F.width / 2 - r, cl = (q, m) => Math.max(-m, Math.min(m, q)), hEnd = Math.min(PRED_H, sp / a);
    for (let h = PRED_STEP; h <= hEnd + 1e-9; h += PRED_STEP) {
      const s = (sp * h - 0.5 * a * h * h) / sp;
      out.push([cl(b.x + v.vx * s, lx), cl(b.y + v.vy * s, ly), h]);
    }
    out.stopped = sp / a <= PRED_H;
    return out;
  }
  // the predicted path as a fading streak with dots running along it, and a dashed ring where the ball would stop
  function drawPrediction(b, v, now) {
    const pts = ballPath(b, v);
    if (!pts.length) return;
    const q = [[...M.p(b.x, b.y), 0], ...pts.map(([x, y, h]) => [...M.p(x, y), h])], R = px(S.field.ball_radius);
    cx.save(); cx.lineCap = "round"; cx.strokeStyle = VOLT;
    for (let i = 1; i < q.length; i++) {
      const u = 1 - q[i][2] / (PRED_H + PRED_STEP);
      cx.globalAlpha = .5 * u; cx.lineWidth = Math.max(2, R * (.35 + 1.1 * u));
      cx.beginPath(); cx.moveTo(q[i - 1][0], q[i - 1][1]); cx.lineTo(q[i][0], q[i][1]); cx.stroke();
    }
    if (!CALM && q.length > 2) {
      cx.fillStyle = "#fffbe6";
      for (let k = 0; k < 3; k++) {
        const u = ((now / 1100) + k / 3) % 1, f = u * (q.length - 1), i = Math.floor(f), w = f - i, a = q[i], c = q[Math.min(i + 1, q.length - 1)];
        cx.globalAlpha = .9 * (1 - u); cx.beginPath(); cx.arc(a[0] + (c[0] - a[0]) * w, a[1] + (c[1] - a[1]) * w, Math.max(2, R * .28 * (1 - u * .6)), 0, TAU); cx.fill();
      }
    }
    if (pts.stopped) {
      const e = q[q.length - 1]; cx.globalAlpha = .9; cx.strokeStyle = VOLT; cx.lineWidth = Math.max(2, R * .14); cx.setLineDash([R * .3, R * .22]);
      cx.beginPath(); cx.arc(e[0], e[1], R * .95, 0, TAU); cx.stroke();
    }
    cx.restore();
  }
  function drawGoalFx(now) {   // rings ripple out of the net that was scored into
    if (!goalFx) return;
    const el = (now - goalFx.t0) / 1000; if (el > 2.2) { goalFx = null; return; }
    const F = S.field, sx = goalFx.team === "blue" ? 1 : -1, [x, y] = M.p(sx * F.length / 2, 0);
    cx.save(); cx.strokeStyle = COL[goalFx.team];
    for (let k = 0; k < 3; k++) {
      const u = el / 1.6 - k * .18; if (u <= 0 || u >= 1) continue;
      cx.globalAlpha = .8 * (1 - u); cx.lineWidth = Math.max(3, px(0.05) * (1 - u));
      cx.beginPath(); cx.arc(x, y, px(0.2 + 1.6 * u), 0, TAU); cx.stroke();
    }
    cx.restore();
  }

  // ---- frame ----
  // One animation frame, whatever the poll rate: read the page's state, feed new observations to the tracks, draw.
  // dt: seconds since the last frame, capped at 0.1.
  function frame(now) {
    requestAnimationFrame(frame);
    const dt = Math.min(0.1, (now - last) / 1000); last = now;
    S = opts.state(); if (!S) return;
    try { ingest(S); draw(now, dt); } catch (e) { console.error("pitch", e); }   // a drawing bug must not stop the loop
  }
  // Order, bottom to top: field, each robot's tail / plan / target, goal ripple, predicted ball path, ball(s), robot
  // tokens, labels. Per robot: truth = the sim's pose (solid token); seen = the pose the brain has (alone: the token,
  // hollow and at tag height on the picture; with a truth: a dashed ring; lost: a grey ring). Robots that do not
  // play are dimmed.
  function draw(now, dt) {
    pollCam();
    const W = Math.round(cv.clientWidth * dpr()), H = Math.round(cv.clientHeight * dpr());
    if (!W || !H) return;
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    cx.clearRect(0, 0, W, H);
    M = mapping(W, H);
    cv.style.cursor = fieldUi.pick && M.cam ? "crosshair" : "";
    if (M.ok) { const o = M.p(0, 0), ax = M.p(1, 0), ay = M.p(0, 1);   // picture directions of +x / +y (arrow keys)
      if ([...o, ...ax, ...ay].every(isFinite)) fieldUi.axes = { ex: [ax[0] - o[0], ax[1] - o[1]], ey: [ay[0] - o[0], ay[1] - o[1]] }; }
    if (fieldUi.editing && S.goals && !S.goals.editable) fieldUi.editing = false;   // a match / test started
    drawField(W, H, now);
    if (!M.ok) return;
    const nowS = now / 1000, T = S.truth, Wd = S.world || { robots: {} }, stale = +S.params.stale_stop_s || 0.5;
    const ids = [...new Set([...Object.keys(Wd.robots || {}), ...Object.keys((T && T.robots) || {})])], pose = {};
    for (const rid of ids) {
      const truth = T && T.robots[rid] ? sample("t:" + rid, nowS, dt) : null, seen = Wd.robots[rid] ? sample("w:" + rid, nowS, dt) : null;
      pose[rid] = { truth, seen, lost: !Wd.robots[rid] || Wd.robots[rid].age > stale, anchor: truth || seen, tag: M.cam && !truth };
    }
    for (const rid of Object.keys(trails)) if (!pose[rid]) delete trails[rid];
    for (const rid of ids) {   // under everything: trails, plans, targets
      const p = pose[rid], tm = teamOf(rid), d = S.debug[rid] || {};
      if (!p.anchor) continue;
      drawTrail(rid, p.anchor, tm, nowS, p.tag);
      if (!(S.play.robots[rid] || {}).playing || p.lost) continue;
      if (Array.isArray(d.plan) && d.plan.length) drawPlan(p.anchor, tm, d.plan, now);
      else if (d.target) drawAim(p.anchor, tm, d.target, now);
      if (d.target) drawTarget(d.target, tm, now);
    }
    drawGoalFx(now);
    const bt = T && T.ball ? sample("tb", nowS, dt) : null, bw = Wd.ball ? sample("wb", nowS, dt) : null;
    if (bw && Wd.ball.age < 1.0) drawPrediction(bw, Wd.ball, now);
    if (bt) drawBall(bt, false);
    if (bw) drawBall(bw, !!bt || M.cam);
    const placed = [];
    for (const rid of ids) {
      const p = pose[rid], tm = teamOf(rid), alpha = (S.play.robots[rid] || {}).playing ? 1 : .55;
      if (p.truth) drawToken(p.truth, tm, alpha, false, false);
      if (p.seen) { if (p.lost) drawLost(p.seen, M.cam); else if (p.truth) drawSeen(p.seen, tm); else drawToken(p.seen, tm, alpha, M.cam, M.cam); }
      if (p.anchor) drawLabel(p.anchor, rid, tm, p.tag, p.lost, placed);
    }
  }
  requestAnimationFrame(frame);
  return {
    canvas: cv,
    goal(team) { goalFx = { team, t0: performance.now() }; },
    camOk: () => camOk,
  };
}

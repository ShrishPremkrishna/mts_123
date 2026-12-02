// Robot card: one robot's state and the operator's actions for it. The same component is used on the home
// screen (setup before play) and in the Play screen's Robots drawer, so both always show the same thing.
//   robotCard(state, robot, ops, { jobs: true })
// Two named buttons that can never be confused (backend: play_state robots[id].setup, play.setup_card):
//   Home  = robot ON THE STAND: homes the legs (only from stack off; asks "on the stand?")
//   Ready = robot ON THE FLOOR: stands up, starts the link, re-arms (never homes; off until homed)
// plus the one other action that applies (Get up / Check again / Stop stack), the two lie-downs and Battery.
// Every button has a data-k naming its action: kit.morph never hands a button's node to another action.
// setupAllBar(): Home all / Ready all above the cards (both robots in parallel, one question).
import { h, NAME, cap, ask } from "/kit/kit.js";
import { fieldUi } from "/kit/pitch.js";

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const busy = new Set();          // robots whose button sequence is running in this page
const checked = new Set();       // robots this page has checked once by itself (phase unknown on first sight)
const FRESH_OK_S = 12;           // a phase younger than this is acted on without a new fcctl status (server: 15 s)

// run fcctl status now and wait for its result: the robot's play state with a fresh setup step, or null
async function freshStatus(ops, rid) {
  const r = await ops.run("robot.status", { robot: rid });
  if (!r || !r.ok) return null;
  for (const t0 = performance.now(); performance.now() - t0 < 70000;) {
    await sleep(150);
    const s = ops.store.get(), o = s && s.ops[rid];
    if (o && o.seq > r.seq) return null;                           // replaced by another op
    if (o && o.seq === r.seq && !o.running) return s.play.robots[rid] || null;
  }
  return null;
}

const isFresh = (pr) => !!pr && pr.phase_age != null && pr.phase_age <= FRESH_OK_S && !(pr.setup || {}).busy
  && (pr.setup || {}).step !== "check";
// the robot's setup step to act on: the card's own while its phase is young, else after a fresh fcctl status
const stepNow = (ops, rid) => { const pr = ops.store.get().play.robots[rid] || {}; return isFresh(pr) ? Promise.resolve(pr) : freshStatus(ops, rid); };
const button = (su, which) => (which === "alt" ? su.alt : su[which]) || {};

// What each button may do, by the fresh setup step (play.setup_step "step").
const ALLOWED = {
  home: ["home"],
  ready: ["stand", "link", "rearm"],
  alt: ["getup", "unreachable", "fault", "check", "nolink", "disconnected"],
};
const fits = (which, su) => ALLOWED[which].includes(su.step) && su.op && su.op !== "robot.status";
const runStep = (ops, rid, su) => {
  const o = ops.get(su.op);
  return o ? ops.run(su.op, { robot: rid, ...(su.args || {}), ...(o.params.confirm ? { confirm: true } : {}) }, { confirmed: true }) : null;
};

// A card button press: ONE question at once, and the robot's step confirmed meanwhile.
//   The button's question comes with the card (setup_card: ask + the fresh steps it covers). With an old phase the
//   fcctl status that confirms the step (~1-6 s over ssh) runs WHILE the question is open; after Yes it acts only if
//   that fresh step is one the question covered (asked "on the floor? stands it up" -> stand or link; a Home question
//   -> home only), else it says what changed and nothing moves. If the answer took long, it checks once more.
//   A button with no question of its own (disabled, Check again, link down) checks first, as before.
// The server still refuses robot.ready on an old phase, and homing without home=true.
export async function setupPress(ops, r, which) {
  if (busy.has(r.id)) return;
  busy.add(r.id);
  try {
    const pr0 = ops.store.get().play.robots[r.id] || {}, b0 = button(pr0.setup || {}, which);
    if (which === "alt" && b0.op === "robot.status") { await freshStatus(ops, r.id); return; }   // "Check again"
    const pending = stepNow(ops, r.id);                 // starts the status now (if needed), answered below
    let pr, su;
    if (b0.ask && (which === "alt" || b0.on)) {
      if (!await ask({ title: `${b0.label} ${NAME(r.id)}`, lines: b0.ask.split(/(?<=[.?:])\s+/), yes: `${b0.label} ${NAME(r.id)}`, team: r.team })) return;
      pr = await pending;
      su = (pr && pr.setup) || {};
      if (!pr || !fits(which, su) || !(b0.steps || [su.step]).includes(su.step)) {
        ops.toast(pr ? `${NAME(r.id)} changed: ${su.say || su.reason}. Nothing moved: press again` : `${NAME(r.id)}: no answer from fcctl status`, "bad");
        return;
      }
    } else {                                            // nothing to ask yet: the fresh step decides (and asks)
      pr = await pending;
      if (!pr) return;
      su = pr.setup || {};
      const b = button(su, which);
      if (!fits(which, su)) { ops.toast(su.say || `${NAME(r.id)}: ${su.reason}`, "bad"); return; }
      const q = b.ask || su.ask;
      if (q && !await ask({ title: `${b.label || su.label} ${NAME(r.id)}`, lines: q.split(/(?<=[.?:])\s+/), yes: `${b.label || su.label} ${NAME(r.id)}`, team: r.team })) return;
    }
    pr = await stillFresh(ops, r.id, su);
    if (pr) await runStep(ops, r.id, pr.setup);
  } finally { busy.delete(r.id); }
}

// after a question: the answer took a while (phase older than FRESH_OK_S) -> check once more; null if it changed
async function stillFresh(ops, rid, su) {
  const now = ops.store.get().play.robots[rid] || {};
  if (isFresh(now) && (now.setup || {}).step === su.step) return now;
  const pr = await freshStatus(ops, rid);
  if (!pr) return null;
  if ((pr.setup || {}).step !== su.step) { ops.toast(`${NAME(rid)} changed: ${pr.setup.say || pr.setup.reason}. Press again`, "bad"); return null; }
  return pr;
}

// "Home all" / "Ready all": every real robot whose card offers that button, in parallel, after ONE question for all
// of them (Home: on the stand? Ready: on the floor?), asked at once while their statuses run. A robot whose fresh step
// the question does not cover is left alone (and named). Each card shows its own progress with elapsed seconds and,
// if it fails, why (play.op_failure).
const ALL_STEPS = { home: ["home"], ready: ["stand", "link"] };
export async function setupAll(ops, robots, which) {
  const s = ops.store.get(), todo = robots.filter((r) => !busy.has(r.id));
  const su0 = (r) => (s.play.robots[r.id] || {}).setup || {};
  const go = todo.filter((r) => button(su0(r), which).on && ALL_STEPS[which].some((x) => (button(su0(r), which).steps || []).includes(x)));
  const skip = todo.filter((r) => !go.includes(r));
  const why = (r) => `${NAME(r.id)} skipped: ${button(su0(r), which).why || su0(r).reason || "not at this step"}`;
  if (!go.length) { ops.toast(skip.map(why).join(" · ") || "nothing to do", "bad"); return; }
  for (const r of go) busy.add(r.id);
  try {
    const pending = go.map((r) => stepNow(ops, r.id));
    const names = go.map((r) => NAME(r.id)).join(" + "), word = which === "home" ? "Home" : "Ready", are = go.length > 1 ? "Are" : "Is";
    const lines = which === "home"
      ? [`${are} ${names} ON THE STAND?`, "The stack is off, so this HOMES the legs (they move to their zero pose).", "Then each stops, ready to stand."]
      : [`${are} ${names} ON THE FLOOR (off the stand)?`, "Each stands up and starts its link.", "Area clear, R3 in reach?"];
    if (!await ask({ title: `${word} ${names}`, lines: [...lines, ...skip.map(why)], yes: `${word} ${names}`,
                     team: go.length === 1 ? go[0].team : null })) return;
    const prs = await Promise.all(pending);
    await Promise.all(go.map(async (r, i) => {
      const su = (prs[i] && prs[i].setup) || {};
      if (!prs[i] || !fits(which, su) || !ALL_STEPS[which].includes(su.step)) {
        ops.toast(`${NAME(r.id)} changed: ${su.say || su.reason || "no answer from fcctl status"}. Nothing moved`, "bad");
        return;
      }
      const pr = await stillFresh(ops, r.id, su);
      if (pr) await runStep(ops, r.id, pr.setup);
    }));
  } finally { for (const r of go) busy.delete(r.id); }
}

// The bar above the cards: Home all / Ready all (only robots whose card offers that button) and Battery all.
export function setupAllBar(s, ops) {
  const real = s.robots.filter((r) => s.active.includes(r.id) && ((s.play.robots[r.id] || {}).setup || {}).step !== "sim");
  if (!real.length) return null;
  const su = (r) => (s.play.robots[r.id] || {}).setup || {}, mine = real.some((r) => busy.has(r.id));
  const on = (which) => real.filter((r) => su(r)[which] && su(r)[which].on);
  const b = (which, label, title) => {
    const rs = on(which);
    return h("button", { class: "btn", type: "button", "data-k": `${which}-all`, "data-tone": rs.length && !mine ? "go" : null,
      "aria-disabled": String(!rs.length || mine), title: rs.length ? title : `no robot is at its ${label.split(" ")[0]} step`,
      onclick: () => setupAll(ops, real, which) }, label);
  };
  return h("div", { class: "acts all" },
    b("home", "Home all", "Every robot ON THE STAND: homes the legs of each, in parallel (asks once)"),
    b("ready", "Ready all", "Every robot ON THE FLOOR: stands each up and starts its link, in parallel (asks once)"));
}

// The first time a page sees a real robot with no known phase, it checks it once (fcctl status only reads).
function autoCheck(s, r, ops) {
  const pr = s.play.robots[r.id] || {}, su = pr.setup || {};
  if (checked.has(r.id) || su.step === "sim" || su.step === "none" || su.busy || pr.phase) return;
  if (!(s.avail["robot.status"] || {}).enabled) return;
  checked.add(r.id);
  setTimeout(() => ops.run("robot.status", { robot: r.id }), 0);
}

// "Battery 78 % · 16.1 V · 2 min ago" from the robot's last fcctl battery (on demand: it reads the shared I2C bus)
function batteryText(s, rid) {
  const b = (s.battery || {})[rid];
  if (!b) return null;
  const ago = s.t - b.t;
  const when = ago < 90 ? `${Math.round(ago)} s ago` : `${Math.round(ago / 60)} min ago`;
  return b.ok ? `Battery ${b.pct != null ? b.pct + " % · " : ""}${b.volts != null ? b.volts.toFixed(1) + " V" : "?"} · ${when}`
    : `Battery: ${b.error || "no reading"} (${when})`;
}

export function robotCard(s, r, ops, opt = {}) {
  const pr = s.play.robots[r.id] || {}, hl = pr.health || { level: "off", text: "" }, f = s.play.flow, job = f && f.roles[r.id];
  const su = pr.setup || { step: "sim", label: "", op: null, done: 3 }, op = s.ops[r.id], es = s.estop[r.id];
  const elapsed = su.busy && op && op.t0 != null ? Math.max(0, Math.round(s.t - op.t0)) : null;
  const prog = su.busy && op && op.op === "ready" ? Math.min(100, (elapsed || 0) / 0.3) : null;   // ~30 s Home / Ready
  const real = su.step !== "sim", mine = busy.has(r.id);
  if (real) autoCheck(s, r, ops);
  const btn = (k, label, name, args, props = {}, run = {}) =>
    h("button", { class: "btn", type: "button", "data-k": k, onclick: () => ops.run(name, args, run), ...props }, label);
  // a named setup button: disabled shows why (title and the line under the buttons); busy shows the step and seconds
  const named = (which, b, extraTitle) => h("button", { class: "btn big", type: "button", "data-k": which,
      "data-tone": su.primary === which && b.on && !mine ? "go" : null,
      "aria-disabled": String(!b.on || mine), title: b.on ? extraTitle : b.why, onclick: () => setupPress(ops, r, which) },
    mine && su.primary === which ? "Checking…" : b.label);
  const why = !su.primary || su.primary === "alt" ? null : su.primary === "home" ? su.ready.why : null;
  // down (e-stopped / fallen, stack running): ONE big Get up in place of Home / Ready, no lie-downs (it is already
  // down; stack off would mean Home on the stand)
  const getup = real && !su.busy && su.alt && su.alt.op === "robot.getup";
  const running = su.done >= 1 && !su.busy && !es;                // the stack runs and it is up: lie-downs apply
  const bat = real ? batteryText(s, r.id) : null, batAv = s.avail["robot.battery"] || {};
  const st = real && su.busy && elapsed != null ? `${su.label} ${elapsed} s` : cap(real && su.step !== "ready" && !su.say ? su.reason || hl.text : hl.text);
  return h("div", { class: "card", "data-team": r.team },
    h("div", { class: "card-head" }, h("span", { class: "display" }, NAME(r.id)), r.host ? h("span", { class: "chip" }, r.host) : null,
      h("i", { class: "light", "data-level": hl.level, title: hl.text })),
    real ? h("div", { class: "steps", title: "homed, standing, linked" },
      [1, 2, 3].map((k) => h("i", { "data-done": su.done >= k || null, "data-now": su.busy && su.done === k - 1 || null }))) : null,
    real && su.say ? h("div", { class: "say display", "data-level": es || su.step === "fault" || su.step === "unreachable" ? "bad" : su.step === "ready" ? "ok" : null }, su.say) : null,
    h("div", { class: "st" }, st),
    real && su.fail && !su.busy ? h("div", { class: "why", "data-level": "bad" }, su.fail) : null,
    opt.jobs ? h("div", { class: "seg", "aria-disabled": String(!job) }, ["auto", "attack", "defend"].map((j) =>
      h("button", { type: "button", "data-k": j, "aria-pressed": String(job === j), onclick: () => ops.run("match.job", { robot: r.id, job: j }) },
        j === "defend" ? "Goalie" : cap(j)))) : null,
    prog != null ? h("div", { class: "meter" }, h("i", { style: { width: prog + "%" } })) : null,
    getup ? h("div", { class: "acts" }, h("button", { class: "btn big", type: "button", "data-k": "getup", "data-tone": mine ? null : "go", "aria-disabled": String(mine),
        title: "Set it on its belly or feet first: stands it up WITHOUT homing (asks first)", onclick: () => setupPress(ops, r, "alt") },
      mine ? "Checking…" : su.alt.label))
    : real ? h("div", { class: "acts pair" },
      named("home", su.home, "Robot ON THE STAND: homes the legs (asks first)"),
      named("ready", su.ready, "Robot ON THE FLOOR: stands up and starts the link (asks first)")) : null,
    real && why ? h("div", { class: "why" }, `Ready: ${why}`) : null,
    h("div", { class: "acts" },
      real && su.alt && !getup ? h("button", { class: "btn", type: "button", "data-k": "alt", "data-tone": su.primary === "alt" && !mine ? "go" : null, "aria-disabled": String(mine),
                                     onclick: () => setupPress(ops, r, "alt") }, mine && su.primary === "alt" ? "Checking…" : su.alt.label) : null,
      real && running && ["standing", "ready"].includes(pr.phase) ? btn("down-keep", "Lie down (stay homed)", "robot.down", { robot: r.id, keep_stack: true },
        { title: "Lies down, the stack keeps running: Ready stands it again, no stand needed" }) : null,
      real && running ? h("button", { class: "btn", type: "button", "data-k": "down-off", title: "Lies down and stops the stack: next time it needs Home on the stand",
        onclick: async () => {   // asks first: undoing it means Home on the stand (~1 min), not just Ready
          const yes = `Lie down + stack off ${NAME(r.id)}`;
          if (await ask({ title: yes, team: r.team, yes, lines: ["Lies down and STOPS THE STACK.",
                "Getting back needs Home ON THE STAND, then Ready.", "Lie down (stay homed) keeps it homed instead."] }))
            ops.run("robot.down", { robot: r.id }, { confirmed: true });
        } }, "Lie down + stack off") : null,
      real && batAv.enabled !== undefined ? btn("battery", "Battery", "robot.battery", { robot: r.id },
        { "aria-disabled": String(!batAv.enabled), title: batAv.enabled ? "Reads the battery now (fcctl battery: the shared I2C bus, so on demand only)" : batAv.reason }) : null,
      es && !real ? btn("clear", "Clear e-stop", "estop.clear", { robot: r.id }, { "data-tone": "go" }) : null,
      btn("estop", `E-stop ${NAME(r.id)}`, "estop", { robot: r.id }, { "data-tone": "stop" }, { done: `E-stop sent to ${NAME(r.id)}`, level: "bad" })),
    bat ? h("div", { class: "why", "data-level": /Battery: /.test(bat) || su.battery_warn ? "bad" : null }, su.battery_warn ? `${bat} · LOW: swap before playing` : bat) : null);
}

// the field camera as a card: found, calibrated, frame rate; Fit field re-fits it from the four corner tags
let fit = null;                  // this page's last Fit field: {busy} or the op's reply
export function cameraCard(s, ops) {
  const e = s.eye, ok = e && e.calibrated, field = ok && /field [\d.]+ x [\d.]+ m/.exec(e.message || "");
  const av = ops && s.avail ? s.avail["eye.recalibrate"] || {} : null;
  const run = async () => {
    fit = { busy: true };
    const r = await ops.run("eye.recalibrate", {}, { label: "Fit field" });
    fit = r && !r.cancelled ? r : null;
  };
  const res = fit && !fit.busy ? (fit.ok ? `Fitted: ${fit.field[0].toFixed(2)} x ${fit.field[1].toFixed(2)} m`
    : `Fit failed: ${fit.error || "?"}. Old calibration kept`) : null;
  return h("div", { class: "card" },
    h("div", { class: "card-head" }, h("span", { class: "display" }, "FIELD CAM"), h("i", { class: "light", "data-level": ok ? (e.paused ? "bad" : "ok") : e ? "warn" : "off" })),
    h("div", { class: "steps" }, h("i", { "data-done": e || null }), h("i", { "data-done": ok || null }), h("i", { "data-done": ok && e.fps >= 15 || null })),
    h("div", { class: "st" }, !e ? "Starts with Play" : e.paused ? "Picture frozen: check the phone" : ok ? `${field ? field[0] + ", " : ""}${Math.round(e.fps)} fps` : e.message),
    av && e ? h("div", { class: "why" }, "Fit field: field empty, 4 corner tags visible") : null,
    res ? h("div", { class: "why", "data-level": fit.ok ? "ok" : "bad" }, res) : null,
    av && e ? goalsRow(s, ops) : null,
    av && e ? h("div", { class: "acts" }, h("button", { class: "btn", type: "button", "data-k": "fit", "aria-disabled": String(!av.enabled || !!(fit && fit.busy) || fieldUi.editing),
      title: av.enabled ? "Re-fits lens, field size and camera pose from the corner tags (up to ~8 s)" : av.reason, onclick: run },
      fit && fit.busy ? "Fitting…" : "Fit field"),
      h("button", { class: "btn", type: "button", "data-k": "goals", "aria-pressed": String(fieldUi.editing), "aria-disabled": String(!fieldUi.editing && !(s.goals || {}).editable),
        title: fieldUi.editing ? "Leave Edit goals (L)" : (s.goals || {}).editable ? "Move each goal mouth on the camera view with the arrow keys (L)" : (s.goals || {}).reason,
        onclick: () => ops.run("goals.edit") }, fieldUi.editing ? "Done" : "Edit goals", h("span", { class: "key" }, "L"))) : null,
    av && e && s.ball ? ballRow(s, ops) : null);
}

// Goals line under Fit field: what the goals are now (fitted / edited, saved or not); while editing: which goal, the
// keys, West / East, Save and Reset (goals.* ops, idle only). The goal edit moves where brains, keeper and referee
// put each goal (app.goals_state, goals.py).
function goalsRow(s, ops) {
  const g = s.goals || {};
  if (!fieldUi.editing) return h("div", { class: "why", "data-level": g.edit && Object.keys(g.edit).length ? (g.saved ? "ok" : "bad") : null },
    g.edit && Object.keys(g.edit).length ? `Goals edited${g.saved ? "" : ", NOT saved"}: ${g.words}` : "Goals: centred on the fitted ends");
  return h("div", { class: "goaledit" },
    h("div", { class: "why", "data-level": g.saved ? null : "bad" }, `${g.words || "fitted"}${g.saved ? " (saved)" : " (not saved)"}`),
    h("div", { class: "why" }, "Arrows move the goal (Shift ×5), +/− width, X other goal"),
    h("div", { class: "acts" },
      h("div", { class: "seg" }, ["west", "east"].map((k) => h("button", { type: "button", "data-k": `goal-${k}`, "aria-pressed": String(fieldUi.sel === k),
        "data-team": k === "west" ? "blue" : "red", onclick: () => { fieldUi.sel = k; } }, k === "west" ? "West (blue)" : "East (red)"))),
      h("button", { class: "btn", type: "button", "data-k": "goals-save", "data-tone": "go", onclick: () => ops.run("goals.enter") }, "Save", h("span", { class: "key" }, "Enter")),
      h("button", { class: "btn", type: "button", "data-k": "goals-reset", onclick: () => ops.run("goals.reset", {}, { done: "Goals back to the fit" }) }, "Reset")));
}

// Ball line under the goals (ball.* ops, idle only; app.ball_state): which saved ball is in use (purple / orange), Pick
// colour (then click the ball in the camera view: pitch.js hands the click to fieldUi.pick) and the radius in cm.
const BALL_COL = { purple: "#8a4fd8", orange: "#f28c28" };
function ballRow(s, ops) {
  const b = s.ball, off = !!b.busy, picking = !!fieldUi.pick, cm = (b.radius * 100).toFixed(1);
  const stopPick = () => { fieldUi.pick = null; };
  const pick = () => {
    if (picking) { stopPick(); return; }
    fieldUi.pick = async (u, v) => {
      stopPick();
      const r = await ops.run("ball.pick", { u, v }, { done: (j) => `${j.profile} ball colour picked: ${j.candidates} patch(es) in the field` });
      if (r && r.ok && !r.warnings && r.candidates === 0) ops.toast("no ball-coloured patch found after the pick: try again on the ball", "bad");
    };
  };
  const setR = (el) => {
    const v = parseFloat(el.value);
    if (!isFinite(v)) return;
    ops.run("ball.radius", { cm: v }, { done: (j) => `${j.ball.profile} ball radius ${(j.ball.radius * 100).toFixed(1)} cm` });
  };
  return h("div", { class: "ballrow" },
    h("div", { class: "why", "data-level": b.warnings && b.warnings.length ? "bad" : null },
      picking ? "Click the ball in the camera view (Pick colour again cancels)"
        : b.warnings && b.warnings.length ? b.warnings.join(" · ")
        : `Ball: ${b.profile}, r ${cm} cm${b.unchecked && b.unchecked.length ? ` (no board colour for ${b.unchecked.join(", ")}: overlap not checked)` : ""}`),
    h("div", { class: "acts" },
      h("div", { class: "seg", "aria-disabled": String(off), title: off ? b.busy : "Switch the ball: its saved colour and size" },
        b.profiles.map((k) => h("button", { type: "button", "data-k": `ball-${k}`, "aria-pressed": String(b.profile === k), style: `--team:${BALL_COL[k] || "var(--c-ink)"}`,
          onclick: () => { stopPick(); if (b.profile !== k) ops.run("ball.use", { profile: k }, { done: `Ball: ${k}` }); } }, k[0].toUpperCase() + k.slice(1)))),
      h("button", { class: "btn", type: "button", "data-k": "ball-pick", "aria-pressed": String(picking), "aria-disabled": String(off),
        title: off ? b.busy : `Sample the ${b.profile} ball's colour: click this, then click the ball in the camera view`, onclick: pick },
        picking ? "Cancel pick" : "Pick colour"),
      h("label", { class: "ballr", title: off ? b.busy : "Ball radius in cm (Set applies it live and saves it)" }, "r",
        h("input", { type: "number", "data-k": `ball-r-${b.profile}`, min: "3", max: "20", step: "0.1", value: cm, disabled: off || null,
          onkeydown: (e) => { if (e.key === "Enter") { e.preventDefault(); setR(e.currentTarget); } } }), "cm"),
      h("button", { class: "btn", type: "button", "data-k": "ball-r-set", "aria-disabled": String(off),
        onclick: (e) => setR(e.currentTarget.parentNode.querySelector("input")) }, "Set")));
}

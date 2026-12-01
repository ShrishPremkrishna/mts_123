// Robot card: one robot's state and the operator's actions for it. The same component is used on the home
// screen (setup before play) and in the Play screen's Robots drawer, so both always show the same thing.
//   robotCard(state, robot, ops, { jobs: true })
// Two named buttons that can never be confused (backend: play_state robots[id].setup, play.setup_card):
//   Home  = robot ON THE STAND: homes the legs (only from stack off; asks "on the stand?")
//   Ready = robot ON THE FLOOR: stands up, starts the link, re-arms (never homes; off until homed)
// plus the one other action that applies (Get up / Check again / Stop stack) and the two lie-downs.
import { h, NAME, cap, ask } from "/kit/kit.js";

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const busy = new Set();          // robots whose button sequence is running in this page
const checked = new Set();       // robots this page has checked once by itself (phase unknown on first sight)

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

// What each button may do, by the fresh setup step (play.setup_step "step").
const ALLOWED = {
  home: ["home"],
  ready: ["stand", "link", "rearm"],
  alt: ["getup", "unreachable", "fault", "check", "nolink", "disconnected"],
};

// A card button press. Never acts on a cached phase: re-checks fcctl status first, then acts only if the fresh
// step is one this button may take, asks that step's question, re-checks if the answer took long, then sends.
// The server refuses robot.ready on an old phase, and homing without home=true (stand confirmed).
export async function setupPress(ops, r, which) {
  if (busy.has(r.id)) return;
  busy.add(r.id);
  try {
    let pr = await freshStatus(ops, r.id);
    if (!pr) return;
    let su = pr.setup || {};
    if (which === "alt" && su.alt && su.alt.op === "robot.status") return;          // "Check again": done
    if (!ALLOWED[which].includes(su.step) || !su.op || su.op === "robot.status") {  // not this button's step now
      ops.toast(su.say || `${NAME(r.id)}: ${su.reason}`, "bad");
      return;
    }
    const o = ops.get(su.op);
    if (!o) return;
    const word = which === "home" ? "Home" : which === "ready" ? (su.step === "rearm" ? "Re-arm" : "Ready") : su.label;   // the button's name
    if (su.ask && !await ask({ title: `${word} ${NAME(r.id)}`, lines: su.ask.split(/(?<=[.?:])\s+/),
                               yes: `${word} ${NAME(r.id)}`, team: r.team })) return;
    const now = (ops.store.get().play.robots[r.id] || {});
    if (now.phase_age == null || now.phase_age > 10) {             // the answer took a while: check once more
      pr = await freshStatus(ops, r.id);
      if (!pr) return;
      if ((pr.setup || {}).step !== su.step) { ops.toast(`${NAME(r.id)} changed: ${pr.setup.say || pr.setup.reason}. Press again`, "bad"); return; }
      su = pr.setup;
    }
    await ops.run(su.op, { robot: r.id, ...(su.args || {}), ...(o.params.confirm ? { confirm: true } : {}) }, { confirmed: true });
  } finally { busy.delete(r.id); }
}

// The first time a page sees a real robot with no known phase, it checks it once (fcctl status only reads).
function autoCheck(s, r, ops) {
  const pr = s.play.robots[r.id] || {}, su = pr.setup || {};
  if (checked.has(r.id) || su.step === "sim" || su.step === "none" || su.busy || pr.phase) return;
  if (!(s.avail["robot.status"] || {}).enabled) return;
  checked.add(r.id);
  setTimeout(() => ops.run("robot.status", { robot: r.id }), 0);
}

export function robotCard(s, r, ops, opt = {}) {
  const pr = s.play.robots[r.id] || {}, hl = pr.health || { level: "off", text: "" }, f = s.play.flow, job = f && f.roles[r.id];
  const su = pr.setup || { step: "sim", label: "", op: null, done: 3 }, op = s.ops[r.id], es = s.estop[r.id];
  const prog = su.busy && op && op.op === "ready" ? Math.min(100, ((op.progress || {}).elapsed || 0) / 1.2) : null;
  const real = su.step !== "sim", mine = busy.has(r.id);
  if (real) autoCheck(s, r, ops);
  const btn = (label, name, args, props = {}, run = {}) =>
    h("button", { class: "btn", type: "button", onclick: () => ops.run(name, args, run), ...props }, label);
  // a named setup button: disabled shows why (title and the line under the buttons)
  const named = (which, b, extraTitle) => h("button", { class: "btn big", type: "button", "data-tone": su.primary === which && b.on && !mine ? "go" : null,
      "aria-disabled": String(!b.on || mine), title: b.on ? extraTitle : b.why, onclick: () => setupPress(ops, r, which) },
    mine && su.primary === which ? "Checking…" : b.label);
  const why = !su.primary || su.primary === "alt" ? null : su.primary === "home" ? su.ready.why : null;
  // down (e-stopped / fallen, stack running): ONE big Get up in place of Home / Ready, no lie-downs (it is already
  // down; stack off would mean Home on the stand)
  const getup = real && !su.busy && su.alt && su.alt.op === "robot.getup";
  const running = su.done >= 1 && !su.busy && !es;                // the stack runs and it is up: lie-downs apply
  return h("div", { class: "card", "data-team": r.team },
    h("div", { class: "card-head" }, h("span", { class: "display" }, NAME(r.id)), r.host ? h("span", { class: "chip" }, r.host) : null,
      h("i", { class: "light", "data-level": hl.level, title: hl.text })),
    real ? h("div", { class: "steps", title: "homed, standing, linked" },
      [1, 2, 3].map((k) => h("i", { "data-done": su.done >= k || null, "data-now": su.busy && su.done === k - 1 || null }))) : null,
    real && su.say ? h("div", { class: "say display", "data-level": es || su.step === "fault" || su.step === "unreachable" ? "bad" : su.step === "ready" ? "ok" : null }, su.say) : null,
    h("div", { class: "st" }, cap(real && su.step !== "ready" && !su.say ? su.reason || hl.text : hl.text)),
    opt.jobs ? h("div", { class: "seg", "aria-disabled": String(!job) }, ["auto", "attack", "defend"].map((j) =>
      h("button", { type: "button", "aria-pressed": String(job === j), onclick: () => ops.run("match.job", { robot: r.id, job: j }) },
        j === "defend" ? "Goalie" : cap(j)))) : null,
    prog != null ? h("div", { class: "meter" }, h("i", { style: { width: prog + "%" } })) : null,
    getup ? h("div", { class: "acts" }, h("button", { class: "btn big", type: "button", "data-tone": mine ? null : "go", "aria-disabled": String(mine),
        title: "Set it on its belly or feet first: stands it up WITHOUT homing (asks first)", onclick: () => setupPress(ops, r, "alt") },
      mine ? "Checking…" : su.alt.label))
    : real ? h("div", { class: "acts pair" },
      named("home", su.home, "Robot ON THE STAND: homes the legs (asks first)"),
      named("ready", su.ready, "Robot ON THE FLOOR: stands up and starts the link (asks first)")) : null,
    real && why ? h("div", { class: "why" }, `Ready: ${why}`) : null,
    h("div", { class: "acts" },
      real && su.alt && !getup ? h("button", { class: "btn", type: "button", "data-tone": su.primary === "alt" && !mine ? "go" : null, "aria-disabled": String(mine),
                                     onclick: () => setupPress(ops, r, "alt") }, mine && su.primary === "alt" ? "Checking…" : su.alt.label) : null,
      real && running && ["standing", "ready"].includes(pr.phase) ? btn("Lie down (stay homed)", "robot.down", { robot: r.id, keep_stack: true },
        { title: "Lies down, the stack keeps running: Ready stands it again, no stand needed" }) : null,
      real && running ? h("button", { class: "btn", type: "button", title: "Lies down and stops the stack: next time it needs Home on the stand",
        onclick: async () => {   // asks first: undoing it means Home on the stand (~1 min), not just Ready
          const yes = `Lie down + stack off ${NAME(r.id)}`;
          if (await ask({ title: yes, team: r.team, yes, lines: ["Lies down and STOPS THE STACK.",
                "Getting back needs Home ON THE STAND, then Ready.", "Lie down (stay homed) keeps it homed instead."] }))
            ops.run("robot.down", { robot: r.id }, { confirmed: true });
        } }, "Lie down + stack off") : null,
      es && !real ? btn("Clear e-stop", "estop.clear", { robot: r.id }, { "data-tone": "go" }) : null,
      btn(`E-stop ${NAME(r.id)}`, "estop", { robot: r.id }, { "data-tone": "stop" }, { done: `E-stop sent to ${NAME(r.id)}`, level: "bad" })));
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
    av && e ? h("div", { class: "acts" }, h("button", { class: "btn", type: "button", "aria-disabled": String(!av.enabled || !!(fit && fit.busy)),
      title: av.enabled ? "Re-fits lens, field size and camera pose from the corner tags (up to ~8 s)" : av.reason, onclick: run },
      fit && fit.busy ? "Fitting…" : "Fit field")) : null);
}

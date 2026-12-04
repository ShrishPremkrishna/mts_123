// Robot card: one robot's state and the operator's actions for it, in the operator screen's robot strip (ui/play.html).
//   robotCard(state, robot, ops)
// The server decides the state (play.robot_state, play_state robots[id].setup): UNKNOWN, OFF, HOMED, BUSY, READY,
// DOWN, ERROR. The card shows the state in one word, the battery (always, with its age), link, tilt and camera, ONE
// instruction line (say), ONE big primary button (Check / Home / Ready / Get up / Re-arm / Stack off, or none) and
// every other action as a visible button (no More menu, owner Dec 2): It fell (READY), Lie down, Stack off..., E-stop.
// A fall (the robot's own cutoff, or It fell) or the operator's E-STOP turns the card into the Get-up steps (headline
// BLUE FELL / BLUE STOPPED, from the server's say).
// Every button has a data-k naming its action: kit.morph never hands a button's node to another action.
// setupAllBar(): Home all (robots in OFF) / Ready all (robots in HOMED). getUpOp(): Get up the robot that is down.
// battery(): the Battery line. cameraCard() / goalsRow(): the Camera card (Fit field, field size, goals, ball).
// Also exported: setupPress(), setupAll() (the presses behind the buttons), downNext() (the pause panel's line),
// linkFact(), piFacts() (card facts; tests/js/ask_test.mjs checks them).
// Needs kit.js (h, ask, press) and pitch.js (fieldUi: Edit goals, Pick colour). Talks to the app only through the ops
// object the page passes in (kit createOps): ops.run -> POST /api/op, ops.store.get() -> the page's last /state.
// Every card function builds fresh nodes from that state; the page patches them in on each poll. State kept in this
// module, per page load: busy and checked (robots), fit (the last Fit field).
import { h, NAME, cap, ask, press, pressOf } from "/kit/kit.js";
import { fieldUi } from "/kit/pitch.js";

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const busy = new Set();          // robots whose press is being checked / asked in this page
const checked = new Set();       // robots this page has checked once by itself (phase unknown on first sight)
const FRESH_OK_S = 12;           // a phase younger than this is acted on without a new fcctl status (server: 15 s)
// card: the robot's /state play.robots entry now. say: its instruction line in lower case, for toasts.
const card = (ops, rid) => (ops.store.get().play.robots[rid] || {});
const say = (pr) => ((pr.setup || {}).say || "").toLowerCase();

// fcctl status now (or the one already running for this robot: never two) and wait for its result: the robot's play
// state, or null (no answer / replaced by another op)
async function freshStatus(ops, rid) {
  const o0 = ops.store.get().ops[rid];
  let seq = o0 && o0.running && o0.op === "status" ? o0.seq : null;
  if (seq == null) {
    const r = await ops.run("robot.status", { robot: rid });
    if (!r || !r.ok) return null;
    seq = r.seq;
  }
  // at most 70 s, looking at the page's state every 150 ms
  for (const t0 = performance.now(); performance.now() - t0 < 70000;) {
    await sleep(150);
    const s = ops.store.get(), o = s && s.ops[rid];
    if (o && o.seq > seq) return null;
    if (o && o.seq === seq && !o.running) return s.play.robots[rid] || null;
  }
  return null;
}
const isFresh = (pr) => pr.phase_age != null && pr.phase_age <= FRESH_OK_S;
// the operator's Yes: the server state time (s.t, server clock) of the screen they confirmed on and each robot's latch
// then. robot.ready / getup send it as seen_t: the server refuses the op if a latch landed after it (an E-STOP while
// the fresh status ran), and its success never clears such a latch. Here: the same check, for a clear toast.
const latchKey = (s, rid) => { const e = (s.estop || {})[rid]; return e ? `${e.by}@${e.wall}` : ""; };
const yesPoint = (ops, rids) => { const s = ops.store.get(); return { t: s.t, latch: Object.fromEntries(rids.map((q) => [q, latchKey(s, q)])) }; };
const latchedSince = (ops, rid, yes) => { const k = latchKey(ops.store.get(), rid); return k && k !== yes.latch[rid] ? k : null; };
const question = (r, p) => ask({ title: `${p.label} ${NAME(r.id)}`, lines: p.ask.split(/(?<=[.?:])\s+/), yes: `${p.label} ${NAME(r.id)}`, team: r.team });

// run one card action ({op, label, args}); afterwards say what it led to (the checks the server makes: Home ends
// homed, Ready / Get up end ready WITH link acks, a status answers), so a press never ends in silence. seenT: the
// operator's Yes (yesPoint). quiet: return {text, bad} instead of toasting (Home all / Ready all: one toast for all).
async function runAction(ops, rid, p, seenT, quiet) {
  const o = ops.get(p.op), prm = (o && o.params) || {};
  const out = (text, bad) => { if (!quiet) ops.toast(text, bad ? "bad" : null); return { text, bad }; };
  if (!o) return out(`${p.label}: unknown op ${p.op}`, true);
  const r = await ops.run(p.op, { robot: rid, ...(p.args || {}), ...(prm.confirm ? { confirm: true } : {}),
                                  ...(prm.seen_t && seenT != null ? { seen_t: seenT } : {}) }, { confirmed: true });
  if (!r || !r.ok || r.seq == null) return { text: `${NAME(rid)}: ${(r && r.error) || "refused"}`, bad: true };   // ops.run toasted it
  // wait for THIS op (its seq) to end in /state, at most 330 s; past that the press ends without a toast
  for (const t0 = performance.now(); performance.now() - t0 < 330000;) {
    await sleep(250);
    const s = ops.store.get(), op = s && s.ops[rid], pr = s && s.play.robots[rid];
    if (op && op.seq > r.seq) return null;                        // a NEWER op took over: it reports itself
    if (!op || op.seq !== r.seq) continue;                        // older or none: /state has not caught up with this op yet
    if (op.running || !pr || (pr.setup || {}).state === "BUSY") continue;
    const su = pr.setup || {};
    return out(`${NAME(rid)}: ${su.fail || cap(say(pr)) || su.state}`, su.fail || ["UNKNOWN", "ERROR", "DOWN"].includes(su.state));
  }
  return null;
}

// The card's primary button (and G): ONE question, the robot's state confirmed meanwhile. robot.ready (Home / Ready /
// Re-arm) needs a fresh phase: with an old one the fcctl status runs WHILE the question is open, and after Yes it acts
// only if the fresh state is still the one asked about (re-read from the CURRENT card after the waits) and no latch
// landed since Yes. Get up needs no status (it never homes; fcctl refuses a dead stack and a robot on its side). Every
// early return says why in a toast: no silent lost clicks. k: press the card action with that key (the primary, or one
// of setup.more: the card's other buttons) instead of the primary (Get up, wherever the server lists it).
const action = (pr, k) => { const su = (pr && pr.setup) || {}; return k ? [su.primary, ...(su.more || [])].find((a) => a && a.k === k) || null : su.primary; };
export async function setupPress(ops, r, k) {
  if (busy.has(r.id)) { ops.toast(`${NAME(r.id)}: still checking the last press, wait`, "bad"); return; }
  const pr0 = card(ops, r.id), p0 = action(pr0, k);
  if (!p0) { ops.toast(`${NAME(r.id)}: ${cap(say(pr0)) || "nothing to press now"}`, "bad"); return; }
  busy.add(r.id);
  let go = null, yes = null;
  try {
    if (p0.op === "robot.status") {
      const pr = await freshStatus(ops, r.id), ok = pr && (pr.setup || {}).state !== "UNKNOWN";
      ops.toast(pr ? `${NAME(r.id)}: ${cap(say(pr))}` : `${NAME(r.id)}: no answer from fcctl status: power, Wi-Fi`, ok ? null : "bad");
      return;
    }
    const needFresh = p0.op === "robot.ready", o = ops.store.get().ops[r.id] || {};
    // an old phase, or a status already running (the server refuses any op meanwhile): wait for its answer
    const pending = (needFresh && !isFresh(pr0)) || (o.running && o.op === "status") ? freshStatus(ops, r.id) : null;
    if (p0.ask && !await question(r, p0)) return;      // Cancel, or not asked (kit's toast says why)
    yes = yesPoint(ops, [r.id]);
    let pr = pending ? await pending : card(ops, r.id);
    if (pr) pr = card(ops, r.id);                       // the card NOW (a question may have been open for minutes)
    if (pr && needFresh && !isFresh(pr)) pr = (await freshStatus(ops, r.id)) && card(ops, r.id);   // it took a while: check again
    if (!pr) { ops.toast(`${NAME(r.id)}: no answer from fcctl status (power, Wi-Fi). Nothing moved`, "bad"); return; }
    if (latchedSince(ops, r.id, yes)) { ops.toast(`${NAME(r.id)}: E-STOP pressed after you confirmed: nothing moved`, "bad"); return; }
    const p = action(pr, k);
    if (!p || p.op !== p0.op || pr.setup.state !== pr0.setup.state || !!(p.args || {}).home !== !!(p0.args || {}).home) {
      ops.toast(`${NAME(r.id)} changed: ${cap(say(pr))}. Nothing moved: press again`, "bad");
      return;
    }
    go = p;
  } finally { busy.delete(r.id); }
  await runAction(ops, r.id, go, yes.t);
}

// "Home all" (robots in OFF: on the stand?) / "Ready all" (robots in HOMED: on the floor?): ONE question for all, their
// statuses run meanwhile, then each robot whose CURRENT state is still that one (no latch since Yes) runs it, in
// parallel; one toast at the end names every robot's result (refusals included).
const ALL = { home: { state: "OFF", word: "Home" }, ready: { state: "HOMED", word: "Ready" } };
export async function setupAll(ops, robots, which) {
  const { state, word } = ALL[which], s = ops.store.get();
  const st = (r) => ((s.play.robots[r.id] || {}).setup || {}).state;
  const go = robots.filter((r) => !busy.has(r.id) && st(r) === state), skip = robots.filter((r) => !go.includes(r));
  const why = (r) => `${NAME(r.id)} skipped: ${busy.has(r.id) ? "busy" : say(s.play.robots[r.id] || {}) || "not at this step"}`;
  if (!go.length) { ops.toast(skip.map(why).join(" · ") || "nothing to do", "bad"); return; }
  for (const r of go) busy.add(r.id);
  const todo = [], notes = [];
  let yes = null;
  try {
    const pending = go.map((r) => freshStatus(ops, r.id));
    const names = go.map((r) => NAME(r.id)).join(" + "), are = go.length > 1 ? "Are" : "Is";
    const lines = which === "home"
      ? [`${are} ${names} ON THE STAND?`, "The stack is off, so this HOMES the legs (they move to their zero pose).", "Then each stops, ready to stand."]
      : [`${are} ${names} ON THE FLOOR (off the stand)?`, "Each stands up and starts its link.", "Area clear, E-STOP (Esc) in reach?"];
    if (!await ask({ title: `${word} ${names}`, lines: [...lines, ...skip.map(why)], yes: `${word} ${names}`,
                     team: go.length === 1 ? go[0].team : null })) return;
    yes = yesPoint(ops, go.map((r) => r.id));
    const prs = await Promise.all(pending);
    // the card NOW; a phase gone old while the question was open is checked again (the server wants <= 15 s)
    const now = await Promise.all(go.map(async (r, i) => !prs[i] ? null
      : isFresh(card(ops, r.id)) ? card(ops, r.id) : (await freshStatus(ops, r.id)) && card(ops, r.id)));
    go.forEach((r, i) => {
      const pr = now[i], su = (pr && pr.setup) || {};
      if (!pr) notes.push(`${NAME(r.id)}: no answer from fcctl status. Nothing moved`);
      else if (latchedSince(ops, r.id, yes)) notes.push(`${NAME(r.id)}: E-STOP pressed after you confirmed: nothing moved`);
      else if (su.state === state && su.primary) todo.push([r.id, su.primary]);
      else notes.push(`${NAME(r.id)} changed: ${say(pr)}. Nothing moved`);
    });
  } finally { for (const r of go) busy.delete(r.id); }
  if (notes.length) ops.toast(notes.join(" · "), "bad");
  const res = (await Promise.all(todo.map(([rid, p]) => runAction(ops, rid, p, yes.t, true)))).filter(Boolean);
  if (res.length) ops.toast([...notes, ...res.map((m) => m.text)].join(" · "), notes.length || res.some((m) => m.bad) ? "bad" : null);
}

// Home all / Ready all, each on only while some robot is in its state; null when no real robot is active. play.html
// takes the two buttons out of this wrapper into its game column ("All robots"), between matches only.
export function setupAllBar(s, ops) {
  const real = s.robots.filter((r) => s.active.includes(r.id) && ((s.play.robots[r.id] || {}).setup || {}).state !== "SIM");
  if (!real.length) return null;
  const n = (state) => real.filter((r) => ((s.play.robots[r.id] || {}).setup || {}).state === state).length;
  const b = (which, title) => {
    const k = n(ALL[which].state);
    return h("button", { class: "btn", type: "button", "data-k": `${which}-all`, "data-tone": k ? "go" : null, "aria-disabled": String(!k),
      title: k ? title : `no robot is ${ALL[which].state}`, onclick: () => setupAll(ops, real, which) }, `${ALL[which].word} all`);
  };
  return h("div", { class: "acts all" },
    b("home", "Every robot whose stack is off, ON THE STAND: homes the legs of each, in parallel (asks once)"),
    b("ready", "Every homed robot, ON THE FLOOR: stands each up and starts its link, in parallel (asks once)"));
}

// The G key's op. No page registers it now (play.html binds only the stops and the field keys); tests/js/ask_test.mjs
// still runs it. G: Get up (or Re-arm) the robot that is down, first one if both. Nobody down: "Which robot
// fell?" marks it fallen (estop fell=true: the bridge drops the legs and latches, so the next Get up really cycles the
// walker) - for a fall the robot did not report (the walker's own fall stop keeps its controller "active", so fcctl
// still says ready). Sim: clears the emulated latch. A latched robot that is not DOWN (its Get up running: BUSY; stack
// off: OFF) or any robot BUSY: G says so and stops; it never opens "Which robot fell?" (Enter there would drop the
// healthy one), and that question's focus starts on Cancel.
const stateOf = (s, rid) => ((s.play.robots[rid] || {}).setup || {}).state;
const downOf = (s) => s && s.active.find((rid) => stateOf(s, rid) === "DOWN" || (s.source === "sim" && s.estop[rid]));
// what G does for a DOWN robot: its Get up (primary after a fall or the operator's E-STOP) or Re-arm (IMU)
const upAction = (s, rid) => { const pr = s.play.robots[rid] || {}; return action(pr, "getup") || action(pr, "rearm"); };
export function getUpOp(ops) {
  return { name: "robot.getup_next", label: "Get up", key: "G",
    avail: (s) => {
      const rid = downOf(s);
      if (!rid) return { label: "Fallen?" };
      const p = upAction(s, rid);
      return { label: `${(p && p.label) || "Get up"} ${NAME(rid)}` };
    },
    run: async (s) => {
      if (!s) return;
      const rid = downOf(s);
      if (rid && s.source === "sim") return ops.run("estop.clear", { robot: rid }, { done: `${NAME(rid)} back up (sim)` });
      if (rid) return setupPress(ops, s.robots.find((q) => q.id === rid), (upAction(s, rid) || {}).k);
      const held = s.active.find((q) => s.estop[q] || stateOf(s, q) === "BUSY");
      if (held) {
        ops.toast(`${NAME(held)}: ${cap(say(s.play.robots[held] || {})) || "busy"}. To mark another robot fallen: its card, More`, "bad");
        return;
      }
      const up = s.active.filter((q) => s.source === "sim" || stateOf(s, q) === "READY");
      if (!up.length) { ops.toast("No robot is down, and none is standing (READY) to mark fallen", "bad"); return; }
      const team = (q) => (s.robots.find((x) => x.id === q) || {}).team;
      const pick = await ask({ title: "Which robot fell?", lines: ["Marks it down: legs off (the E-STOP drop); a match pauses.",
        "Then set it on its belly or feet and press G (Get up)."], choices: up.map((q) => ({ label: `${NAME(q)} fell`, value: q, team: team(q) })), focus: "no" });
      if (!pick) return;
      return ops.run("estop", { robot: pick, fell: true }, { confirmed: true, done: `${NAME(pick)} marked fallen: set it on its belly or feet, then G`, level: "bad" });
    } };
}

// The pause panel's line for the robots that are down (latched): each card's REAL next step, by its big button's name
// (Get up after a fall or the operator's E-STOP, Home with the stack off, Re-arm for an IMU latch; no primary, as in
// the sim: Get up).
export function downNext(s, down) {
  const next = down.map((rid) => ((((s.play.robots[rid] || {}).setup || {}).primary) || {}).label || "Get up");
  const cards = down.length > 1 ? "their cards" : "its card";
  if (next.every((l) => l === next[0])) return `${down.map(NAME).join(" + ")} down: ${next[0]} on ${cards} below, then Resume`;
  return `${down.map((rid, i) => `${NAME(rid)} down: ${next[i]}`).join(" · ")}, on ${cards} below, then Resume`;
}

// The first time a page sees a real robot with no known phase, it checks it once (fcctl status only reads). Never
// while the card carries a failure (su.fail: a Home / Ready that just failed leaves the phase unknown): that status
// would replace the failed op, and with it the press's error toast and the card's "Last error" line. The operator's
// own Check (the UNKNOWN card's big button, setupPress) still runs.
function autoCheck(s, r, ops) {
  const pr = s.play.robots[r.id] || {}, su = pr.setup || {};
  if (checked.has(r.id) || su.state !== "UNKNOWN" || su.fail || pr.phase || (s.ops[r.id] || {}).running) return;
  if (!(s.avail["robot.status"] || {}).enabled) return;
  checked.add(r.id);
  setTimeout(() => ops.run("robot.status", { robot: r.id }), 0);
}

// The Battery line, always shown: the last fcctl battery (the app reads it every 90 s while idle; a click on it reads
// it now) with its age. Below 50 % it pulses ("low"); below 25 % or with the server's swap warning it is red ("bad").
// No reading, a failed one, or one older than BATT_OLD_S: "–" and the age, never a pulse (an old number may be wrong).
// Returns {text: the tooltip, short: the big figure, level: null | "low" | "bad", ago: the small line beside it}.
const BATT_FLASH_PCT = 50, BATT_LOW_PCT = 25, BATT_OLD_S = 600;
const ago = (sec) => sec < 90 ? `${Math.max(0, Math.round(sec))} s ago` : `${Math.round(sec / 60)} min ago`;
export function battery(s, rid) {
  const b = (s.battery || {})[rid], warn = (((s.play || {}).robots || {})[rid] || {}).setup;
  if (!b) return { text: "Battery – · not read yet", short: "–", level: null, ago: "not read yet" };
  const age = s.t - b.t, pct = b.pct;
  if (!b.ok) return { text: `Battery – · ${b.error || "no reading"} (${ago(age)})`, short: "–", level: null, ago: `${b.error || "no reading"}, ${ago(age)}` };
  if (b.wall_power) return { text: `Battery: wall power · ${ago(age)}`, short: "wall", level: null, ago: ago(age) };
  if (age > BATT_OLD_S) return { text: `Battery – · last ${pct != null ? pct + " %" : "?"} ${ago(age)}`, short: "–", level: null,
    ago: `last ${pct != null ? pct + " %" : "?"} ${ago(age)}` };
  const level = (warn && warn.battery_warn) || (pct != null && pct < BATT_LOW_PCT) ? "bad" : pct != null && pct < BATT_FLASH_PCT ? "low" : null;
  return { text: `Battery ${pct != null ? pct + " % · " : ""}${b.volts != null ? b.volts.toFixed(1) + " V" : "?"} · ${ago(age)}`
    + (level === "bad" ? " · LOW: swap before playing" : ""), short: pct != null ? `${pct} %` : "?", level, ago: ago(age) };
}

// LEVEL: card state -> colour level. WORD: the state word on the card. ROLE: the brain's role as shown while playing.
const LEVEL = { READY: "ok", DOWN: "bad", ERROR: "bad", BUSY: "warn" };
const WORD = { UNKNOWN: "NOT CHECKED", OFF: "OFF", HOMED: "HOMED", READY: "READY", DOWN: "DOWN", ERROR: "ERROR", BUSY: "BUSY", SIM: "SIM" };
const ROLE = { attack: "ATTACK", defend: "GOALIE", goto: "TO SPOT" };
const TYPICAL_S = { ready: 30, getup: 20, down: 10, status: 5, battery: 5, stop: 5 };   // progress bar scale per op
const HIDE_MORE = new Set(["battery", "fell"]);   // battery: the battery itself is the button; fell: It fell
// The link fact: on with its round trip (p95), or why not (lstat = /state link[rid], null without a link). Off and
// probing: the link is trying every address it knows for the robot (link.py). On over Tailscale: relayed, slower.
export function linkFact(s, rid) {
  if (!s.link) return s.source === "sim" ? { text: "Link: sim", level: null } : { text: "Link off (no link in this app)", level: "warn" };
  const L = s.link[rid];
  if (!L || !L.connected) return { text: L && L.probing ? "Link OFF: trying every address" : "Link OFF", level: "bad" };
  const ms = L.rtt_p95_ms, ts = L.tailscale ? " via Tailscale" : "";
  return { text: (ms != null ? `Link ${Math.round(ms)} ms` : "Link on") + ts,
           level: ms > 250 ? "bad" : ms > 120 || ts ? "warn" : null };
}
// What the robot's own last status says that the operator should know (fcctl status: robot/README): Wi-Fi power save
// on drops the link (Ready turns it off); a bridge that is not running says the error it ended with.
export function piFacts(st) {
  const out = [];
  if (st && st.wifi_power_save === "on") out.push({ text: "Wi-Fi power save ON: link drops (Ready turns it off)", level: "warn" });
  const b = st && st.bridge;
  if (b && b.alive === false && b.last_error) out.push({ text: `Bridge stopped: ${b.last_error}`, level: "bad" });
  return out;
}
// What to do with a robot that is down, step by step (play.GETUP_ASK: belly or feet, never its side; no homing)
const getUpSteps = (n, sim, paused) => [sim ? `Stand ${n} up on the field` : "Set it on its belly or feet (not its side)",
  sim ? "Press Get up" : "Press Get up (~20 s, no homing)", paused ? "Then Resume (right)" : "Then it is READY again"];

// robotCard(s, r, ops) -> the card for robot r, built anew on every render. Reads /state play.robots[id] (setup: the
// server's card state; health, role, action, playing), ops[id] (the running fcctl op: elapsed time, progress bar),
// estop[id] (the latch), link[id] (round trip, tilt), world.robots[id].age (seen by the camera: under 0.5 s), battery,
// robot_status and avail. A sim robot has no fcctl (state SIM): its card offers It fell and, once latched, Get up,
// both through the e-stop latch (estop / estop.clear). A real robot never checked gets one status (autoCheck).
export function robotCard(s, r, ops) {
  const pr = s.play.robots[r.id] || {}, hl = pr.health || { level: "off", text: "" }, f = s.play.flow, n = NAME(r.id);
  const su = pr.setup || { state: "SIM", more: [] }, op = s.ops[r.id], real = su.state !== "SIM", mine = busy.has(r.id);
  const sim = !real, latched = !!s.estop[r.id];
  const state = sim && latched ? "DOWN" : su.state;
  const elapsed = su.state === "BUSY" && op && op.running && op.t0 != null ? Math.max(0, Math.round(s.t - op.t0)) : null;
  const prog = elapsed != null ? Math.min(100, 100 * elapsed / (TYPICAL_S[op.op] || 20)) : null;
  if (real) autoCheck(s, r, ops);
  const p = su.primary, bat = real ? battery(s, r.id) : null, lk = linkFact(s, r.id);
  const L = (s.link || {})[r.id], tilt = L && L.imu && typeof L.imu.tilt_deg === "number" ? L.imu.tilt_deg : null;
  const me = ((s.world || {}).robots || {})[r.id], seen = !!me && me.age < 0.5;
  const fellPrimary = (p && p.k === "getup") || (sim && latched);
  const k = (x) => `${r.id}:${x}`, pk = (x, text) => { const q = pressOf(k(x)); return q ? `${text}: ${q.text}` : text; };
  const btn = (key, label, props, onclick) => h("button", { class: "btn", type: "button", "data-k": key, onclick, ...props }, label);

  // the actions, all visible: primary, It fell, the rest of the state's actions, E-stop
  const acts = [];
  if (real && p) acts.push(h("button", { class: "btn big", type: "button", "data-k": `primary-${p.k}`, "data-tone": mine ? null : "go",
    "aria-disabled": String(mine), title: p.ask || p.label, onclick: () => setupPress(ops, r) }, mine ? "Checking…" : p.label));
  if (sim && latched) acts.push(btn("primary-getup", pk("getup", "Get up"), { class: "btn big", "data-tone": "go" },
    () => press(k("getup"), () => ops.run("estop.clear", { robot: r.id }, { done: `${n} back up (sim)` }))));
  if ((real && state === "READY") || (sim && !latched))
    acts.push(btn("fell", pk("fell", "It fell"), { "data-tone": "warn", title: "It fell or went limp and the app did not see it: pauses the match, legs off; then the Get-up steps" },
      () => press(k("fell"), () => itFell(s, r, ops))));
  for (const m of su.more || []) {
    if (HIDE_MORE.has(m.k) || (state === "READY" && m.k === "stack-off")) continue;   // READY: Lie down, then Stack off
    const av = s.avail[m.op] || {}, off = av.enabled === false, prm = (ops.get(m.op) || {}).params || {};
    acts.push(btn(m.k, m.label, { "aria-disabled": String(off), title: off ? av.reason : m.ask || m.label }, async () => {
      // an op that wants the operator's Yes (confirm, seen_t: Get up, Home / Ready / Re-arm) goes the primary's way
      if (prm.confirm || prm.seen_t) return setupPress(ops, r, m.k);
      if (m.ask && !await question(r, m)) return;
      ops.run(m.op, { robot: r.id, ...(m.args || {}) }, { confirmed: true });
    }));
  }
  acts.push(btn("estop", pk("estop", `E-stop ${n}`), { "data-tone": "stop", title: `Legs off on ${n} now (damped drop), latched` },
    () => press(k("estop"), () => ops.run("estop", { robot: r.id }, { done: `E-stop sent to ${n}`, level: "bad" }))));

  // the one line: what to do now (or, playing, what it is doing)
  const playing = f && pr.playing && (state === "READY" || state === "SIM");
  const say = elapsed != null ? `${su.say || su.label}` : fellPrimary ? `${real && su.say ? su.say.split(":")[0] : `${n} FELL`}: GET IT UP` : playing ? `${ROLE[pr.role] || "PLAYING"} · ${cap(pr.action || "")}`
    : real ? su.say || cap(hl.text) : latched ? `${n} IS DOWN (SIM)` : `${n}: SIMULATED`;
  const bread = real && (s.avail["robot.battery"] || {}).enabled;
  return h("div", { class: "card rcard", "data-team": r.team, "data-state": state, "data-level": LEVEL[state] === "bad" ? "bad" : null },
    h("div", { class: "card-head" }, h("span", { class: "display rname" }, n),
      h("span", { class: "plate stword display", "data-level": LEVEL[state] || null }, h("span", null, WORD[state] || state)),
      h("i", { class: "light", "data-level": hl.level, title: hl.text }),
      bat ? h("button", { class: "batt num", type: "button", "data-k": "battery", "data-level": bat.level, "aria-disabled": String(!bread),
        title: bat.text + (bread ? " (click: read it now)" : ""), onclick: () => bread && ops.run("robot.battery", { robot: r.id }, { done: `${n}: reading the battery` }) },
        h("b", null, bat.short), h("small", null, bat.ago)) : h("span", { class: "batt", "data-k": "battery" }, h("small", null, "sim: no battery"))),
    h("div", { class: "facts num" },
      h("span", { class: "fact", "data-level": lk.level }, lk.text),
      tilt != null ? h("span", { class: "fact", "data-level": tilt > 35 ? "bad" : tilt > 20 ? "warn" : null }, `Tilt ${Math.round(tilt)}°`) : null,
      s.source === "camera" ? h("span", { class: "fact", "data-level": seen ? null : "warn" }, seen ? "Camera sees it" : "Camera: NOT SEEN") : null,
      f && !pr.playing ? h("span", { class: "fact" }, "Not playing") : null),
    ...(real ? piFacts((s.robot_status || {})[r.id]) : []).map((x) => h("div", { class: "why", "data-level": x.level }, x.text)),
    h("div", { class: "say display", "data-level": LEVEL[state] === "bad" ? "bad" : null }, say),
    fellPrimary ? h("ol", { class: "howto" }, getUpSteps(n, sim, !!f && f.phase === "paused").map((t) => h("li", null, t))) : null,
    prog != null ? h("div", { class: "meter", title: `${su.label} ${elapsed} s` }, h("i", { style: { width: prog + "%" } })) : null,
    elapsed != null ? h("div", { class: "why num" }, `${su.label} ${elapsed} s (usually ~${TYPICAL_S[op.op] || 20} s)`) : null,
    real && su.fail && su.state !== "BUSY" ? h("div", { class: "why", "data-level": "bad" }, `Last error: ${su.fail}`) : null,
    h("div", { class: "acts" }, acts));
}

// It fell: the robot is marked down at once, with no question (estop fell=true: legs off, latched; the card becomes
// the Get-up steps). For a fall the robot did not report (its walker's own fall stop keeps fcctl "ready").
// No pause is sent: the app's latch pauses a running match by itself, and a pause sent first held the legs-off behind
// its HTTP answer (Dec 3 review; tests/js/ask_test.mjs checks that the estop goes out alone).
function itFell(s, r, ops) {   // the E-STOP alone, at once: the app's latch pauses the match (a pause sent first held the legs-off behind it)
  return ops.run("estop", { robot: r.id, fell: true }, { confirmed: true, done: `${NAME(r.id)} marked fallen: follow the steps on its card`, level: "bad" });
}

// Home / Ready / Re-arm need a status at most ~12 s old: the press itself runs one (the button says Checking… and
// stays where it is), then asks. No status on hover: while it ran the card was BUSY with no big button, so the button
// under the pointer vanished and E-stop moved into its place (Dec 3 audit).

// the Camera card: camera found / fps, field calibrated, ball seen; Fit field; field size, goals, ball colour and size
// (setup, once per site: compact, all visible)
let fit = null;                  // this page's last Fit field: {busy} or the op's reply
// Reads /state eye (null in sim: "No camera"), avail, field_json / fit_size / field_source (is a saved size waiting
// for a Fit field?), world.ball.age (seen: under 1 s), goals and ball. Left column: status and Fit field; right: the
// setup rows (field size, goals, ball), only with a camera.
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
  // field.json's size differs from the camera's fitted one (a new size was saved): Fit field puts the tags on it
  const fj = s.field_json, fs = s.fit_size, refit = !!(fj && fs && s.field_source === "camera" && s.params && s.params.eye_fit_measured_field
    && (Math.abs(fj[0] - fs[0]) > 0.005 || Math.abs(fj[1] - fs[1]) > 0.005));
  const ball = s.world && s.world.ball, bseen = !!ball && ball.age < 1;
  const level = ok ? (e.paused ? "bad" : "ok") : e ? "warn" : "off";
  const stat = !e ? "No camera (sim)" : e.paused ? "Picture FROZEN: check the phone" : `Camera ${Math.round(e.fps)} fps`;
  const lines = ops && s.avail && e;
  return h("div", { class: "card ccard", "data-level": e && e.paused ? "bad" : null },
    h("div", { class: "cmain" },
      h("div", { class: "card-head" }, h("span", { class: "display rname" }, "CAMERA"), h("i", { class: "light", "data-level": level })),
      h("div", { class: "facts num" },
        h("span", { class: "fact", "data-level": e && (e.paused || e.fps < 15) ? "warn" : null }, stat),
        e ? h("span", { class: "fact", "data-level": ok ? null : "bad" }, ok ? `Field calibrated${field ? ": " + field[0].replace("field ", "") : ""}` : "Field NOT calibrated") : null,
        e ? h("span", { class: "fact", "data-level": bseen ? null : "warn" }, bseen ? "Ball seen" : "Ball NOT seen") : null),
      av && e ? h("div", { class: "acts" }, h("button", { class: "btn", type: "button", "data-k": "fit", "data-tone": refit || (e && !ok) ? "go" : null,
        "aria-disabled": String(!av.enabled || !!(fit && fit.busy) || fieldUi.editing),
        title: av.enabled ? "Re-fits lens, field size and camera pose from the corner tags (up to ~8 s): field empty, 4 corner tags visible" : av.reason, onclick: run },
        fit && fit.busy ? "Fitting…" : "Fit field"),
        h("span", { class: "why", "data-level": refit ? "bad" : null }, refit ? "New size saved: Fit field to use it" : av.enabled ? "Field empty, 4 corner tags in view" : av.reason)) : null,
      res ? h("div", { class: "why", "data-level": fit.ok ? "ok" : "bad" }, res) : null),
    lines ? h("div", { class: "cset" },
      fj ? fieldSizeRow(s, ops) : null,
      h("div", { class: "acts goalsline" },
        fieldUi.editing ? h("span", { class: "why", "data-level": "bad" }, "Editing goals: the buttons are on the picture") : goalsRow(s, ops),
        fieldUi.editing ? null : h("button", { class: "btn", type: "button", "data-k": "goals", "aria-disabled": String(!(s.goals || {}).editable),
          title: (s.goals || {}).editable ? "Move each goal mouth on the camera view" : (s.goals || {}).reason,
          onclick: () => ops.run("goals.edit") }, "Edit goals"),
        h("button", { class: "btn", type: "button", "data-k": "lines", title: "Show or hide the drawn field lines", onclick: () => ops.run("field.lines") },
          fieldUi.show ? "Hide lines" : "Show lines")),
      // /state sends ball = {error} when its read failed: ballRow on it threw on every poll and froze the whole strip
      !s.ball ? null : s.ball.error ? h("div", { class: "why", "data-level": "bad" }, `Ball: ${s.ball.error}`) : ballRow(s, ops)) : null);
}

// Field size (op field.size, idle only): measured between corner-tag centres, saved to field.json and live at once
// (Fit field then puts the tags on it). The eye's own check, when it has one: what the fitted tags say.
function fieldSizeRow(s, ops) {
  const av = s.avail["field.size"] || {}, off = av.enabled === false, [L, W] = s.field_json;
  const sc = s.eye && s.eye.cal && s.eye.cal.size_check;
  const inp = (k, v, lo, hi) => h("input", { class: "num-in num", type: "number", "data-k": `field-${k}`, min: lo, max: hi, step: "0.01",
    value: v.toFixed(2), disabled: off || null, title: off ? av.reason : `${k} between corner-tag centres, m (${lo}-${hi})`,
    onkeydown: (e) => { if (e.key === "Enter") { e.preventDefault(); save(e.currentTarget); } } });
  const save = async (el) => {
    const row = el.closest(".fieldsize"), num = (k) => parseFloat(row.querySelector(`[data-k="field-${k}"]`).value);
    const length = num("length"), width = num("width");
    if (!(length >= 1 && length <= 10 && width >= 0.8 && width <= 8)) { ops.toast("Field size: length 1-10 m, width 0.8-8 m", "bad"); return; }
    const r = await ops.run("field.size", { length, width });
    if (r && r.ok) ops.toast(`Field ${length.toFixed(2)} × ${width.toFixed(2)} m saved` + (r.fit_needed ? ": now Fit field" : ""), r.fit_needed ? "bad" : null);
  };
  return h("div", null,
    h("div", { class: "fieldsize" }, h("span", { class: "why", title: "Measured between corner-tag centres" }, "Field"), inp("length", L, 1, 10), "×", inp("width", W, 0.8, 8), "m",
      h("button", { class: "btn", type: "button", "data-k": "field-save", "aria-disabled": String(off), title: off ? av.reason : "Save to field.json; then Fit field",
        onclick: (e) => save(e.currentTarget) }, "Save")),
    sc && sc.tags_say ? h("div", { class: "why", "data-level": sc.ok ? null : "bad" },
      `Tags say ${sc.tags_say[0].toFixed(2)} × ${sc.tags_say[1].toFixed(2)} m (${(+sc.off_pct).toFixed(1)} % off)${sc.ok ? "" : ": measure again, or Fit field"}`) : null);
}

// Goals line on the Camera card: what the goals are now (fitted / edited, saved or not). While editing, play.html
// shows it over the picture instead (#gedit): which goal, step, arrow and width buttons (the keys are shortcuts),
// Save, Reset, Done (goals.* ops, idle only). The goal edit moves where brains, keeper and referee put each goal
// (app.goals_state, goals.py).
const MOVES = [["goals.left", "←", "ArrowLeft"], ["goals.up", "↑", "ArrowUp"], ["goals.down", "↓", "ArrowDown"], ["goals.right", "→", "ArrowRight"],
  ["goals.narrower", "− width", "-"], ["goals.wider", "+ width", "+"]];
export function goalsRow(s, ops) {
  const g = s.goals || {};
  if (!fieldUi.editing) return h("div", { class: "why", "data-level": g.edit && Object.keys(g.edit).length ? (g.saved ? "ok" : "bad") : null },
    g.edit && Object.keys(g.edit).length ? `Goals edited${g.saved ? "" : ", NOT saved"}: ${g.words}` : "Goals: centred on the fitted ends");
  return h("div", { class: "goaledit" },
    h("div", { class: "why", "data-level": g.saved ? null : "bad" }, `${g.words || "fitted"}${g.saved ? " (saved)" : " (not saved)"}`),
    h("div", { class: "acts" },
      h("div", { class: "seg", title: "Which goal the buttons move (X)" }, ["west", "east"].map((k) => h("button", { type: "button", "data-k": `goal-${k}`,
        "aria-pressed": String(fieldUi.sel === k), "data-team": k === "west" ? "blue" : "red", onclick: () => { fieldUi.sel = k; } }, k === "west" ? "West (blue)" : "East (red)"))),
      h("div", { class: "seg", title: "Step per press (Shift with a key: 5 cm)" }, [false, true].map((big) => h("button", { type: "button", "data-k": `step-${big}`,
        "aria-pressed": String(!!fieldUi.big === big), onclick: () => { fieldUi.big = big; } }, big ? "5 cm" : "1 cm")))),
    h("div", { class: "dpad" }, MOVES.map(([op, label, key]) => h("button", { class: "btn", type: "button", "data-k": op, "data-key": key,
      title: `${label} (key ${key})`, onclick: (e) => ops.run(op, e.shiftKey ? { big: true } : {}) }, label))),
    h("div", { class: "acts" },
      h("button", { class: "btn", type: "button", "data-k": "goals-save", "data-key": "Enter", "data-tone": "go", onclick: () => ops.run("goals.enter") }, "Save"),
      h("button", { class: "btn", type: "button", "data-k": "goals-reset", onclick: () => ops.run("goals.reset", {}, { done: "Goals back to the fit" }) }, "Reset"),
      h("button", { class: "btn", type: "button", "data-k": "goals-done", "data-key": "L", onclick: () => ops.run("goals.edit") }, "Done")));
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
  const warn = b.warnings && b.warnings.length;
  return h("div", { class: "ballrow" },
    picking || warn ? h("div", { class: "why", "data-level": warn ? "bad" : null },
      picking ? "Click the ball in the camera view (Pick colour again cancels)" : b.warnings.join(" · ")) : null,
    h("div", { class: "acts" }, h("span", { class: "why", title: `Ball: ${b.profile}, r ${cm} cm${b.unchecked && b.unchecked.length ? ` (no board colour for ${b.unchecked.join(", ")}: overlap not checked)` : ""}` }, "Ball"),
      h("div", { class: "seg", "aria-disabled": String(off), title: off ? b.busy : "Switch the ball: its saved colour and size" },
        b.profiles.map((k) => h("button", { type: "button", "data-k": `ball-${k}`, "aria-pressed": String(b.profile === k), style: `--team:${BALL_COL[k] || "var(--c-ink)"}`,
          onclick: () => { stopPick(); if (b.profile !== k) ops.run("ball.use", { profile: k }, { done: `Ball: ${k}` }); } }, k[0].toUpperCase() + k.slice(1)))),
      h("button", { class: "btn", type: "button", "data-k": "ball-pick", "aria-pressed": String(picking), "aria-disabled": String(off),
        title: off ? b.busy : `Sample the ${b.profile} ball's colour: click this, then click the ball in the camera view`, onclick: pick },
        picking ? "Cancel pick" : "Pick colour"),
      h("label", { class: "ballr", title: off ? b.busy : "Ball radius in cm (Set applies it live and saves it)" }, "r",
        h("input", { class: "num-in", type: "number", "data-k": `ball-r-${b.profile}`, min: "3", max: "20", step: "0.1", value: cm, disabled: off || null,
          onkeydown: (e) => { if (e.key === "Enter") { e.preventDefault(); setR(e.currentTarget); } } }), "cm"),
      h("button", { class: "btn", type: "button", "data-k": "ball-r-set", "aria-disabled": String(off),
        onclick: (e) => setR(e.currentTarget.parentNode.querySelector("input")) }, "Set")));
}

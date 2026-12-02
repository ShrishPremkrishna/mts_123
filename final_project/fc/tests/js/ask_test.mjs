// The UI kit's one-question dialog and a card press racing another question, under a tiny DOM stand-in (node, no
// browser). Run by tests/test_ui_kit.py: `node tests/js/ask_test.mjs` prints "ok" or throws.
import assert from "node:assert/strict";
import { registerHooks } from "node:module";
import { fileURLToPath, pathToFileURL } from "node:url";

const KIT = fileURLToPath(new URL("../../ui/kit/", import.meta.url));
registerHooks({ resolve: (spec, ctx, next) => spec.startsWith("/kit/")
  ? { url: pathToFileURL(KIT + spec.slice(5)).href, shortCircuit: true } : next(spec, ctx) });

// ---- just enough DOM for h(), the toast and the dialog ----
class Node_ { constructor(t) { this.nodeType = t; this.childNodes = []; this.parentNode = null; }
  append(...ns) { for (const n of ns) { n.parentNode = this; this.childNodes.push(n); } }
  replaceChildren(...ns) { this.childNodes = []; this.append(...ns); }
  remove() { if (this.parentNode) this.parentNode.childNodes = this.parentNode.childNodes.filter((n) => n !== this); }
  get textContent() { return this.nodeType === 3 ? this.nodeValue : this.childNodes.map((n) => n.textContent).join(""); }
  set textContent(v) { this.childNodes = [new Text_(v)]; } }
class Text_ extends Node_ { constructor(v) { super(3); this.nodeValue = String(v); } }
class El extends Node_ {
  constructor(tag) { super(1); this.nodeName = tag.toUpperCase(); this.attrs = new Map(); this.dataset = {}; this.style = {}; this.open = false; }
  setAttribute(k, v) { this.attrs.set(k, String(v)); if (k.startsWith("data-")) this.dataset[k.slice(5)] = String(v); }
  getAttribute(k) { return this.attrs.has(k) ? this.attrs.get(k) : null; }
  hasAttribute(k) { return this.attrs.has(k); }
  removeAttribute(k) { this.attrs.delete(k); }
  addEventListener() {}
  insertAdjacentHTML() {}
  focus() { doc.activeElement = this; }
  showModal() { this.open = true; }
  close() { if (!this.open) return; this.open = false; setTimeout(() => this.onclose && this.onclose(), 0); }   // a browser fires "close" as a task
  click() { this.__on.click.call(this, {}); }
  find(k) { if (this.getAttribute("data-k") === k) return this; for (const c of this.childNodes) { const f = c.find && c.find(k); if (f) return f; } return null; }
}
const doc = { activeElement: null, createElement: (t) => new El(t), createElementNS: (_, t) => new El(t),
  createTextNode: (v) => new Text_(v), addEventListener() {} };
doc.body = new El("body");
globalThis.document = doc;
globalThis.window = {};

const kit = await import(pathToFileURL(KIT + "kit.js").href);
const { setupPress, robotCard } = await import(pathToFileURL(KIT + "robots.js").href);
const notes = [];
const toast0 = kit.createToast();   // the page's toast (kit uses it for "not asked")
void toast0;
const dlg = doc.body.childNodes.find((n) => n.nodeName === "DIALOG");
const enter = (target, repeat = false) => dlg.onkeydown({ key: "Enter", repeat, target, preventDefault() {}, stopPropagation() {} });
const toastText = () => doc.body.childNodes.find((n) => n.getAttribute && n.getAttribute("class") === "toast").textContent;

// D: Enter presses the FOCUSED button: Yes (the default focus) confirms, Cancel focused cancels, a held Enter does nothing
let p = kit.ask({ title: "Home BLUE", lines: ["On the stand?"], yes: "Home BLUE" });
enter(dlg.find("yes"), true);
assert.equal(dlg.open, true, "a repeated Enter must not answer");
enter(doc.activeElement);
assert.equal(await p, true);
p = kit.ask({ title: "Home BLUE", lines: ["On the stand?"], yes: "Home BLUE" });
dlg.find("no").focus();
enter(doc.activeElement);
assert.equal(await p, false, "Enter with Cancel focused must cancel");
assert.equal(dlg.open, false);

// a question asked right after a Yes is not answered by the old dialog's late "close" event
p = kit.ask({ title: "One", lines: ["?"], yes: "One" });
enter(doc.activeElement);
const p2 = kit.ask({ title: "Two", lines: ["?"], yes: "Two" });
assert.equal(await p, true);
await new Promise((r) => setTimeout(r, 5));
assert.equal(dlg.open, true);
dlg.find("yes").click();
assert.equal(await p2, true, "the second question is answered by its own Yes");
await new Promise((r) => setTimeout(r, 5));

// B: a second question while one is open is NOT asked (false at once, with a toast); the open one keeps its target
p = kit.ask({ title: "Ready RED", lines: ["On the floor?"], yes: "Ready RED" });
assert.equal(await kit.ask({ title: "Ready BLUE", lines: ["On the floor?"], yes: "Ready BLUE" }), false);
assert.equal(dlg.dataset.title, "Ready RED");
assert.match(toastText(), /Not asked "Ready BLUE".*"Ready RED"/);
enter(doc.activeElement);
assert.equal(await p, true, "Enter answers the question on screen (RED)");

// choices: one button per answer, the focused one answers Enter (G: "Which robot fell?")
p = kit.ask({ title: "Which robot fell?", lines: ["?"], choices: [{ label: "BLUE fell", value: "blue" }, { label: "RED fell", value: "red" }] });
dlg.find("yes1").focus();
enter(doc.activeElement);
assert.equal(await p, "red");
await new Promise((r) => setTimeout(r, 5));

// The card's ONE primary button (robots.setupPress). Card states come from the server (play.robot_state).
let seq = 0, s, landed = "homed";
const runs = [];
const homed = (age) => ({ phase: "homed", phase_age: age, setup: { state: "HOMED", say: "MOVE BLUE TO THE FLOOR, THEN READY",
  primary: { k: "ready", op: "robot.ready", label: "Ready", args: {}, ask: "On the floor?" }, more: [] } });
const down = () => ({ phase: "homed", phase_age: 1, setup: { state: "DOWN", say: "BLUE FELL",
  primary: { k: "getup", op: "robot.getup", label: "Get up", args: {}, ask: "Belly or feet?" }, more: [] } });
s = { ops: {}, play: { robots: { blue: homed(300) } } };
const ops = {
  store: { get: () => s }, toast: (t) => notes.push(t), get: (n) => ({ params: n.startsWith("robot.") && n !== "robot.status" ? { confirm: {} } : {} }),
  async run(name, args) {
    runs.push([name, args.robot, !!args.confirm]);
    if (name !== "robot.status") return { ok: true };       // no seq: the press does not wait for its result here
    const my = ++seq; s.ops[args.robot] = { seq: my, running: true, op: "status" };
    setTimeout(() => {                    // the status lands ~0.2 s later
      s.play.robots.blue = landed === "homed" ? homed(1) : down();
      s.ops[args.robot] = { seq: my, running: false, op: "status" };
    }, 200);
    return { ok: true, seq: my };
  },
};
const blue = { id: "blue", team: "blue" };
const wait = (ms) => new Promise((r) => setTimeout(r, ms));

// 1. another robot's question is open: BLUE's is not asked (kit says why), nothing but the status ran, not stuck
const red = kit.ask({ title: "Home RED", lines: ["On the stand?"], yes: "Home RED" });
await setupPress(ops, blue);
assert.equal(dlg.dataset.title, "Home RED", "RED's question must keep its target");
assert.deepEqual(runs, [["robot.status", "blue", false]], "nothing moved BLUE");
enter(doc.activeElement);
assert.equal(await red, true);
await wait(250);                                            // that status landed: phase fresh now

// 2. fresh phase: asks at once, Yes runs robot.ready with confirm (no second status: one ssh per press at most)
let press = setupPress(ops, blue);
await wait(5);
assert.equal(dlg.dataset.title, "Ready BLUE");
dlg.find("yes").click();
await press;
assert.deepEqual(runs.slice(1), [["robot.ready", "blue", true]]);

// 3. old phase: the status runs WHILE the question is open; it lands DOWN, so Yes moves nothing and says so
s.play.robots.blue = homed(300); landed = "down"; runs.length = 0; notes.length = 0;
press = setupPress(ops, blue);
await wait(5);
assert.equal(dlg.dataset.title, "Ready BLUE");
dlg.find("yes").click();
await press;
assert.deepEqual(runs, [["robot.status", "blue", false]], "state changed: no Ready");
assert.match(notes.at(-1), /changed: Blue fell\. Nothing moved/);

// 4. a second press while the first is still checking is not lost silently
s.play.robots.blue = homed(300); landed = "homed"; notes.length = 0;
press = setupPress(ops, blue);
await setupPress(ops, blue);
assert.match(notes.at(-1), /still checking/);
dlg.find("no").click();
await press;
await wait(250);

// ---- the operator's Yes is the confirm point (B1), the card re-read after the waits (S1), G never offers "Which robot
// fell?" while a robot is latched / busy and that question starts on Cancel (S2), Home all names both results (S6) ----
const { getUpOp, setupAll } = await import(pathToFileURL(KIT + "robots.js").href);
const off = (age) => ({ phase: "off", phase_age: age, setup: { state: "OFF", say: "PUT ON THE STAND, THEN HOME",
  primary: { k: "home", op: "robot.ready", label: "Home", args: { home: true }, ask: "On the stand?" }, more: [] } });
const readyCard = () => ({ phase: "ready", phase_age: 1, setup: { state: "READY", say: "IS READY", primary: null, more: [] } });
const sent = [], notes2 = [], land = {};
let seq2 = 100, reply = () => ({ ok: true });
const s2 = { t: 100, ops: {}, estop: {}, active: ["blue", "red"], source: "camera",
  robots: [{ id: "blue", team: "blue" }, { id: "red", team: "red" }], play: { robots: { blue: homed(1), red: readyCard() } } };
const ops2 = {
  store: { get: () => s2 }, toast: (t) => notes2.push(t),
  get: (n) => ({ params: ["robot.ready", "robot.getup"].includes(n) ? { confirm: {}, seen_t: {} } : {} }),
  async run(name, args) {
    sent.push({ name, ...args });
    if (name !== "robot.status") return reply(name, args);
    const my = ++seq2, rid = args.robot;
    s2.ops[rid] = { seq: my, running: true, op: "status" };
    setTimeout(() => { s2.play.robots[rid] = land[rid](); s2.ops[rid] = { seq: my, running: false, op: "status" }; }, 100);
    return { ok: true, seq: my };
  },
};
const names = () => sent.map((x) => x.name);

// B1: old phase, status runs while the question is open; an E-STOP lands after Yes: nothing moves, the toast says why
s2.play.robots.blue = homed(300); land.blue = () => homed(1);
press = setupPress(ops2, blue);
await wait(5);
dlg.find("yes").click();
await wait(1);                                              // the store's next poll, after the Yes
s2.estop.blue = { by: "operator", wall: "20:00:01", confirmed: false }; s2.t = 101;
await press;
assert.deepEqual(names(), ["robot.status"], "E-STOP after Yes: no Ready");
assert.match(notes2.at(-1), /E-STOP pressed after you confirmed: nothing moved/);
// ...and without it, Ready carries seen_t = the server state time of the screen the operator said Yes on
delete s2.estop.blue; s2.t = 200; s2.play.robots.blue = homed(1); sent.length = 0;
press = setupPress(ops2, blue);
await wait(5);
dlg.find("yes").click();
await wait(1);
s2.t = 205;
await press;
assert.deepEqual(sent.map((x) => [x.name, x.seen_t]), [["robot.ready", 200]]);

// S1: fresh when asked, old by the time of Yes (a long question): the CURRENT card is checked, a new status runs
s2.play.robots.blue = homed(1); sent.length = 0;
press = setupPress(ops2, blue);
await wait(5);
s2.play.robots.blue = homed(20);
dlg.find("yes").click();
await press;
assert.deepEqual(names(), ["robot.status", "robot.ready"], "old phase after a long question: status, then Ready");

// S2: BLUE latched and BUSY (its Get up runs), RED ready: G says so, no "Which robot fell?" that Enter would answer RED
s2.estop.blue = { by: "robot", wall: "20:01:00", confirmed: true }; notes2.length = 0; sent.length = 0;
s2.play.robots.blue = { phase: "homed", phase_age: 1, setup: { state: "BUSY", say: "BLUE STANDING UP", primary: null, more: [] } };
await getUpOp(ops2).run(s2);
assert.equal(dlg.open, false, "no question while a robot is latched / busy");
assert.match(notes2.at(-1), /Blue standing up/);
assert.deepEqual(sent, []);
// nobody latched, both READY: the question opens with Cancel focused; Enter marks nobody fallen
delete s2.estop.blue; s2.play.robots.blue = readyCard();
p = getUpOp(ops2).run(s2);
await wait(5);
assert.equal(dlg.dataset.title, "Which robot fell?");
assert.equal(doc.activeElement, dlg.find("no"), "Which robot fell? starts on Cancel");
enter(doc.activeElement);
await p;
assert.deepEqual(sent, [], "Enter on the default focus marks nobody fallen");
await wait(5);

// S6: Home all, both refused by the server: one toast names both robots' results (not the last one only)
s2.play.robots.blue = off(1); s2.play.robots.red = off(1); land.blue = () => off(1); land.red = () => off(1);
reply = (name, a) => ({ ok: false, error: `refused ${a.robot}` }); notes2.length = 0; sent.length = 0;
press = setupAll(ops2, s2.robots, "home");
await wait(5);
dlg.find("yes").click();
await press;
assert.deepEqual(sent.filter((x) => x.name === "robot.ready").map((x) => [x.robot, x.home, x.seen_t]), [["blue", true, 205], ["red", true, 205]]);
assert.match(notes2.at(-1), /BLUE: refused blue · RED: refused red/);

// the card: exactly one big primary button when the state has one, none otherwise; E-stop always; More collapsed
const all = (el, pred, out = []) => { if (el.nodeType === 1 && pred(el)) out.push(el); for (const c of el.childNodes || []) all(c, pred, out); return out; };
for (const [state, primary] of [["UNKNOWN", "check"], ["OFF", "home"], ["HOMED", "ready"], ["BUSY", null], ["READY", null], ["DOWN", "getup"], ["ERROR", "check"]]) {
  const su = { state, say: state, label: "", primary: primary && { k: primary, op: "robot.status", label: primary, args: {} },
               more: state === "READY" ? [{ k: "fell", op: "estop", label: "Mark fallen", args: { fell: true } }] : [] };
  const st = { t: 0, avail: { "robot.status": { enabled: false } }, estop: {}, ops: {}, battery: {},
               play: { flow: null, robots: { blue: { setup: su, health: { level: "ok", text: "" } } } } };
  const el = robotCard(st, { id: "blue", team: "blue", host: "pi" }, ops);
  assert.equal(all(el, (n) => (n.getAttribute("data-k") || "").startsWith("primary-")).length, primary ? 1 : 0, state);
  assert.equal(all(el, (n) => n.getAttribute("data-k") === "estop").length, 1, state);
  const more = all(el, (n) => n.nodeName === "DETAILS");
  assert.equal(more.length, su.more.length ? 1 : 0, state);
  if (more.length) assert.equal(more[0].hasAttribute("open"), false, "More starts collapsed");
}
console.log("ok");

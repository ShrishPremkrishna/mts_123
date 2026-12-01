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
const { setupPress } = await import(pathToFileURL(KIT + "robots.js").href);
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

// B end to end: Ready on a LINK DOWN card asks only after its status returns; another robot's question is open then
let seq = 0, s;
const runs = [];
const card = (setup, age) => ({ phase: "ready", phase_age: age, setup });
s = { ops: {}, play: { robots: { blue: card({ step: "link", ready: { on: false, label: "Ready" } }, 300) } } };
const ops = {
  store: { get: () => s }, toast: (t) => notes.push(t), get: () => ({ params: {} }),
  async run(name, args) {
    runs.push([name, args.robot]);
    if (name !== "robot.status") return { ok: true };
    const my = ++seq; s.ops[args.robot] = { seq: my, running: true };
    setTimeout(() => {                    // the status lands ~0.3 s later: link down, Ready now asks
      s.play.robots.blue = card({ step: "link", op: "robot.ready", label: "Ready", ready: { on: true, label: "Ready", ask: "On the floor?", steps: ["link"] } }, 1);
      s.ops[args.robot] = { seq: my, running: false };
    }, 300);
    return { ok: true, seq: my };
  },
};
const blue = { id: "blue", team: "blue" };
const press = setupPress(ops, blue, "ready");               // status runs, nothing asked yet
const red = kit.ask({ title: "Home RED", lines: ["On the stand?"], yes: "Home RED" });   // RED's question opens meanwhile
await press;                                                // BLUE's question was not asked: the press ends
assert.equal(dlg.open, true);
assert.equal(dlg.dataset.title, "Home RED", "RED's question must keep its target");
assert.deepEqual(runs, [["robot.status", "blue"]], "nothing ran for BLUE");
enter(doc.activeElement);
assert.equal(await red, true);
// BLUE's buttons are not stuck: a new press runs (its phase is fresh now, so it asks at once)
const again = setupPress(ops, blue, "ready");
await new Promise((r) => setTimeout(r, 10));
assert.equal(dlg.open, true);
assert.equal(dlg.dataset.title, "Ready BLUE");
dlg.find("no").click();
await again;
console.log("ok");

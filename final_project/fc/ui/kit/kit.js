// Pupper FC UI kit: the pieces every screen shares. No build step, no dependencies.
//   h()            build DOM declaratively (no innerHTML strings, no escaping bugs)
//   patch()        update a node's children only when its render key changed (cheap 10 Hz re-render); it morphs
//                  the DOM in place, so a button under the pointer survives a text change and its click lands
//   pulse()        restart a one-shot animation attribute (role flip, score pop)
//   createStore()  one /state poller; screens subscribe
//   createSlots(), stepGrid()   the guard for a button whose action changes by itself; a step on a grid of choices
//   createOps()    the operations, from GET /api/ops plus screen-local view actions. Buttons, the key bar and
//                  the keyboard all come from it; enabled/label/next-args come from /state avail[op], so a key
//                  can never do something different from its button or from `fc.ctl op`.
//   createToast(), ask()   one-line feedback, one-question dialog
//   press(), pressOf(), setRepaint()   Sending / Sent / Not sent on a pressed control
//   post()         POST JSON to the app. morph(), keyOf(), NAME(), cap(), clock(), closeDialog(): small helpers
// Needs: a page that loads it as an ES module once <body> exists (on import it adds an icon sprite and the one
// <dialog> to document.body) and that links tokens.css + ui.css. robots.js and feeds.js import it; pitch.js does not.
// The test bench (index.html, /ops) does not use the kit.
// Talks to the app: GET /state?lite=1 about 10 times a second (createStore), GET /api/ops once (createOps), POST
// /api/op {op, args} for every operation (createOps run). State kept in this module: the one open question (dlg),
// the press feedback (presses), the page's repaint and toast hooks. Everything else is read from /state.
"use strict";
// tags h() makes in the SVG namespace (an <svg> made with createElement does not draw)
const SVG = new Set(["svg", "path", "circle", "use", "rect", "line", "polyline"]);
// Handlers live on the element (el.__on) behind one shared listener, so patch() can hand a kept element the newest
// render's handlers (no stale closures) without re-adding listeners.
function dispatch(e) { const f = this.__on && this.__on[e.type]; if (f) return f.call(this, e); }
// h(tag, props, ...kids) -> element. props: on<event> = handler (kept in el.__on), style = object or string, true = an
// empty attribute, null / false = left out. kids: nodes or text; nested arrays are flattened, null / false skipped.
export function h(tag, props, ...kids) {
  const el = SVG.has(tag) ? document.createElementNS("http://www.w3.org/2000/svg", tag) : document.createElement(tag);
  for (const [k, v] of Object.entries(props || {})) {
    if (v == null || v === false) continue;
    if (k.startsWith("on")) { (el.__on || (el.__on = {}))[k.slice(2)] = v; el.addEventListener(k.slice(2), dispatch); }
    else if (k === "style" && typeof v === "object") Object.assign(el.style, v);
    else el.setAttribute(k, v === true ? "" : v);
  }
  for (const c of kids.flat(Infinity)) if (c != null && c !== false) el.append(c.nodeType ? c : document.createTextNode(String(c)));
  return el;
}
// patch(el, key, render): re-render el's children only when key differs from the last one; returns whether it did.
// key: any string that changes with the content (pages pass keyOf(nodes) or a few state fields); render() -> node(s).
export function patch(el, key, render) {
  if (el.__key === key) return false;
  el.__key = key; morph(el, [render()].flat(Infinity).filter((n) => n != null && n !== false)); return true;
}
// Make el's children look like `kids` (fresh nodes from h()), keeping each existing node that matches (same tag and
// class, in order; an inserted or removed sibling does not disturb the others): text and attributes are updated,
// handlers swapped. Replacing the nodes instead (Nov 30) dropped clicks: the cards re-rendered up to 10x a second
// (camera fps, "last check N s ago", op progress), and a press whose mousedown and mouseup straddle a re-render hits
// a removed button, so the browser sends no click.
// data-k names WHAT a control does ("estop", "down-keep"...): two buttons with the same tag and class but different
// data-k never share a node, so a press straddling a re-render can never land on a different action (review of
// cba8d70: the card's bottom-row buttons, all class "btn", matched by position and "E-stop BLUE" became "Lie down").
const sameKind = (o, n) => o.nodeType === n.nodeType && o.nodeName === n.nodeName
  && (o.nodeType !== 1 || (o.getAttribute("class") === n.getAttribute("class") && o.getAttribute("data-k") === n.getAttribute("data-k")));
export function morph(el, kids) {
  const old = [...el.childNodes];
  let j = 0;
  for (let n of kids) {
    if (!n.nodeType) n = document.createTextNode(String(n));
    let k = j;
    while (k < old.length && !sameKind(old[k], n)) k++;
    if (k === old.length) { el.insertBefore(n, old[j] || null); continue; }   // new node: goes before the rest
    while (j < k) old[j++].remove();                                           // dropped siblings
    const o = old[j++];
    if (o.nodeType === 3) { if (o.nodeValue !== n.nodeValue) o.nodeValue = n.nodeValue; continue; }
    if (o.nodeType !== 1) { el.replaceChild(n, o); continue; }
    for (const a of [...o.attributes]) if (!n.hasAttribute(a.name)) o.removeAttribute(a.name);
    for (const a of n.attributes) if (o.getAttribute(a.name) !== a.value) o.setAttribute(a.name, a.value);
    o.__on = n.__on;
    for (const t in n.__on || {}) o.addEventListener(t, dispatch);   // the same function: added once
    morph(o, [...n.childNodes]);
  }
  while (j < old.length) old[j++].remove();
}

// pulse: remove the attribute, force a reflow (offsetWidth), set it again: the CSS animation keyed on it restarts.
// keyOf: a render key for patch(): the nodes' HTML. Handlers are not part of it, so with an unchanged key the old
// nodes keep their old handlers (and whatever state those closed over).
// NAME: a robot id as shown (BLUE). cap: first letter upper case. clock: seconds -> m:ss, rounded up, never below 0:00.
export function pulse(el, attr) { if (!el) return; el.removeAttribute(attr); void el.offsetWidth; el.setAttribute(attr, ""); }
export const keyOf = (nodes) => [nodes].flat(Infinity).filter(Boolean).map((n) => n.outerHTML || String(n)).join("");
export const NAME = (id) => String(id ?? "").toUpperCase();
export const cap = (t) => { t = String(t || ""); return t.charAt(0).toUpperCase() + t.slice(1); };
export const clock = (s) => { s = Math.max(0, Math.ceil(s)); return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`; };

// icon(name): an <svg><use> of one symbol in the sprite below, which goes to the top of <body> once, on import.
// No current page calls icon(); the sprite is still injected.
export const icon = (name) => h("svg", { viewBox: "0 0 24 24", "aria-hidden": "true" }, h("use", { href: `#i-${name}` }));
const ICONS = `<svg width="0" height="0" style="position:absolute" aria-hidden="true"><defs>
  <symbol id="i-eye" viewBox="0 0 24 24"><path d="M2 12s3.6-7 10-7 10 7 10 7-3.6 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/></symbol>
  <symbol id="i-ball" viewBox="0 0 24 24"><circle cx="12" cy="12" r="9"/><path d="M12 7l4 3-1.5 5h-5L8 10z"/></symbol>
  <symbol id="i-target" viewBox="0 0 24 24"><circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="2"/><path d="M12 1v4M12 19v4M1 12h4M19 12h4"/></symbol>
  <symbol id="i-race" viewBox="0 0 24 24"><path d="M5 21V4M5 4h11l-2 4 2 4H5"/></symbol>
  <symbol id="i-batt" viewBox="0 0 24 24"><rect x="2" y="7" width="18" height="10" rx="2"/><path d="M22 11v2"/></symbol>
</defs></svg>`;
document.body.insertAdjacentHTML("afterbegin", ICONS);

// ---- store: one poller, many subscribers ----
// poke(): poll now (after an op, so its effect shows without waiting for the next tick; a poll in flight is followed
// by one more at once). stats: the last 50 polls' fetch and render times in ms (window.__fcStore.stats, for QA).
// No answer: a poll that fails (app quit, JSON that does not parse) or is not answered within timeoutMs (app hung: the
// fetch is aborted; without this a hung app looked alive, its clock still counting). `online` goes false at the SECOND
// such poll in a row, so one slow or dropped poll of a healthy app shows nothing. stop(): end the polling (tests).
// Subscribers are called as f(state, online) after EVERY poll, answered or not; state is then the last good one (null
// until the first answer). at(): performance.now() of the last answer (pages count clocks on from it between polls).
// Pace: the next poll starts 1000 / hz ms after this one ENDED (so a little under hz), 300 ms while offline, at once
// after a poke() that came during a poll. window.__fcStore: the page's store, for the console and QA.
const FAILS_OFFLINE = 2;
export function createStore(url = "/state?lite=1", hz = 10, timeoutMs = 2000) {
  const subs = new Set(), stats = [];
  let state = null, at = 0, online = true, fails = 0, timer = 0, inflight = false, again = false, stopped = false;
  const tick = async () => {
    clearTimeout(timer);
    if (stopped) return;
    if (inflight) { again = true; return; }
    inflight = true;
    const t0 = performance.now(), ac = new AbortController(), late = setTimeout(() => ac.abort(), timeoutMs);
    try { state = await (await fetch(url, { cache: "no-store", signal: ac.signal })).json(); at = performance.now(); fails = 0; online = true; }
    catch { online = ++fails < FAILS_OFFLINE; }
    clearTimeout(late);
    const t1 = performance.now();
    for (const f of subs) { try { f(state, online); } catch (e) { console.error("render", e); } }   // a render bug must not look like a dead app
    stats.push({ fetch: t1 - t0, render: performance.now() - t1 }); if (stats.length > 50) stats.shift();
    inflight = false;
    if (!stopped) timer = setTimeout(tick, again ? 0 : online ? 1000 / hz : 300);
    again = false;
  };
  tick();
  const api = { subscribe: (f) => (subs.add(f), () => subs.delete(f)), get: () => state, at: () => at, online: () => online,
                poke: () => { tick(); }, stop: () => { stopped = true; clearTimeout(timer); }, stats };
  if (typeof window !== "undefined") window.__fcStore = api;
  return api;
}

// ---- press feedback: a control says what happened to the press at once (owner Dec 2: "things feel slow") ----
// press(k, fn): the control named k shows "Sending…" the moment it is pressed, then "Sent" / "Not sent" from the
// reply of fn() (an op's {ok}) for a few seconds; a cancelled question or no reply clears it. pressOf(k) is what the
// render shows; setRepaint(f) is the page's render, called at once on every change (no wait for the next poll).
const presses = new Map();
let repaint = () => {};
export const setRepaint = (f) => { repaint = f; };
export const pressOf = (k) => { const p = presses.get(k); return p && (p.until == null || performance.now() < p.until) ? p : null; };
export async function press(k, fn, sent = "Sent") {
  presses.set(k, { text: "Sending…", level: "wait" }); repaint();
  let r;
  try { r = await fn(); } catch (e) { r = { ok: false, error: String(e) }; }
  if (!r || r.cancelled) presses.delete(k);
  else presses.set(k, { text: r.ok ? sent : "Not sent", level: r.ok ? "ok" : "bad", until: performance.now() + 2500 });
  repaint(); setTimeout(() => repaint(), 2600);
  return r;
}

// ---- a button whose action changes with the state (the operator screen's PAUSE / RESUME / GO NOW slot) ----
// Each action has its own data-k, so a press that straddles the change is dropped by the browser instead of landing
// on the other action (morph). take(slot) guards the click that lands just AFTER a change; it returns
//   "double"   a press was taken on this slot less than debounceMs ago (the second click of a double click lands on
//              the next action and would undo the first): ignore it
//   "changed"  the slot's action changed BY ITSELF (a fall paused the match, the countdown began) less than changedMs
//              ago, so the operator aimed at the old action: ignore it and say "press again"
//   null       take it. A slot that has been stable is never delayed, and the change the operator's own press causes
//              (PAUSE became RESUME) is not "by itself": only the debounce holds their next press.
// show(slot, k): every render says which action the slot shows. done(slot, ok): the taken press got its reply (its
// change lands with the next poll, within ownMs).
export function createSlots({ debounceMs = 700, changedMs = 500, ownMs = 1500, now = () => performance.now() } = {}) {
  const shown = new Map(), taken = new Map(), own = new Map();   // slot -> {k, at} / when / until when the next change is the operator's
  return {
    show(slot, k) {
      const was = shown.get(slot);
      if (was && was.k === k) return;
      const mine = now() < (own.get(slot) ?? -Infinity); own.delete(slot);
      shown.set(slot, { k, at: was && !mine ? now() : -Infinity });
    },
    take(slot) {
      const t = now(), s = shown.get(slot);
      if (t - (taken.get(slot) ?? -Infinity) < debounceMs) return "double";
      if (s && t - s.at < changedMs) return "changed";
      taken.set(slot, t); own.set(slot, Infinity);
      return null;
    },
    done(slot, ok = true) { if (own.get(slot) === Infinity) own.set(slot, ok ? now() + ownMs : -Infinity); },
  };
}
// One step on a grid of choices from v (on the grid or not): d < 0 the largest value below v, d > 0 the smallest above
// it; v itself at the ends.
export function stepGrid(grid, v, d) {
  const c = grid.filter((x) => d < 0 ? x < v : x > v);
  return c.length ? (d < 0 ? Math.max(...c) : Math.min(...c)) : v;
}

// POST JSON, return the reply's JSON (a 4xx reply too: the app answers a refusal with {ok: false, error}). No answer,
// or a reply that is not JSON: {ok: false, error: "app not reachable"}. No timeout: a hung app leaves it pending.
export function post(path, body) {
  return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) })
    .then((r) => r.json()).catch(() => ({ ok: false, error: "app not reachable" }));
}

// ---- toast and dialog ----
let askNote = null;              // the page's toast: says why a second question was not asked
// createToast() -> toast(text, level): one line at the bottom for 2.4 s (level "bad": red, 6 s); a new text replaces
// the old one. Each call makes its own element; the first toast made is also the one ask() uses (askNote).
export function createToast() {
  const el = h("div", { class: "toast", role: "status" }); document.body.append(el);
  let t = 0;
  const f = (text, level) => { el.textContent = text; el.dataset.show = ""; if (level) el.dataset.level = level; else delete el.dataset.level;
    clearTimeout(t); t = setTimeout(() => delete el.dataset.show, level === "bad" ? 6000 : 2400); };   // a refusal's reason stays readable
  askNote = askNote || f;
  return f;
}
// The one <dialog> every question uses, made on import. showModal() shows it over the page, which goes inert.
const dlg = h("dialog", { class: "dialog" }); document.body.append(dlg);
dlg.addEventListener("cancel", (e) => e.preventDefault());       // Esc is E-stop, never "close dialog"
export function closeDialog() { if (dlg.open) dlg.close("no"); }
// showModal makes the rest of the page inert: the page's STOP ALL / E-STOP ALL pair (.stopall) moves into the open
// question (same buttons, same click handler, pinned top right by ui.css) and back to its place when it closes.
// stopsMark: a comment node that keeps the pair's place in the page while the pair is inside the dialog.
let stopsMark = null;
function stopsIn() {
  const st = document.querySelector(".stopall");
  if (st && !stopsMark) { stopsMark = document.createComment("stopall"); st.replaceWith(stopsMark); }
  return st;
}
function stopsBack() {
  const st = dlg.querySelector(".stopall");
  if (stopsMark && st) { stopsMark.replaceWith(st); stopsMark = null; }
}
dlg.addEventListener("close", () => { if (!dlg.open) stopsBack(); });
// One question, one dialog: the primary (yes) button has the focus and Enter presses the focused button (yes; Tab to
// Cancel and Enter says no); Cancel or Esc (which is also E-STOP) says no. A held Enter (key repeat) never confirms:
// the press that opened it cannot answer it.
// One question AT A TIME: while a question is open a second one is not asked (answered "no", with a toast). Replacing
// the open one in place (Nov 30 re-check) made Enter confirm the NEW question while the operator read the old one, and
// the old question's promise never settled, so its robot's buttons stayed busy for good.
// choices [{label, value, team}] in place of yes: one button per answer (the first has the focus), resolves to its value.
// focus "no": Cancel has the focus instead (a question where Enter on the first answer could do harm: "Which robot fell?").
export function ask({ title, lines, yes, team, choices, focus }) {
  if (dlg.open) {
    if (askNote) askNote(`Not asked "${title}": answer "${dlg.dataset.title || "the open question"}" first, then press again`, "bad");
    return Promise.resolve(false);
  }
  return new Promise((res) => {
    if (team) dlg.dataset.team = team; else delete dlg.dataset.team;
    dlg.dataset.title = title;
    const done = (v) => { stopsBack(); if (dlg.open) dlg.close(); res(v); };
    dlg.onclose = () => { if (!dlg.open) res(false); };   // "close" fires as a later task: by then a newer question may be open
    const opts = choices || [{ label: yes, value: true }];
    const gos = opts.map((c, i) => h("button", { class: "btn", type: "button", "data-tone": "go", "data-k": i ? `yes${i}` : "yes",
      "data-team": c.team || null, onclick: () => done(c.value) }, c.label));
    // Enter is answered here and its default (the browser's click on the focused button) is cancelled, so a repeat can
    // be dropped. Focus on an answer or on Cancel: that one; focus anywhere else in the dialog: the first answer.
    dlg.onkeydown = (e) => {
      if (e.key !== "Enter") return;
      e.preventDefault(); e.stopPropagation();
      if (e.repeat) return;
      const i = gos.indexOf(e.target);
      done(i >= 0 ? opts[i].value : e.target && e.target.getAttribute && e.target.getAttribute("data-k") === "no" ? false : opts[0].value);
    };
    const no = h("button", { class: "btn", type: "button", "data-k": "no", onclick: () => done(false) }, "Cancel");
    dlg.replaceChildren(h("h3", null, title), h("ul", null, lines.map((l) => h("li", null, l))), h("div", { class: "acts" }, no, ...gos),
      ...[stopsIn()].filter(Boolean));
    dlg.showModal();
    (focus === "no" ? no : gos[0]).focus();
  });
}

// ---- operations ----
// Remote ops come from GET /api/ops. Local ops ({name, label, key, run, avail}) are view actions of one screen
// (switch camera, open a drawer); they never touch a robot. Several ops may share a key when their availability
// is mutually exclusive (the server guarantees this for P); the key runs whichever is enabled.
// Returns {manifest, store, toast, get, local, avail, forKey, run, bindKeys, prompt}. Rejects if /api/ops does not
// answer (a page that awaits it then renders nothing; its inline stop keys still work).
export async function createOps(store, toast) {
  const m = await (await fetch("/api/ops")).json();
  const ops = new Map(m.ops.map((o) => [o.name, o])), local = new Map(), byKey = new Map();
  for (const o of m.ops) if (o.key) byKey.set(o.key, [...(byKey.get(o.key) || []), o.name]);
  const api = {
    manifest: m, store, toast,
    get: (name) => ops.get(name) || local.get(name),
    local(o) { local.set(o.name, o); if (o.key) byKey.set(o.key, [...(byKey.get(o.key) || []), o.name]); return api; },
    // {enabled, reason?, label?, state?, args?} for an op now. Remote: /state avail[name], computed by ops.py; before the
    // first /state: disabled; a name the state does not list: enabled. Local: its own avail(state), enabled unless it
    // gives a reason.
    avail(name) {
      const s = store.get(), lo = local.get(name);
      if (lo) { const a = lo.avail ? lo.avail(s) : {}; return { enabled: !a.reason, ...a }; }
      if (!s) return { enabled: false, reason: "app not reachable" };
      return (s.avail || {})[name] || { enabled: true };
    },
    // which op a key runs now: the enabled one, else the first (so its reason can be shown)
    forKey(key) { const names = byKey.get(key) || []; return names.find((n) => api.avail(n).enabled) || names[0]; },
    // run(name, args, opts) -> the app's reply (a screen-local op: what its own run returns; no question, no POST).
    // Not available: a toast with the reason, {ok: false}, nothing sent. An op with a question (the manifest's ask, or
    // opts.ask) is asked first unless opts.confirmed: No -> {ok: false, cancelled: true}; Yes adds confirm: true. The
    // server's next args (avail args) go under the caller's. Then a toast: the refusal, or opts.done (a text, or a
    // function of the reply; opts.level its colour), and any warnings. opts.label: the name in the question. An
    // unknown name returns undefined.
    async run(name, args = {}, opts = {}) {
      const lo = local.get(name);
      if (lo) {                 // a screen-local op runs only while available (an arrow key moved a goal while not
        const a = api.avail(name);   // editing: Dec 2 check), and says why not otherwise
        if (!a.enabled) { toast(a.reason || `${lo.label} is not available now`, "bad"); return { ok: false }; }
        return lo.run(store.get(), args);
      }
      const o = ops.get(name), a = api.avail(name);
      if (!o) return;
      if (!a.enabled) { toast(a.reason || `${o.label} is not available now`, "bad"); return { ok: false }; }
      if ((o.ask || opts.ask) && !opts.confirmed) {           // opts.ask: a more specific question from the caller
        const who = args.robot ? ` ${NAME(args.robot)}` : "", label = opts.label || a.label || o.label;
        if (!await ask({ title: `${label}${who}`, lines: (opts.ask || o.ask).split(/(?<=[.?:])\s+/), yes: `${label}${who}`,
                         team: (store.get().robots.find((r) => r.id === args.robot) || {}).team })) return { ok: false, cancelled: true };
        args = { ...args, confirm: true };
      }
      const r = await post("/api/op", { op: name, args: { ...(a.args || {}), ...args } });
      if (store.poke) store.poke();                         // show its effect now, not at the next poll
      if (!r.ok) toast(r.error || "refused", "bad");
      else if (opts.done) toast(typeof opts.done === "function" ? opts.done(r) : opts.done, opts.level);
      if (r.warnings) toast(r.warnings.join("; "), "bad");
      return r;
    },
    // keyboard: capture phase, so Space and Esc win over every focused control and any open dialog. Every key is a
    // shortcut for a button on the same page (tests/test_ui_buttons.py checks it).
    // extra: {shift: {op: args}, opts: {op: run opts}, skipGroups: [server op groups this page binds no key for]}
    // A page whose inline safety block (FC_SAFETY_KEYS) ran first owns Space/Esc (fixed endpoints, no manifest needed); here they
    // only get their feedback toast.
    bindKeys(extra = {}) {
      if (window.FC_SAFETY_KEYS) window.FC_SAFETY_KEYS.done = (k, r) => {
        const o = extra.opts && extra.opts[k === "Space" ? "stop" : "estop"];
        if (!r || !r.ok) toast((r && r.error) || "NOT SENT: no answer from the app. If it quit, the robots zero their speed within 0.25 s (legs stay on)", "bad");
        else if (o && o.done) toast(o.done, o.level);
      };
      // a key's name as the manifest spells it: Space, Esc, Tab, Enter, ArrowLeft..., or the character upper-cased
      const name = (e) => e.code === "Space" ? "Space" : e.key === "Escape" ? "Esc" : e.key === "Tab" ? "Tab"
        : e.key === "Enter" ? "Enter" : e.key.startsWith("Arrow") ? e.key : e.key.length === 1 ? e.key.toUpperCase() : null;
      const skip = new Set(extra.skipGroups || []);
      document.addEventListener("keydown", (e) => {
        const k = name(e); if (!k) return;
        const safety = k === "Space" || k === "Esc";
        if (safety && window.FC_SAFETY_KEYS) return;                       // already sent by the inline safety block
        if (!safety && e.target && e.target.tagName === "INPUT") return;   // typing in a field (ball radius): its keys
        if (!safety && (e.metaKey || e.ctrlKey || e.altKey || e.repeat || dlg.open)) return;   // a dialog owns its keys
        let op = api.forKey(k);
        if (op && ops.has(op) && skip.has(ops.get(op).group)) op = null;
        // Enter confirms only inside a dialog (above): with no Enter op on this screen it must not re-press whatever
        // button kept the focus after a click (a second Home / Ready / Lie down)
        if (!op) { if (k === "Enter") e.preventDefault(); return; }
        e.preventDefault(); e.stopPropagation();
        if (k === "Esc") closeDialog();
        api.run(op, e.shiftKey && extra.shift && extra.shift[op] ? extra.shift[op] : {}, extra.opts && extra.opts[op]);
      }, true);
      // a browser clicks the focused button when Space is released: never here, Space is STOP
      document.addEventListener("keyup", (e) => { if (e.code === "Space") e.preventDefault(); }, true);
    },
    // a button for the op a key runs: label, enabled state and why-not come from the registry every refresh; the key
    // shows small on it (it stays a shortcut). opt: {args: fixed args, label: fixed label, cap: key cap text}
    // No current page calls prompt() (the operator screen shows no key cap but Space / Esc). el.refresh() is the
    // caller's to call on every render.
    prompt(key, extra, opt = {}) {
      const lbl = h("span", { class: "lbl" }), el = h("button", { class: "prompt", type: "button", "data-key": key,
        onclick: (e) => { e.currentTarget.blur(); const op = api.forKey(key); if (op) api.run(op, opt.args || {}); } },
        lbl, extra || null, h("span", { class: "key" }, opt.cap || key));
      el.refresh = () => {
        const op = api.forKey(key), o = op && api.get(op), a = op ? api.avail(op) : { enabled: false };
        if (!o) return;
        const text = opt.label || a.label || o.label; if (lbl.textContent !== text) lbl.textContent = text;
        el.setAttribute("aria-disabled", String(!a.enabled));
        if (a.state) el.dataset.state = a.state; else delete el.dataset.state;
        el.title = a.enabled ? o.doc || "" : a.reason || "";
      };
      return el;
    },
  };
  return api;
}

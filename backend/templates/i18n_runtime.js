/* Page translator (Preferences > Language). The page is written in English;
 * this swaps its text for the chosen language from a dictionary
 * (backend/i18n/<code>.json, served by /api/i18n/<code> and inlined at load):
 * text nodes, title / placeholder / aria-label attributes, confirm / alert /
 * prompt messages, the tab title and the few canvas labels that go through
 * I18N.t(). A MutationObserver translates whatever the page writes later
 * (status lines, Properties, menus). Not translated: the console's log lines
 * (#consoleLog), names people give things (object / path labels, the file
 * title: the page reads them back as names), the 3D view's own panels (a
 * separate page), and dictionary "skip" entries. Lookup, in order: the whole
 * string; the string with its numbers as {n}; templates with {s} (any text,
 * translated again); else its parts around " · ", line breaks and ": ".
 * Strings found nowhere are kept in I18N.missing for the next translation pass.
 * I18N.restore() puts the English back (switching to English needs no reload).
 */
(function () {
  const ATTRS = ["title", "placeholder", "aria-label"];
  const SKIP = "script, style, #consoleLog, #docTitle, [data-no-i18n], [contenteditable='true']";
  // Built-in rows that can't be renamed: translated even though they sit in the name labels.
  const BUILTIN_NAMES = new Set(["Sim Arm Cursor", "Real Arm Cursor", "Robot Not Connected",
    "Sim Gimbal Cursor", "Real Gimbal Cursor", "Real Gimbal Cursor (not reading)", "Primary target"]);
  const NUM = /(?<![\d.])-?\d+(?:\.\d+)?/g;   // "1-2" is two numbers, "-2" alone a negative one
  const NUM_SLOT = "\u0001";
  const I18N = (window.I18N = { lang: "en", missing: new Set(), active: false });
  let exact = new Map(), numeric = new Map(), patterns = [], skip = new Set();
  const textRec = new WeakMap();   // text node -> { en, shown }
  const attrRec = new WeakMap();   // element -> { attr: { en, shown } }
  const touched = new Set();       // nodes / elements changed, for restore()

  const norm = (s) => String(s).replace(/\s+/g, " ").trim();
  const esc = (s) => s.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");

  function load(dict) {
    exact = new Map(); numeric = new Map(); patterns = [];
    const ex = (dict && dict.exact) || {};
    Object.keys(ex).forEach((k) => {
      const key = norm(k), v = ex[k];
      if (key.includes("{s}")) {
        const kinds = [];
        const re = esc(key).replace(/\\\{([ns])\\\}/g, (m, kind) => {
          kinds.push(kind);
          return kind === "n" ? "(-?\\d+(?:\\.\\d+)?)" : "(.+?)";
        });
        patterns.push({ re: new RegExp("^" + re + "$"), kinds: kinds, v: v, len: key.length });
      } else if (key.includes("{n}")) {
        // Numbers written in the key ("J4 / J5") are fixed; only {n} slots carry the text's numbers.
        const kinds = [];
        const nk = key.replace(new RegExp("\\{n\\}|" + NUM.source, "g"), (m) => { kinds.push(m === "{n}" ? "p" : "l"); return NUM_SLOT; });
        numeric.set(nk, { v: v, kinds: kinds });
      }
      else exact.set(key, v);
    });
    patterns.sort((a, b) => b.len - a.len);   // the most specific template first
    skip = new Set(((dict && dict.skip) || []).map(norm));
  }

  // Values use {n} / {s} in order, or {n2} / {s1} for the k-th of that kind.
  function fill(v, nums, texts) {
    let ni = 0, si = 0;
    return v.replace(/\{([ns])(\d*)\}/g, (m, kind, idx) => {
      const list = kind === "n" ? nums : texts;
      const i = idx ? Number(idx) - 1 : (kind === "n" ? ni++ : si++);
      return list[i] != null ? list[i] : m;
    });
  }

  function tr(raw, depth) {
    const t = norm(raw);
    if (!t || !/[A-Za-z]{2}/.test(t)) return null;
    if (t.startsWith("↳ ")) {           // a child row's name: the arrow stays
      const rest = tr(t.slice(2), depth + 1);
      return rest == null ? null : "↳ " + rest;
    }
    if (skip.has(t)) return null;
    let v = exact.get(t);
    if (v != null) return v;
    const nums = t.match(NUM);
    if (nums) {
      const hit = numeric.get(t.replace(NUM, NUM_SLOT));
      if (hit) return fill(hit.v, nums.filter((_, i) => hit.kinds[i] === "p"), []);
    }
    for (const p of patterns) {
      const m = p.re.exec(t);
      if (!m) continue;
      const ns = [], ss = [];
      p.kinds.forEach((kind, i) => {
        const g = m[i + 1];
        if (kind === "n") ns.push(g);
        else ss.push(depth < 3 ? (tr(g, depth + 1) || g) : g);
      });
      return fill(p.v, ns, ss);
    }
    if (depth < 3) {
      // Several sentences in one string: each on its own (". " is kept with its sentence).
      if (/[.!?] [A-Z]/.test(t)) {
        const parts = t.split(/(?<=[.!?]) (?=[A-Z])/);
        const out = parts.map((x) => tr(x, depth + 1));
        if (out.some((x) => x != null)) return out.map((x, i) => (x == null ? parts[i] : x)).join(out.every((x) => x != null) ? "" : " ");
      }
      for (const sep of [" · ", "\n", ": "]) {
        if (!t.includes(sep)) continue;
        const parts = t.split(sep);
        const out = parts.map((x) => tr(x, depth + 1) || x);
        if (out.some((x, i) => x !== parts[i])) return out.join(sep === ": " ? "：" : sep);
      }
    }
    if (I18N.missing.size < 2000) I18N.missing.add(t);
    return null;
  }

  function skipped(el) {
    if (!el || !el.closest) return true;
    if (el.closest(SKIP)) return true;
    const lab = el.closest(".hier-label");
    return !!(lab && !BUILTIN_NAMES.has(norm(lab.textContent).replace(/^↳\s*/, "")));
  }

  function doText(n) {
    const cur = n.nodeValue;
    if (!cur || !/[A-Za-z]/.test(cur)) return;
    const rec = textRec.get(n);
    if (rec && cur === rec.shown) return;          // ours
    if (skipped(n.parentElement)) return;
    const out = tr(cur, 0);
    if (out == null) { textRec.delete(n); return; }
    const lead = cur.match(/^\s*/)[0], trail = cur.match(/\s*$/)[0];
    const shown = lead + out + trail;
    textRec.set(n, { en: cur, shown: shown });
    touched.add(n);
    if (shown !== cur) n.nodeValue = shown;
  }

  function doAttrs(el) {
    if (skipped(el)) return;
    let rec = attrRec.get(el);
    ATTRS.forEach((a) => {
      const cur = el.getAttribute(a);
      if (!cur || !/[A-Za-z]/.test(cur)) return;
      if (rec && rec[a] && rec[a].shown === cur) return;
      const out = tr(cur, 0);
      if (out == null) return;
      if (!rec) { rec = {}; attrRec.set(el, rec); }
      rec[a] = { en: cur, shown: out };
      touched.add(el);
      el.setAttribute(a, out);
    });
  }

  function walk(root) {
    if (!root) return;
    if (root.nodeType === 3) { doText(root); return; }
    if (root.nodeType !== 1) return;
    if (root.matches && root.matches(SKIP)) return;
    doAttrs(root);
    const tw = document.createTreeWalker(root, NodeFilter.SHOW_TEXT | NodeFilter.SHOW_ELEMENT);
    let n;
    while ((n = tw.nextNode())) {
      if (n.nodeType === 3) doText(n);
      else doAttrs(n);
    }
  }

  let observer = null;
  function observe() {
    if (observer) return;
    observer = new MutationObserver((list) => {
      if (!I18N.active) return;
      for (const m of list) {
        if (m.type === "characterData") doText(m.target);
        else if (m.type === "attributes") doAttrs(m.target);
        else m.addedNodes.forEach(walk);
      }
    });
    observer.observe(document.body, { subtree: true, childList: true, characterData: true,
      attributes: true, attributeFilter: ATTRS });
  }

  let baseTitle = null;
  function doTitle() {
    if (baseTitle == null) baseTitle = document.title;
    const out = tr(baseTitle, 0);
    if (out) document.title = out;
  }

  const nativeConfirm = window.confirm.bind(window);
  const nativeAlert = window.alert.bind(window);
  const nativePrompt = window.prompt.bind(window);
  window.confirm = (msg) => nativeConfirm(I18N.t(msg));
  window.alert = (msg) => nativeAlert(I18N.t(msg));
  window.prompt = (msg, def) => nativePrompt(I18N.t(msg), def);

  /** The translation of one string (English when there is none or the page is English). */
  I18N.t = (s) => {
    if (!I18N.active || s == null) return s;
    const out = tr(String(s), 0);
    return out == null ? s : out;
  };
  /** Switch the page to `code` with its dictionary (English: reload, so every text is the page's own). */
  I18N.apply = (code, dict) => {
    if (I18N.active) I18N.restore();
    if (!code || code === "en") return;
    load(dict || {});
    I18N.lang = code;
    I18N.active = true;
    document.documentElement.lang = code;
    walk(document.body);
    doTitle();
    observe();
  };
  /** Put the page's English back (what it showed before each translation). */
  I18N.restore = () => {
    I18N.active = false;
    touched.forEach((n) => {
      if (n.nodeType === 3) {
        const rec = textRec.get(n);
        if (rec && n.nodeValue === rec.shown) n.nodeValue = rec.en;
        textRec.delete(n);
      } else {
        const rec = attrRec.get(n) || {};
        Object.keys(rec).forEach((a) => { if (n.getAttribute(a) === rec[a].shown) n.setAttribute(a, rec[a].en); });
        attrRec.delete(n);
      }
    });
    touched.clear();
    if (baseTitle != null) document.title = baseTitle;
    I18N.lang = "en";
    document.documentElement.lang = "en";
  };
  /** Text of the page that had no translation (for the next translation pass). */
  I18N.untranslated = () => Array.from(I18N.missing).sort();

  const boot = () => { if (window.UI_LANG && window.UI_LANG !== "en" && window.UI_DICT) I18N.apply(window.UI_LANG, window.UI_DICT); };
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", boot);
  else boot();
})();

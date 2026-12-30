/* The blocks of the phone's Program page (app.html; PhoneHost.Page puts this in): their sizes and shapes as the PC's window draws them
   (ProgramCanvas.Layout.cs), a little larger for a finger, and what a finger does to a program. What blocks there are comes from the PC (/api/phone/blocks). */
const PB = (() => {
  const FS = 16, RH = 31, GAP = 7, IND = 16, FOOT = 14, MOUTH = 32, NX = 16, PH = 26, FACE = '"Sofia Sans Semi Condensed","Noto Sans SC",sans-serif', SCALE = 1.36;   // SCALE: a place on the PC's workspace to one here
  const HINT = { cam: 'camera', look: 'cursor / gimbal', aimat: 'target', path: 'saved path', point: 'pose / joints' }, LIT = { num: 1, any: 1, onoff: 1, text: 1, speed: 1, arg: 1 }, TEXTY = { text: 1, arg: 1 }, NAMED = { saved: 1, obj: 1, path: 1 }, ARM = { sim_pose: 1, real_pose: 1 };
  const SP = {}, groups = [], look = { results: {}, kept: {}, names: {} };   // look: what the PC works out about the blocks: result lines, stored poses, names of its things
  const cx = document.createElement('canvas').getContext('2d'), widths = new Map();
  function tw(s, z = FS, w = 600) { const k = z + '|' + w + '|' + s; let v = widths.get(k); if (v === undefined) { if (widths.size > 4000) widths.clear(); cx.font = `${w} ${z}px ${FACE}`; widths.set(k, v = cx.measureText(s).width); } return v; }
  function load(r) { for (const b of r.blocks) SP[b.type] = b; groups.push(...r.groups); }
  const stk = b => SP[b.type].out === 'stmt' || SP[b.type].out === 'hat', ends = t => t === 'stop' || t === 'extend', copy = x => JSON.parse(JSON.stringify(x));
  let seq = 0; const nid = () => 'p' + Date.now().toString(36) + (++seq).toString(36) + Math.floor(Math.random() * 1296).toString(36);
  const padX = o => ({ bool: 18, joints: 18, path: 16, speed: 15, num: 13, var: 13, none: 13 })[o] || 12;
  const short = v => String(Math.round(v * 1e4) / 1e4), cut_ = (s, max) => { s = String(s ?? '').replace(/\n/g, ' '); if (tw(s) <= max) return s; while (s.length > 1 && tw(s + '…') > max) s = s.slice(0, -1); return s + '…'; };
  const argN = b => { let n = 0; while (b.in['a' + n]) n++; return Math.max(1, n); };
  /** The rows of a block: its type's, and an input for every point of a spline or argument of a Python function. */
  function rowsOf(b) {
    const s = SP[b.type]; if (!s.grows) return s.rows; const n = argN(b), slot = i => ({ kind: 'slot', key: 'a' + i, accepts: s.grows });
    if (s.grows === 'point') return [...s.rows, ...Array.from({ length: n }, (_, i) => [{ kind: 'text', text: '' + (i + 1) }, slot(i)])];
    const r = [...s.rows[0]]; for (let i = 0; i < n; i++) { if (i) r.push({ kind: 'text', text: ',' }); r.push(slot(i)); } r.push({ kind: 'text', text: ')' }); return [r];
  }
  const slotsOf = b => rowsOf(b).flat().filter(i => i.kind === 'slot');
  /** Filled inputs move together and one blank follows them (ProgBlocks.FixArgs). */
  function fixArgs(b) { const g = SP[b.type].grows; if (!g) return; const full = []; for (let i = 0, n = argN(b); i < n; i++) { const s = b.in['a' + i]; if (s && (s.b || String(s.v ?? '').trim() !== '')) full.push(s); delete b.in['a' + i]; } full.push(g === 'arg' ? { v: '' } : {}); full.forEach((s, i) => b.in['a' + i] = s); }
  function make(type) {
    const s = SP[type], b = { id: nid(), type, in: {} };
    for (const it of s.rows.flat()) { if (it.kind === 'slot') b.in[it.key] = LIT[it.accepts] ? { v: TEXTY[it.accepts] ? '' : it.def || 0 } : {}; else if (it.kind === 'menu') b[it.key] = it.options[0]; else if (it.kind === 'units') b.units = 'deg'; else if (it.kind === 'file') b[it.key] = ''; else if (it.kind === 'name') b[it.key] = it.variable ? 'i' : type === 'define' || type === 'call' ? 'my block' : ''; }
    if (s.grows) fixArgs(b); for (const k of s.bodies) b[k] = [];
    if (type === 'for') { const c = make('cmp'); c.op = '<'; c.in.a.b = make('var'); c.in.b.v = 5; b.in.c.b = c; } return b;
  }
  const litText = (it, b) => { const v = b.in[it.key]?.v; return TEXTY[it.accepts] ? String(v ?? '') : short(+(v ?? it.def ?? 0)); };
  const nameOf = (b, it) => b.type === 'obj' ? T(look.names[String(b.ref || '').split('#')[0]] || b.label || '?') : NAMED[b.type] ? look.names[b.ref] || b.label || '?' : b[it.key] || '';
  const KEYS = ['x', 'y', 'z', 'rx', 'ry', 'rz'], keptText = (b, k) => { const v = look.kept[b.id], i = KEYS.indexOf(k); if (!v || !b.q) return '–'; const deg = i > 2 && b.units !== 'rad'; return String(+(v[i] * (deg ? 180 / Math.PI : 1)).toFixed(deg ? 2 : 4) + 0); };

  function measure(b) {
    const s = SP[b.type], n = { b, s, x: 0, y: 0, ps: [], ms: [] }, pad = padX(s.out), rows = rowsOf(b), heads = rows.length - Math.max(0, s.bodies.length - 1); let y = s.out === 'hat' && b.type !== 'ext' ? 15 : stk(b) ? 7 : 4, w = 0;
    const row = (r, y) => {
      let x = pad, h = RH; const a = n.ps.length;
      for (const it of r) {
        const p = { it, x, h: PH, w: 0, t: '' }, k = it.kind;
        if (k === 'text') { p.t = T(it.text); p.w = tw(p.t); } else if (k === 'menu') { p.t = T(b[it.key]); p.w = tw(p.t) + 28; } else if (k === 'name') { p.t = cut_(nameOf(b, it), 340); p.w = NAMED[b.type] ? tw(p.t) : Math.max(b.type === 'comment' ? 76 : 32, tw(p.t || T(it.text)) + (it.variable ? 30 : 16)); }
        else if (k === 'file') { p.t = b[it.key] ? cut_(b[it.key].replace(/\\/g, '/').split('/').pop(), 240) : ''; p.w = tw(p.t || T(it.text)) + 38; } else if (k === 'units') p.w = 88; else if (k === 'here') p.w = 26; else if (k === 'show') { p.t = keptText(b, it.key); p.w = Math.max(38, tw(p.t) + 14); }
        else { const c = b.in[it.key]?.b; if (c) { p.c = measure(c); p.w = p.c.w; p.h = p.c.h; } else if (LIT[it.accepts]) { p.t = cut_(litText(it, b), 300); p.w = Math.max(it.accepts === 'text' ? 66 : 38, tw(p.t) + 20); } else p.w = HINT[it.accepts] ? tw(T(HINT[it.accepts]), 14) + 22 : it.accepts === 'bool' ? 48 : 66; }
        h = Math.max(h, p.h + 5); x += p.w + GAP; n.ps.push(p);
      }
      for (let i = a; i < n.ps.length; i++) n.ps[i].y = y + (h - n.ps[i].h) / 2; w = Math.max(w, x - GAP + pad); return h;
    };
    for (let i = 0; i < heads; i++) y += row(rows[i], y);
    const un = n.ps.find(p => p.it.kind === 'units'); if (un) un.x = w - pad - un.w + 4;
    const r = look.results[b.id]; if (r) { n.res = T(r.text).split('\n').map((l, i) => (i || r.err || !/^(joint_pose|offset|pose_joints|offset_joints)$/.test(b.type) || l[0] === '⚠' ? '' : '= ') + l); n.err = r.err; n.ry = y + 1; n.rh = n.res.length * 17 + 6; y += n.rh + 3; w = Math.max(w, ...n.res.map(l => tw(l, 14, 500) + 2 * pad + 6)); }
    y += stk(b) ? 6 : 4; if (stk(b)) w = Math.max(w, 90);
    s.bodies.forEach((key, k) => { const m = { key, x: IND, y, ns: [] }; let my = y; b[key].forEach(c => { const q = measure(c); q.x = IND; q.y = my; my += q.h; m.ns.push(q); }); m.h = Math.max(MOUTH, my - y); y += m.h; if (k < s.bodies.length - 1) y += row(rows[heads + k], y); else y += FOOT; n.ms.push(m); });
    n.w = Math.ceil(w); n.h = Math.ceil(y); return n;
  }
  function place(n, x, y) { n.x = x; n.y = y; if (n.res) n.ry += y; for (const p of n.ps) { p.x += x; p.y += y; if (p.c) { p.c.up = n; p.c.slot = p.it; place(p.c, p.x, p.y); } } for (const m of n.ms) { m.x += x; m.y += y; for (const c of m.ns) place(c, c.x + x, c.y + y); } return n; }
  const chain = (bs, x, y) => bs.map(b => { const n = place(measure(b), x, y); y += n.h; return n; });
  const kids = n => [...n.ps.filter(p => p.c).map(p => p.c), ...n.ms.flatMap(m => m.ns)], walk = (ns, f) => { for (const n of ns) { f(n); walk(kids(n), f); } };
  const layout = doc => doc.stacks.flatMap((s, i) => chain(s.blocks, s.x, s.y).map(n => (n.st = i, n)));

  // ---- shapes and drawing
  const poly = a => 'M' + a.map(q => q.map(v => +v.toFixed(1)).join(' ')).join('L') + 'z', rr = (x, y, w, h, r) => `M${x + r} ${y}h${w - 2 * r}a${r} ${r} 0 0 1 ${r} ${r}v${h - 2 * r}a${r} ${r} 0 0 1 ${-r} ${r}h${2 * r - w}a${r} ${r} 0 0 1 ${-r} ${-r}v${2 * r - h}a${r} ${r} 0 0 1 ${r} ${-r}z`;
  function vShape(k, x, y, w, h) {
    const X = x + w, Y = y + h; if (k === 'bool') { const c = Math.min(h / 2, 14); return poly([[x + c, y], [X - c, y], [X, y + c], [X, Y - c], [X - c, Y], [x + c, Y], [x, Y - c], [x, y + c]]); } if (k === 'speed') { const c = Math.min(h / 2, 11); return poly([[x, y], [X - c, y], [X, y + h / 2], [X - c, Y], [x, Y], [x + c * .6, y + h / 2]]); }
    if (k === 'pose' || k === 'point') return poly([[x + 8, y], [X, y], [X, Y - 8], [X - 8, Y], [x, Y], [x, y + 8]]); if (k === 'joints') return poly([[x + 10, y], [X, y], [X - 10, Y], [x, Y]]); if (k === 'path') return poly([[x + 9, y], [X - 9, y], [X, Y], [x, Y]]);
    return rr(x, y, w, h, Math.min(h / 2, { obj: 10, cam: 10, look: 10, aimat: 10, num: 13, var: 13, none: 13, onoff: 13 }[k] || 5));
  }
  function sShape(n) {
    const { x, y } = n, X = x + n.w, Y = y + n.h, r = 5, o = [], L = (a, b) => o.push([a, b]), tab = (ox, oy, right) => { const p = [[ox + NX, oy], [ox + NX + 5, oy + 5], [ox + NX + 15, oy + 5], [ox + NX + 20, oy]]; o.push(...(right ? p : p.reverse())); }; let pre = '';
    if (ends(n.b.type)) { L(x, y); tab(x, y, true); L(X, y); L(X, Y); L(x, Y); return poly(o); }
    if (n.s.out === 'hat' && n.b.type !== 'ext') { pre = `M${x} ${y + 12}C${x + 17} ${y - 3} ${x + 64} ${y - 3} ${x + 84} ${y + 10}L`; L(X - r, y + 10); L(X, y + 10 + r); } else { L(x, y + r); L(x + r, y); if (n.b.type !== 'ext') tab(x, y, true); L(X - r, y); L(X, y + r); }
    for (const m of n.ms) { L(X, m.y - r); L(X - r, m.y); tab(m.x, m.y, false); L(m.x, m.y); L(m.x, m.y + m.h); L(X - r, m.y + m.h); L(X, m.y + m.h + r); }
    L(X, Y - r); L(X - r, Y); tab(x, Y, false); L(x + r, Y); L(x, Y - r); return pre ? pre + poly(o).slice(1) : poly(o);
  }
  const outline = n => stk(n.b) ? sShape(n) : vShape(n.s.out, n.x, n.y, n.w, n.h), holeShape = a => a === 'any' || TEXTY[a] ? '' : a, dark = {}, edge = h => dark[h] ??= '#' + [1, 3, 5].map(i => Math.round(parseInt(h.slice(i, i + 2), 16) * .62).toString(16).padStart(2, '0')).join('');
  /** Draws the blocks into a canvas; `seen`: only those near this rectangle. */
  function draw(g, ns, seen) {
    const fill = (d, f, s, w = 1) => { const p = new Path2D(d); if (f) { g.fillStyle = f; g.fill(p); } if (s) { g.strokeStyle = s; g.lineWidth = w; g.stroke(p); } }, txt = (t, x, p, f = '#fff', z = FS, w = 600) => { g.font = `${w} ${z}px ${FACE}`; g.fillStyle = f; g.fillText(t, x, p.y + p.h / 2 + z * .34); }, hole = p => fill(rr(p.x, p.y, p.w, p.h, 5), '#00000050'), tri = p => fill(poly([[p.x + p.w - 17, p.y + p.h / 2 - 3], [p.x + p.w - 7, p.y + p.h / 2 - 3], [p.x + p.w - 12, p.y + p.h / 2 + 4]]), '#fff');
    g.textAlign = 'left'; g.lineJoin = g.lineCap = 'round';
    for (const n of ns) {
      if (seen && (n.y > seen[3] || n.y + n.h < seen[1] || n.x > seen[2] || n.x + n.w < seen[0])) continue; fill(outline(n), n.s.colour, edge(n.s.colour));
      for (const p of n.ps) {
        const k = p.it.kind; if (k === 'text') txt(p.t, p.x, p); else if (k === 'menu') { hole(p); txt(p.t, p.x + 7, p); tri(p); } else if (k === 'show') { hole(p); txt(p.t, p.x + 7, p); }
        else if (k === 'name') { if (NAMED[n.b.type]) { txt(p.t, p.x, p); continue; } hole(p); txt(p.t || T(p.it.text), p.x + 8, p, p.t ? '#fff' : '#ffffffa0'); if (p.it.variable) tri(p); }
        else if (k === 'file') { hole(p); fill(`M${p.x + 7} ${p.y + 18}v-11h5l2 3h8v8z`, '', '#fff', 1.5); txt(p.t || T(p.it.text), p.x + 30, p, p.t ? '#fff' : '#ffffffa0'); }
        else if (k === 'here') { fill(rr(p.x, p.y, 26, 26, 6), n.b.type === 'real_pose' ? '#f0932b' : '#2f7bf0', '#ffffffa0'); fill(`M${p.x + 18} ${p.y + 9}a6.4 6.4 0 1 0 1.4 5M${p.x + 19} ${p.y + 5}v5h-5`, '', '#fff', 2); }
        else if (k === 'units') { const rad = n.b.units === 'rad'; txt('rad', p.x, p, rad ? '#fff' : '#ffffffa0', 13); fill(rr(p.x + 25, p.y + 5, 32, 16, 8), '#00000050'); fill(rr(p.x + (rad ? 27 : 43), p.y + 7, 12, 12, 6), '#fff'); txt('deg', p.x + 62, p, rad ? '#ffffffa0' : '#fff', 13); }
        else if (p.c) draw(g, [p.c], seen); else { const a = p.it.accepts; fill(vShape(holeShape(a), p.x, p.y, p.w, p.h), LIT[a] ? '#f1f1f4' : '#00000050'); if (LIT[a]) txt(p.t, TEXTY[a] ? p.x + 8 : p.x + (p.w - tw(p.t)) / 2, p, '#1d1e24'); else if (HINT[a]) txt(T(HINT[a]), p.x + 11, p, '#ffffffa0', 14); }
      }
      if (n.res) { const pad = padX(n.s.out); fill(rr(n.x + pad - 3, n.ry, n.w - 2 * pad + 6, n.rh, 4), n.err ? '#8e1f1f' : '#00000066'); n.res.forEach((l, i) => txt(l, n.x + pad + 2, { y: n.ry + 3 + i * 17, h: 17 }, n.err ? '#fff' : l[0] === '⚠' ? '#ffd84a' : '#e8f4ff', 14, 500)); }
      for (const m of n.ms) draw(g, m.ns, seen);
    }
  }
  /** The arrow from a split block to its thread, or from an extend block to its column. */
  function links(g, ns) {
    const heads = {}, from = []; walk(ns, n => { if (n.b.type === 'thread' || n.b.type === 'ext') heads[n.b.pair] = n; if (n.b.type === 'split' || n.b.type === 'extend') from.push(n); });
    for (const a of from) {
      const b = heads[a.b.pair]; if (!b) continue; let s, e, dir, k, c; if (a.b.type === 'extend') { s = [a.x + a.w / 2, a.y + a.h]; e = [b.x + b.w / 2, b.y - 2]; dir = [0, 1]; k = clamp(Math.abs(e[1] - s[1]) / 2 + Math.abs(e[0] - s[0]) / 5, 50, 200); c = [s[0], s[1] + k]; }
      else { s = [a.x + a.w, a.y + a.h / 2]; const left = b.x > s[0] + 20; e = left ? [b.x - 2, b.y + b.h / 2 + 2] : [b.x + b.w / 2, b.y - 2]; dir = left ? [1, 0] : [0, 1]; k = clamp((Math.abs(e[0] - s[0]) + Math.abs(e[1] - s[1])) / 2.5, 40, 200); c = [s[0] + k, s[1]]; }
      g.strokeStyle = g.fillStyle = b.s.colour; g.lineWidth = 3; g.globalAlpha = .9; g.beginPath(); g.moveTo(...s); g.bezierCurveTo(...c, e[0] - dir[0] * k, e[1] - dir[1] * k, e[0] - dir[0] * 8, e[1] - dir[1] * 8); g.stroke(); const q = [e[0] - dir[0] * 13, e[1] - dir[1] * 13]; g.beginPath(); g.moveTo(...e); g.lineTo(q[0] - dir[1] * 7, q[1] + dir[0] * 7); g.lineTo(q[0] + dir[1] * 7, q[1] - dir[0] * 7); g.fill(); g.globalAlpha = 1;
    }
  }

  // ---- finding and changing
  const inR = (n, x, y, m = 0) => x >= n.x - m && x <= n.x + n.w + m && y >= n.y - m && y <= n.y + n.h + m;
  const hit = (ns, x, y) => { let r = null; walk(ns, n => { if (inR(n, x, y) && !n.ms.some(m => x > m.x && y > m.y && y < m.y + m.h)) r = n; }); return r; };
  const fits = (g, a) => { if (g === 'var') g = 'py'; const is = (...l) => l.includes(g); switch (a) { case 'path': return is('path'); case 'cam': case 'look': return is('obj'); case 'aimat': return is('obj', 'pose', 'py'); case 'any': return !is('obj', 'path', 'stmt', 'hat'); case 'onoff': return is('num', 'bool', 'py'); case 'text': case 'arg': return is('text', 'num', 'bool', 'pose', 'joints', 'none', 'py'); case 'speed': return is('num', 'py'); case 'point': return is('pose', 'joints', 'py'); default: return is(a, 'py'); } };
  function every(bl, f) { for (const b of bl) { f(b); for (const k in b.in) if (b.in[k].b) every([b.in[k].b], f); for (const q of SP[b.type].bodies) every(b[q], f); } }
  const all = (doc, f) => doc.stacks.forEach(s => every(s.blocks, f)), byId = (doc, id) => { let r = null; all(doc, b => { if (b.id === id) r = b; }); return r; };
  /** Takes a block out of a program, with those under it: [the program without them, the blocks]. */
  function cut(doc, id) {
    const d = copy(doc); let out = null; const go = l => { const i = l.findIndex(b => b.id === id); if (i >= 0) { out = l.splice(i); return true; } return l.some(b => { for (const k in b.in) { const c = b.in[k].b; if (!c) continue; if (c.id === id) { out = [c]; delete b.in[k].b; fixArgs(b); return true; } if (go([c])) return true; } return SP[b.type].bodies.some(q => go(b[q])); }); };
    d.stacks.some(s => go(s.blocks)); d.stacks = d.stacks.filter(s => s.blocks.length); return [d, out || []];
  }
  /** Where blocks held at x, y (the finger at fx, fy) would join: {x, y, after | mouth | slot | before}. */
  function snap(doc, ns, bl, x, y, fx, fy, near = 44) {
    const s = SP[bl[0].type]; let best = null, bd = near; const at = (sx, sy, o) => { const d = Math.hypot(sx - x, sy - y); if (d < bd) { bd = d; best = { x: sx, y: sy, ...o }; } }; if (s.out === 'hat') return null; const own = new Set(); every(bl, b => { if (b.type === 'split' || b.type === 'extend') own.add(b.pair); });
    if (s.out === 'stmt') {
      const h = chain(bl, 0, 0).reduce((a, n) => a + n.h, 0), shut = new Set(); doc.stacks.forEach((st, i) => { const b = st.blocks[0]; if (b.pair && (b.type === 'thread' || b.type === 'ext') && own.has(b.pair)) shut.add(i); });
      let first = {}; ns.forEach(n => { if (!shut.has(n.st) && !(n.st in first)) { first[n.st] = 1; if (n.s.out === 'stmt' && bl[bl.length - 1].type !== 'stop') at(n.x, n.y - h, { before: n.b.id, line: n.y }); } });
      walk(ns.filter(n => !shut.has(n.st)), n => { if (stk(n.b) && !ends(n.b.type)) at(n.x, n.y + n.h, { after: n.b.id, line: n.y + n.h }); n.ms.forEach(m => at(m.x, m.y, { mouth: m.key, of: n.b.id, line: m.y })); }); return best;
    }
    const me = measure(bl[0]), mid = Math.min(me.h / 2, 15); let bs = 1e9;
    walk(ns, n => { if (n.b.type === 'number' || n.b.type === 'text') return; n.ps.forEach(p => { if (p.it.kind !== 'slot' || !fits(s.out, p.it.accepts)) return; const sy = p.y + Math.min(p.h / 2, 15) - mid, d = Math.hypot(p.x - x, sy - y), inside = inR(p, fx, fy), ox = Math.min(p.x + p.w, x + me.w) - Math.max(p.x, x), oy = Math.min(p.y + p.h, y + me.h) - Math.max(p.y, y), lies = inside || ox > 0 && oy > 0 && ox * oy >= .5 * Math.min(p.w * p.h, me.w * me.h); if (d >= near && !lies) return; const v = !p.c && inside ? d * .3 : d < near ? d : d + near; if (v < bs) { bs = v; best = { x: p.x, y: sy, slot: p.it.key, of: n.b.id, it: p.it, p }; } }); }); return best;
  }
  /** Puts blocks into a program: at a place snap() gave, or loose at x, y. What was in an input steps aside. */
  function join(doc, bl, at, x, y, fresh) {
    const d = copy(doc); if (!at) { d.stacks.push({ x, y, blocks: bl }); return d; }
    if (at.slot) {
      const b = byId(d, at.of), s = b.in[at.slot]; let was = s.b; const lit = LIT[at.it.accepts], def = at.it.def || 0;
      if (!was && lit) { const v = s.v; if (TEXTY[at.it.accepts]) { if (v) { was = make('text'); was.in.v.v = at.it.accepts === 'arg' ? String(v).replace(/^(['"])(.*)\1$/, '$2') : v; s.v = ''; } } else if (+v !== def) { was = make('number'); was.in.v.v = +v; s.v = def; } }
      if (fresh && at.slot === 'b' && (bl[0].type === 'pose' || bl[0].type === 'joints')) for (const k in bl[0].in) bl[0].in[k].v = 0;   // an offset starts as none
      s.b = bl[0]; if (was) d.stacks.push({ x: at.x + 40, y: at.y + 70, blocks: [was] }); fixArgs(b); return d;
    }
    if (at.mouth) { byId(d, at.of)[at.mouth].unshift(...bl); return d; } if (at.before) { const s = d.stacks.find(s => s.blocks[0].id === at.before); s.blocks.unshift(...bl); s.y = at.y; return d; }
    const ins = l => { const i = l.findIndex(b => b.id === at.after); if (i >= 0) { l.splice(i + 1, 0, ...bl); return true; } return l.some(b => SP[b.type].bodies.some(q => ins(b[q]))); }; d.stacks.some(s => ins(s.blocks)); return d;
  }
  /** Blocks that go for good take the split or continue block that leads to them along. */
  function gone(doc, bl) { for (const b of bl) if (b.type === 'thread' || b.type === 'ext') { let id = null; all(doc, q => { if ((q.type === 'split' || q.type === 'extend') && q.pair === b.pair) id = q.id; }); if (id) doc = without(doc, id); } return doc; }
  /** One block out; those under it move up. */
  function without(doc, id) { const d = copy(doc), go = l => { const i = l.findIndex(b => b.id === id); if (i >= 0) { l.splice(i, 1); return true; } return l.some(b => SP[b.type].bodies.some(q => go(b[q]))); }; if (d.stacks.some(s => go(s.blocks))) { d.stacks = d.stacks.filter(s => s.blocks.length); return d; } return cut(doc, id)[0]; }
  const fresh = b => { const c = copy(b); every([c], q => { q.id = nid(); delete q.pair; }); return c; };
  const vars = doc => { const o = []; all(doc, b => SP[b.type].rows.flat().forEach(i => { if (i.variable) { const v = String(b[i.key] || '').trim(); if (v && !o.includes(v)) o.push(v); } })); return o; };
  const title = b => { for (const it of SP[b.type].rows.flat()) if (it.kind === 'text' && /[^\s(→]/.test(it.text)) return T(it.text).replace(/^▶ /, ''); if (NAMED[b.type]) return nameOf(b, {}); return T(groups.find(g => g.id === SP[b.type].group)?.name); };
  /** The blocks list: a heading, then every block of the group. */
  function palette() { let y = 0; const heads = [], ns = []; for (const g of groups) { const l = Object.values(SP).filter(s => s.group === g.id); if (!l.length) continue; heads.push({ name: g.name, y, c: l.find(s => !s.hidden)?.colour || l[0].colour }); y += 42; for (const s of l) if (!s.hidden) { const n = place(measure(make(s.type)), 0, y); ns.push(n); y += n.h + 12; } y += 12; } return { heads, ns, h: y }; }
  return { SCALE, FACE, LIT, TEXTY, NAMED, ARM, SP, groups, look, load, copy, make, measure, chain, layout, walk, draw, links, outline, vShape, holeShape, hit, inR, stk, slotsOf, fixArgs, cut, snap, join, gone, without, fresh, byId, all, vars, title, palette, litText, reset() { widths.clear(); } };
})();

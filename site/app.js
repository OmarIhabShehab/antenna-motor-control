// The page: controls, charts and the turning antenna. All the control theory is in sim.js.
import { motor, runs } from "./data.js";
import { simulateMotor, recorded, smooth, eachStep, feedforward, gains, simulateAntenna, stepMetrics, velocityConstant, closedLoopPoles } from "./sim.js";

const $ = id => document.getElementById(id);
const target = 0.8 * motor.TsOpen;                 // 0.128 s

// ---------- line chart with a crosshair

function ticks(lo, hi, want) {
  const raw = (hi - lo) / want, p = 10 ** Math.floor(Math.log10(raw)), step = [1, 2, 5, 10].find(m => m * p >= raw) * p, out = [];
  for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(6));
  return out;
}

// lines: {x, y, cls, name, digits}; the ones without a name are left out of the tooltip
function chart(box, { title, unit, height, x: [x0, x1], y: [y0, y1], lines, limits = [], xLabel }) {
  const w = Math.max(320, box.clientWidth), h = height + (xLabel ? 44 : 30), L = 46, R = 10, T = 26, B = T + height - 30;
  const X = v => L + (v - x0) / (x1 - x0) * (w - L - R), Y = v => B - (v - y0) / (y1 - y0) * (B - T), clip = v => Math.min(Math.max(v, y0), y1);
  const path = l => {
    let d = "", open = false;
    l.x.forEach((v, i) => {
      if (v < x0 - 1e-9 || v > x1 + 1e-9) return;
      d += `${open ? "L" : "M"}${X(v).toFixed(1)} ${Y(clip(l.y[i])).toFixed(1)}`; open = true;
    });
    return `<path class="${l.cls}" d="${d}"/>`;
  };
  box.innerHTML = `<svg viewBox="0 0 ${w} ${h}" role="img" aria-label="${title}"><text class="title" x="${L}" y="14">${title}</text>`
    + ticks(y0, y1, height > 200 ? 5 : 3).map(v => `<path class="grid" d="M${L} ${Y(v)}H${w - R}"/><text x="${L - 8}" y="${Y(v) + 4}" text-anchor="end">${String(v).replace("-", "−")}</text>`).join("")
    + ticks(x0, x1, w > 560 ? 6 : 4).map(v => `<text x="${X(v)}" y="${B + 19}" text-anchor="middle">${v}</text>`).join("")
    + `<path class="axis" d="M${L} ${B}H${w - R}"/>` + limits.map(l => l.x !== undefined ? `<path class="limit" d="M${X(l.x)} ${T}V${B}"/><text x="${X(l.x) + 6}" y="${l.low ? B - 8 : T + 12}">${l.name}</text>` : `<path class="limit" d="M${L} ${Y(l.y)}H${w - R}"/><text x="${w - R}" y="${Y(l.y) - 6}" text-anchor="end">${l.name}</text>`).join("")
    + lines.map(path).join("") + (xLabel ? `<text x="${w - R}" y="${B + 38}" text-anchor="end">${xLabel}</text>` : "") + `<path class="cross" visibility="hidden"/></svg><div class="tip" hidden></div>`;
  const svg = box.firstElementChild, cross = svg.querySelector(".cross"), tip = box.lastElementChild, named = lines.filter(l => l.name);
  svg.onpointermove = e => {
    const r = svg.getBoundingClientRect(), v = x0 + ((e.clientX - r.left) * w / r.width - L) / (w - L - R) * (x1 - x0);
    if (v < x0 || v > x1) return svg.onpointerleave();
    const nearest = l => { let b = 0; l.x.forEach((q, i) => { if (Math.abs(q - v) < Math.abs(l.x[b] - v)) b = i; }); return l.y[b]; };
    cross.setAttribute("d", `M${X(v)} ${T}V${B}`); cross.setAttribute("visibility", "visible");
    tip.innerHTML = `${v.toFixed(x1 - x0 > 3 ? 2 : 3)} s<br>` + named.map(l => `${l.name} ${nearest(l).toFixed(l.digits ?? 0)} ${unit}`).join("<br>");
    tip.hidden = false;
    const px = X(v) * r.width / w;
    tip.style.left = px > r.width / 2 ? "" : `${px + 12}px`; tip.style.right = px > r.width / 2 ? `${r.width - px + 12}px` : "";
  };
  svg.onpointerleave = () => { cross.setAttribute("visibility", "hidden"); tip.hidden = true; };
}

const press = (id, v) => { for (const b of $(id).children) b.setAttribute("aria-pressed", String(b.dataset.v === String(v))); };
const pick = (id, fn) => $(id).addEventListener("click", e => { if (e.target.dataset.v) fn(e.target.dataset.v); });
const fixed = (v, n) => v.toFixed(n).replace("-", "−");
const verdict = (ok, text) => `<span class="${ok ? "ok" : "no"}">${ok ? "✓" : "✗"} ${text}</span>`;

// ---------- motor

const m = { ref: 0.7, view: 0.6, ...gains(0.8), brake: true, uff: true, band: true };
const presets = { A: [false, false, false], Ab: [true, false, false], C: [true, true, true] };

function drawMotor() {
  const ref = m.ref * motor.wmax, c = { ref, Kp: m.Kp, Ki: m.Ki, brake: m.brake, uff: m.uff ? feedforward(ref) : 0, iband: m.band ? 0.1 * ref : 0 };
  const S = simulateMotor(c), D = { ...S, rpm: smooth(S.rpm) }, steps = eachStep(D), close = (a, b) => Math.abs(a - b) < 0.01 * Math.max(1, b);
  const run = runs.find(r => close(r.hi, ref) && close(r.Kp, m.Kp) && close(r.Ki, m.Ki) && r.brake === m.brake && close(r.uff, c.uff) && close(r.iband, c.iband));
  const cut = (d, s, y) => ({ x: d.t.slice(s.k0, s.k0 + 460).map(t => t - d.t[s.k0]), y: y.slice(s.k0, s.k0 + 460) });
  const speed = [{ x: [0, 3, 3, 4.5], y: [ref, ref, 0, 0], cls: "ref" }], pwm = [];
  let R, real;
  if (run) {
    R = recorded(run); real = eachStep({ ...R, rpm: smooth(R.rpm) });
    const y = smooth(R.rpm);
    real.forEach((s, i) => { speed.push({ ...cut(R, s, y), cls: "real", name: `recorded ${i + 1}` }); pwm.push({ ...cut(R, s, R.u), cls: "real", name: `recorded ${i + 1}` }); });
  }
  speed.push({ ...cut(D, steps[1], D.rpm), cls: "sim", name: "simulated" }); pwm.push({ ...cut(D, steps[1], D.u), cls: "sim", name: "simulated" });
  const x = [0, m.view], low = m.view > 1;
  chart($("m-speed"), { title: "Speed (rpm)", unit: "rpm", height: 290, x, y: [low ? -20 : 0, ref * 1.3], lines: speed, limits: low ? [] : [{ x: target, name: "target 0.128 s", low: true }] });
  chart($("m-pwm"), { title: "Controller output (PWM, −255 to 255)", unit: "", height: 150, x, y: [low ? -255 : -60, 270], lines: pwm, xLabel: "seconds after the step" });
  const row = (name, s) => `<tr><th>${name}</th><td>${s.map(v => v.Ts.toFixed(2)).join(", ")} s</td><td>${(s.reduce((a, v) => a + v.OS, 0) / s.length).toFixed(1)}%</td></tr>`;
  $("m-table").innerHTML = row("Simulated", steps) + (run ? row("Recorded", real) : "");
  $("m-real").style.display = run ? "" : "none";
  $("m-note").textContent = (run ? "" : "There is no recording with these settings, so this is the simulation alone. ") + "Settled means that the speed stays within 3.1 rpm of its final value, which is one count of the encoder. Both speeds are smoothed without delay.";
  $("m-kp-o").textContent = m.Kp.toFixed(2); $("m-ki-o").textContent = m.Ki.toFixed(1);
  $("m-kp").value = m.Kp; $("m-ki").value = m.Ki; $("m-brake").checked = m.brake; $("m-uff").checked = m.uff; $("m-band").checked = m.band;
  const g = gains(0.8), own = close(m.Kp, g.Kp) && close(m.Ki, g.Ki);
  press("m-preset", own ? Object.keys(presets).find(k => String(presets[k]) === String([m.brake, m.uff, m.band])) : ""); press("m-ref", m.ref); press("m-view", m.view);
}
pick("m-preset", v => { Object.assign(m, gains(0.8)); [m.brake, m.uff, m.band] = presets[v]; drawMotor(); });
pick("m-ref", v => { m.ref = +v; drawMotor(); });
pick("m-view", v => { m.view = +v; drawMotor(); });
for (const [id, key] of [["m-kp", "Kp"], ["m-ki", "Ki"]]) $(id).oninput = e => { m[key] = +e.target.value; drawMotor(); };
for (const [id, key] of [["m-brake", "brake"], ["m-uff", "uff"], ["m-band", "band"]]) $(id).onchange = e => { m[key] = e.target.checked; drawMotor(); };

// ---------- antenna

const designs = {
  gain: { K: 6.4037, zc: 1.48, pc: 1.48, zl: 0.05, pl: 0.05 },
  hand: { K: 48.2427, zc: 1.48, pc: 4.1681, zl: 0.1, pl: 0.029474 },
  final: { K: 42, zc: 1.48, pc: 4.2, zl: 0.05, pl: 0.0127 },
};
let a = { ...designs.final }, play = 0;
const still = matchMedia("(prefers-reduced-motion: reduce)");

function drawPoles(poles) {
  const near = poles.filter(p => p[0] > -6 && p[0] < 3), top = Math.max(8, ...near.map(p => 1.15 * Math.abs(p[1])));
  const w = 300, h = 250, X = v => 40 + (v + 6) / 7.5 * 250, Y = v => 128 - v / top * 96, slope = Math.tan(Math.acos(0.4037)), mark = top > 8 ? 10 : 6;
  const seen = near.filter(p => p[0] < 1.5);
  $("a-poles").innerHTML = `<svg viewBox="0 0 ${w} ${h}" role="img" aria-label="Closed-loop poles"><text class="title" x="0" y="14">Closed-loop poles</text>`
    + `<path class="far" d="M${X(-6)} ${Y(-8)}V${Y(8)}H${X(-8 / slope)}L${X(-2)} ${Y(2 * slope)}V${Y(-2 * slope)}L${X(-8 / slope)} ${Y(-8)}z"/><path class="axis" d="M${X(-6)} ${Y(0)}H${X(1.5)}M${X(0)} ${Y(-top)}V${Y(top)}"/>`
    + [-6, -4, -2].map(v => `<text x="${X(v)}" y="${Y(0) + 18}" text-anchor="middle">−${-v}</text>`).join("") + [-mark, mark].map(v => `<text x="${X(0) + 7}" y="${Y(v) + 4}">${v < 0 ? "−" : ""}j${Math.abs(v)}</text>`).join("")
    + seen.map(p => `<path class="pole" d="M${X(p[0]) - 5} ${Y(p[1]) - 5}l10 10m0 -10l-10 10"><title>${fixed(p[0], 3)}${Math.abs(p[1]) < 1e-6 ? "" : ` ${p[1] < 0 ? "−" : "+"} j${Math.abs(p[1]).toFixed(3)}`}</title></path>`).join("")
    + `<text x="0" y="${h - 4}">Shaded: fast and damped enough</text></svg>`;
}

function dish(angle) {
  $("a-turn").setAttribute("transform", `rotate(${angle * 180 / Math.PI} 150 176)`);
  $("a-angle").textContent = `${fixed(angle * 180 / Math.PI, 1)}°`;
}

function drawAntenna() {
  const r = simulateAntenna(a, 6, 0.001), s = stepMetrics(r), Kv = velocityConstant(a), poles = closedLoopPoles(a), stable = poles.every(p => p[0] < 0), peak = r.u.reduce((q, v) => Math.max(q, Math.abs(v)), 0);
  const thin = v => v.filter((_, i) => i % 10 === 0);
  chart($("a-step"), { title: "Angle (rad)", unit: "rad", height: 260, x: [0, 6], y: [0, 2], xLabel: "seconds after the step", lines: [{ x: [0, 6], y: [1, 1], cls: "ref" }, { x: thin(r.t), y: thin(r.y), cls: "sim", name: "angle", digits: 3 }], limits: [{ y: 1.25, name: "25% overshoot" }, { x: 2, name: "2 s", low: true }] });
  drawPoles(poles);
  const row = (name, value, ok, need) => `<tr><th>${name}</th><td>${value}</td><td>${need ? verdict(ok, need) : ""}</td></tr>`;
  $("a-table").innerHTML = stable
    ? row("Overshoot", `${s.OS.toFixed(1)}%`, s.OS <= 25.005, "25% or less") + row("Settling time", s.Ts === Infinity ? "over 6 s" : `${s.Ts.toFixed(2)} s`, s.Ts <= 2, "2 s or less") + row("Velocity constant", `${Kv.toFixed(2)} s⁻¹`, Kv >= 19.995, "20 or more") + row("Peak control signal", `${peak.toFixed(0)} V`)
    : row("Stability", "The angle grows without limit", false, "unstable");
  for (const [k, n] of [["pc", 2], ["zl", 3], ["pl", 4]]) { $(`a-${k}`).value = a[k]; $(`a-${k}-o`).textContent = `−${a[k].toFixed(n)}`; }
  $("a-k").value = Math.log10(a.K); $("a-k-o").textContent = a.K.toFixed(a.K < 10 ? 2 : 1);
  press("a-preset", Object.keys(designs).find(k => Object.keys(a).every(q => Math.abs(designs[k][q] - a[q]) < 1e-6)) ?? "");
  cancelAnimationFrame(play);
  if (still.matches) return dish(stable ? 1 : 0);
  const start = performance.now(), turn = now => {
    const i = Math.max(0, Math.round((now - start) - 300)); dish(Math.min(Math.max(r.y[Math.min(i, r.y.length - 1)], -6), 6));
    if (i < r.y.length - 1) play = requestAnimationFrame(turn);
  };
  play = requestAnimationFrame(turn);
}
$("a-dish").innerHTML = `<svg viewBox="0 0 300 250" role="img" aria-label="The antenna from above, turning to the requested direction"><text class="title" x="0" y="14">The antenna from above</text><path class="ref" d="M150 176L${150 + 140 * Math.sin(1)} ${176 - 140 * Math.cos(1)}"/><circle cx="150" cy="176" r="42" fill="none" class="axis"/><g id="a-turn"><path class="beam" d="M150 150L128 40H172z"/><path class="dish" d="M112 142Q150 182 188 142M150 162V176"/><circle cx="150" cy="176" r="8" fill="var(--ink)"/></g><text id="a-angle" x="150" y="246" text-anchor="middle" style="font-size:16px"></text></svg><button class="plain" id="a-again" style="position:absolute;right:0;top:0">Play again</button>`;
$("a-again").onclick = drawAntenna;
pick("a-preset", v => { a = { ...designs[v] }; drawAntenna(); });
$("a-k").oninput = e => { a.K = 10 ** e.target.value; drawAntenna(); };
for (const k of ["pc", "zl", "pl"]) $(`a-${k}`).oninput = e => { a[k] = +e.target.value; drawAntenna(); };

drawMotor(); drawAntenna();
let width = innerWidth;
addEventListener("resize", () => { if (innerWidth !== width) { width = innerWidth; drawMotor(); drawAntenna(); } });

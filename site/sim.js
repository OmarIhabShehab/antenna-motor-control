// The two control loops of the project in JavaScript.
// Motor: a port of motor/matlab/arduino_sim.m, edge_metrics.m, hw_metrics.m and smooth_zp.m.
// Antenna: the closed loop of antenna/simulink/Antenna_CL_Model.slx.
// tests/sim.test.mjs compares both with the numbers in the reports.
import { motor as M } from "./data.js";

export const oneCount = 60 / (M.CPR * M.Ts);   // speed of one encoder count per sample [rpm]
const mean = a => a.reduce((s, v) => s + v, 0) / a.length;

function interp(xs, ys, x) {                   // linear, extended past both ends
  let i = 1;
  while (i < xs.length - 1 && x > xs[i]) i++;
  return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
}

// ---------- motor

// PWM that holds a given speed, read from the measured curve
export function feedforward(rpm) {
  const k = M.rpm.findIndex(v => v > 0) - 1;   // the points below the dead zone all read 0 rpm
  return interp(M.rpm.slice(k), M.pwm.slice(k), rpm);
}

export function gains(ratio) {
  const Kp = 1 / (ratio * M.K);
  return { Kp, Ki: Kp / M.tau };
}

// c = {ref, Kp, Ki, brake, uff, iband}; the reference is a square wave, 3 s on and 3 s off
export function simulateMotor(c, { cycles = 3, linear = false } = {}) {
  const { Ts } = M, n = Math.round(cycles * 6 / Ts), sub = 20, h = Ts / sub, uMin = c.brake ? -255 : 0;
  const t = [], ref = [], u = [], pos = [];
  let x = 0, p = 0, last = 0, I = 0;
  for (let k = 0; k < n; k++) {
    const tk = k * Ts, on = (tk + 1e-9) % 6 < 3, r = on ? c.ref : 0, uff = on ? c.uff : 0;
    let y = (p - last) * 60 / (M.CPR * Ts);
    if (!c.brake) y = Math.abs(y);
    const e = r - y;
    if (c.Ki > 0 && (c.iband <= 0 || Math.abs(e) < c.iband)) I = Math.min(Math.max(I + Ts * e, (uMin - uff) / c.Ki), (255 - uff) / c.Ki);
    const uk = Math.min(Math.max(uff + c.Kp * e + c.Ki * I, uMin), 255);
    last = p;
    t.push(tk); ref.push(r); u.push(uk); pos.push(p);
    const pwm = Math.round(Math.abs(uk)), dir = Math.sign(uk), goal = dir * (linear ? M.K * pwm : interp(M.pwm, M.rpm, pwm));
    let tau = M.tau;                           // speeding up, or braking in reverse
    if (!linear && pwm === 0) tau = M.tauCoast;
    else if (!linear && dir > 0 && goal < x) tau = M.tauDown;
    for (let j = 0; j < sub; j++) { x += h * (goal - x) / tau; p += h * x * M.CPR / 60; }
  }
  return { t, ref, u, rpm: pos.map((v, i) => i ? (v - pos[i - 1]) * 60 / (M.CPR * Ts) : 0) };
}

// a recorded run in the same shape
export function recorded(run) {
  let ms = 0;
  const t = run.dt.map(d => (ms += d) / 1000);
  return { t, ref: t.map(v => (v + 1e-9) % 6 < 3 ? run.hi : 0), u: run.u, rpm: run.counts.map(c => c * oneCount) };
}

// low-pass filter run forward, then backward: removes noise without delay
export function smooth(y, T = 0.015) {
  const a = (2 * T - M.Ts) / (2 * T + M.Ts), b = M.Ts / (2 * T + M.Ts);
  const pass = v => {
    let z = (a + b) * v[0];
    return v.map(x => { const o = b * x + z; z = b * x + a * o; return o; });
  };
  return pass(pass(y).reverse()).reverse();
}

// Every complete step in a run: the samples of the step, its settling time and its overshoot.
// Settled means within 2 % or one encoder count of the final speed, whichever is larger (each_step.m).
export function eachStep({ t, ref, rpm }) {
  const n = ref.length, starts = [], steps = [], band = Math.max(0.02 * ref[0], oneCount);
  for (let i = 0; i < n; i++) if (ref[i] > (i ? ref[i - 1] : 0)) starts.push(i);
  for (const k0 of starts) {
    let k1 = k0;
    while (k1 < n && ref[k1] > 0) k1++;
    if (k1 === n) continue;                    // incomplete step
    const len = k1 - k0 - Math.round(0.1 * (k1 - k0)), y = rpm.slice(k0, k0 + len), end = mean(y.slice(-Math.round(0.2 * len)));
    let last = len - 1;
    while (last > 0 && Math.abs(y[last] - end) <= band) last--;
    steps.push({ k0, k1, Ts: t[k0 + last + 1] - t[k0], OS: Math.max(0, (Math.max(...y) - end) / end * 100) });
  }
  return steps;
}

// The averages as the report defines them (edge_metrics.m). A run that ends on a rising edge loses its first step here.
export function reportMetrics({ t, ref, rpm }, band = 0.02) {
  const n = ref.length, rise = ref[0] > ref[n - 1] ? [0] : [], all = [];
  for (let i = 1; i < n; i++) if (ref[i] > ref[i - 1]) rise.push(i);
  for (const k0 of rise) {
    let k1 = k0;
    while (k1 < n && ref[k1] > 0) k1++;
    if (k1 === n) continue;
    const len = k1 - k0 - Math.round(0.1 * (k1 - k0)), y = rpm.slice(k0, k0 + len), r = ref[k0];
    const start = mean(rpm.slice(Math.max(0, k0 - 3), Math.max(1, k0))), end = mean(y.slice(-Math.round(0.2 * len)));
    let last = -1;
    y.forEach((v, i) => { if (Math.abs(v - end) > band * Math.abs(r - start)) last = i; });
    all.push({ Ts: last < 0 ? 0 : t[k0 + last + 1] - t[k0], OS: Math.max(0, (Math.max(...y) - end) / (end - start) * 100) });
  }
  return { Ts: mean(all.map(m => m.Ts)), OS: mean(all.map(m => m.OS)) };
}
// ---------- antenna

export const plant = { Kpot: 10 / Math.PI, a: 150, Km: 0.8, am: 1.48, Kg: 0.2 };
plant.c = plant.Kpot * plant.a * plant.Km * plant.Kg;   // 76.39

// d = {K, zc, pc, zl, pl}: Gc(s) = K (s+zc)(s+zl) / ((s+pc)(s+pl)); unit step of the set point
export function simulateAntenna(d, tEnd = 6, dt = 0.0005) {
  const { Kpot, a, Km, am, Kg } = plant;
  // states: lead network, lag network, armature voltage, motor speed, motor angle
  const control = s => {
    const e = Kpot * (1 - Kg * s[4]), v = d.K * (e + (d.zc - d.pc) * s[0]);
    return [e, v, v + (d.zl - d.pl) * s[1]];
  };
  const f = s => {
    const [e, v, vp] = control(s);
    return [e - d.pc * s[0], v - d.pl * s[1], a * (vp - s[2]), Km * s[2] - am * s[3], s[3]];
  };
  const add = (s, k, h) => s.map((v, i) => v + h * k[i]), t = [], y = [], u = [];
  let s = [0, 0, 0, 0, 0];
  for (let k = 0; k <= Math.round(tEnd / dt); k++) {
    t.push(k * dt); y.push(Kg * s[4]); u.push(control(s)[2]);
    const k1 = f(s), k2 = f(add(s, k1, dt / 2)), k3 = f(add(s, k2, dt / 2)), k4 = f(add(s, k3, dt));
    s = s.map((v, i) => v + dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  }
  return { t, y, u };
}

export function stepMetrics({ t, y }) {        // the final value of this loop is 1
  let peak = 0, k = y.length - 1;
  y.forEach((v, i) => { if (v > y[peak]) peak = i; });
  while (k >= 0 && Math.abs(y[k] - 1) <= 0.02) k--;
  return { OS: Math.max(0, (y[peak] - 1) * 100), Tp: t[peak], Ts: k >= y.length - 2 ? Infinity : t[k + 1] };
}

export const velocityConstant = d => plant.c * d.K * d.zc * d.zl / (plant.am * plant.a * d.pc * d.pl);

// roots of the characteristic polynomial (Durand-Kerner method)
export function closedLoopPoles(d) {
  const times = (p, q) => {
    const r = Array(p.length + q.length - 1).fill(0);
    p.forEach((a, i) => q.forEach((b, j) => { r[i + j] += a * b; }));
    return r;
  };
  const den = [[1, 0], [1, plant.am], [1, plant.a], [1, d.pc], [1, d.pl]].reduce(times);
  const num = times([1, d.zc], [1, d.zl]).map(v => v * plant.c * d.K);
  const p = den.map((v, i) => v + (i >= 3 ? num[i - 3] : 0));
  const mul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
  const div = (a, b) => { const m = b[0] ** 2 + b[1] ** 2; return [(a[0] * b[0] + a[1] * b[1]) / m, (a[1] * b[0] - a[0] * b[1]) / m]; };
  const z = [[-plant.a, 0], [-d.pc - 0.1, 0.3], [-1, 3], [-1, -3], [-0.05, 0.01]];
  for (let round = 0, move = 1; round < 400 && move > 1e-12; round++) {
    move = 0;
    for (let i = 0; i < 5; i++) {
      const value = p.reduce((s, c) => { const m = mul(s, z[i]); return [m[0] + c, m[1]]; }, [0, 0]);
      const others = z.reduce((s, w, j) => j === i ? s : mul(s, [z[i][0] - w[0], z[i][1] - w[1]]), [1, 0]);
      const q = div(value, others);
      z[i] = [z[i][0] - q[0], z[i][1] - q[1]];
      move = Math.max(move, Math.hypot(...q));
    }
  }
  return z.sort((a, b) => a[0] - b[0]);
}

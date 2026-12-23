// Compare the web page's simulation with the numbers in the two reports.
// Run:  node tests/sim.test.mjs
import { runs, motor } from "../site/data.js";
import { simulateMotor, reportMetrics, eachStep, recorded, smooth, oneCount, feedforward, gains, simulateAntenna, stepMetrics, velocityConstant, closedLoopPoles } from "../site/sim.js";

const wrong = [];
let count = 0;
const near = (name, got, want, tol) => {
  count++;
  if (!(Math.abs(got - want) <= tol)) wrong.push(`${name}: got ${got}, the report has ${want}`);
};

// Motor report, Table 5: the three variants in simulation, at 70 % of the fastest speed
const ref = 0.7 * motor.wmax, g = gains(0.8);
const plain = { ref, ...g, brake: false, uff: 0, iband: 0 };
const variants = { A: plain, Ab: { ...plain, brake: true }, C: { ...plain, brake: true, uff: feedforward(ref), iband: 0.1 * ref } };
near("Kp", g.Kp, 2.816, 0.0005);
near("Ki", g.Ki, 70.30, 0.005);
near("feedforward", variants.C.uff, 99.67, 0.01);
const table5 = { A: [0.22, 12.6, 0.09, 0.0], Ab: [0.22, 13.35, 0.09, 0.0], C: [0.137, 3.16, 0.05, 0.1] };
for (const [name, [Ts, OS, TsLinear, OSLinear]] of Object.entries(table5)) {
  const m = reportMetrics(simulateMotor(variants[name])), l = reportMetrics(simulateMotor(variants[name], { linear: true }));
  near(`${name} Ts, motor model`, m.Ts, Ts, 0.001);
  near(`${name} OS, motor model`, m.OS, OS, 0.05);
  near(`${name} Ts, linear model`, l.Ts, TsLinear, 0.001);
  near(`${name} OS, linear model`, l.OS, OSLinear, 0.05);
}

// Motor report, Table 6: the nine recorded runs
const table6 = [[0.230, 10.4], [0.195, 13.0], [0.297, 5.8], [0.225, 8.0], [0.116, 3.3], [0.100, 2.7], [0.127, 2.3], [0.070, 3.1], [0.083, 3.2]];
table6.forEach(([Ts, OS], i) => {
  const D = recorded(runs[i]), m = reportMetrics({ ...D, rpm: smooth(D.rpm) }, Math.max(0.02, oneCount / runs[i].hi));
  near(`${runs[i].name} Ts`, m.Ts, Ts, 0.0006);
  near(`${runs[i].name} OS`, m.OS, OS, 0.06);
});

// README: every step of the plain and the final controller at 70 %
for (const [i, times] of [[0, [0.23, 0.24, 0.22]], [4, [0.21, 0.10, 0.13]]]) {
  const D = recorded(runs[i]), s = eachStep({ ...D, rpm: smooth(D.rpm) });
  times.forEach((Ts, k) => near(`${runs[i].name} step ${k + 1}`, s[k].Ts, Ts, 0.0015));
}

// Antenna report: gain only, hand design, final design
const none = { zc: 1, pc: 1, zl: 1, pl: 1 };
const designs = {
  "gain only": [{ K: 6.4037, ...none }, 25.00, 1.909, 4.663, 2.204, 20.38],
  "by hand": [{ K: 48.2427, zc: 1.48, pc: 4.1681, zl: 0.1, pl: 0.029474 }, 26.94, 0.702, 2.305, 20.00, 153.56],
  final: [{ K: 42, zc: 1.48, pc: 4.2, zl: 0.05, pl: 0.0127 }, 22.70, 0.765, 1.773, 20.051, 133.69],
};
for (const [name, [d, OS, Tp, Ts, Kv, peak]] of Object.entries(designs)) {
  const r = simulateAntenna(d, 8), m = stepMetrics(r);
  near(`${name} OS`, m.OS, OS, 0.01);
  near(`${name} Tp`, m.Tp, Tp, 0.001);
  near(`${name} Ts`, m.Ts, Ts, 0.001);
  near(`${name} Kv`, velocityConstant(d), Kv, 0.002);
  near(`${name} peak control signal`, r.u.reduce((a, b) => Math.max(a, b)), peak, 0.02);
}
const poles = closedLoopPoles(designs.final[0]);
for (const [re, im] of [[-150.146, 0], [-2.00797, 4.14506], [-2.00797, -4.14506], [-1.48, 0], [-0.05037, 0]])
  near(`pole at ${re}`, Math.min(...poles.map(p => Math.hypot(p[0] - re, p[1] - im))), 0, 0.001);

if (wrong.length) throw new Error(wrong.join("\n"));
export const result = `${count} numbers match the reports`;
console.log(result);

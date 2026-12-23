"""Draw the README charts in docs/ from the recorded runs and the MATLAB results, for light and dark pages.

Run:  pip install scipy numpy
      python tools/make_figures.py
"""
import pathlib
import numpy as np
from scipy.io import loadmat
from scipy.signal import lfilter, lsim, ZerosPolesGain

ROOT = pathlib.Path(__file__).resolve().parent.parent
FONT = "-apple-system,'Segoe UI',Helvetica,Arial,sans-serif"
THEMES = {"light": dict(ink="#191919", mute="#5d635f", grid="#e6e4de", a="#f47230", b="#257de0", ring="#ffffff"),
          "dark": dict(ink="#f0f0f0", mute="#9da5a0", grid="#2a302e", a="#e76624", b="#338ced", ring="#0d1117")}
mat = lambda p: loadmat(ROOT / p, squeeze_me=True, struct_as_record=False)


def smooth(y, T=0.015, Ts=0.01):                       # smooth_zp.m
    a, b = (2 * T - Ts) / (2 * T + Ts), Ts / (2 * T + Ts)
    once = lambda v: lfilter([b, b], [1, -a], v, zi=[(a + b) * v[0]])[0]
    return once(once(y)[::-1])[::-1]


def rising(name, n=61):                                # the three steps of a run, n samples each
    D = mat(f"motor/data/{name}.mat")["D"]
    y = smooth(D.rpm)
    return np.array([y[k:k + n] for k in (0, 600, 1200)])


def chart(file, w, h, title, desc, xr, yr, xt, yt, xl, yl, draw):
    L, R, T, B = 58, 16, 42, h - 52
    X = lambda v: L + (v - xr[0]) / (xr[1] - xr[0]) * (w - L - R)
    Y = lambda v: B - (v - yr[0]) / (yr[1] - yr[0]) * (B - T)
    for theme, c in THEMES.items():
        text = lambda s, x, y, fill="mute", size=16, anchor="start", weight=400: f'<text x="{x:.1f}" y="{y:.1f}" fill="{c[fill]}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}">{s}</text>'
        line = lambda x, y, col, width=2.6, extra="": f'<polyline fill="none" stroke="{c[col]}" stroke-width="{width}" stroke-linejoin="round" points="{" ".join(f"{X(p):.1f},{Y(q):.1f}" for p, q in zip(x, y))}" {extra}/>'
        o = [f'<path d="M{L} {Y(v):.1f}H{w - R}" stroke="{c["grid"]}"/>' + text(f"{v:g}", L - 10, Y(v) + 5, anchor="end") for v in yt]
        o += [text(f"{v:g}", X(v), B + 24, anchor="middle") for v in xt] + [text(yl, 6, 20, "ink"), text(xl, w - R, B + 46, "ink", anchor="end")]
        o += draw(X, Y, line, text, c, (L, R, T, B))
        svg = f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" role="img" font-family="{FONT}"><title>{title}</title><desc>{desc}</desc>{"".join(o)}</svg>'
        (ROOT / "docs" / f"{file}-{theme}.svg").write_text(svg, encoding="utf-8", newline="\n")


# 1. the plain and the final controller on the motor
t, A, C = np.arange(61) * 0.01, rising("piA_ref70_ts80"), rising("piC_ref70_ts80")
def motor(X, Y, line, text, c, box):
    dash = f'stroke="{c["mute"]}" stroke-width="1.5" stroke-dasharray="5 5"'
    o = [f'<path d="M{X(0):.1f} {Y(79.3):.1f}H{X(.6):.1f}" {dash}/>', f'<path d="M{X(.128):.1f} {box[2]}V{box[3]}" {dash}/>', text("target 0.128 s", X(.128) + 8, box[3] - 12)]
    for runs, col in ((A, "a"), (C, "b")):
        o += [line(t, r, col, 1.2, 'opacity=".45"') for r in runs] + [line(t, runs.mean(0), col, 3)]
    return o + [text("Plain PI", X(.185), Y(90.5), "ink", 18, weight=600), text("Final controller", X(.145), Y(66), "ink", 18, weight=600), text("requested speed, 79.3 rpm", X(.6), Y(79.3) + 24, anchor="end")]
chart("motor-step", 804, 400, "Motor speed after a step, plain and final controller", "Three recorded steps of each controller and their average. The plain PI controller overshoots to about 87 rpm. The final controller rises to 79 rpm with little overshoot.",
      (0, .6), (0, 100), np.arange(0, .61, .1).round(1), range(0, 101, 20), "seconds after the step", "Speed (rpm)", motor)

# 2. the curve that the linear model misses
M, S = mat("motor/results/static_map.mat")["M"], mat("motor/results/sysid_models.mat")["S"]
def curve(X, Y, line, text, c, box):
    dots = "".join(f'<circle cx="{X(p):.1f}" cy="{Y(v):.1f}" r="5" fill="{c["b"]}" stroke="{c["ring"]}" stroke-width="2"/>' for p, v in zip(M.pwm, M.rpm))
    return [line([0, 255], [0, 255 * S.K], "a", 2.6, 'stroke-dasharray="8 6"'), line(M.pwm, M.rpm, "b"), dots, text("Measured", X(112), Y(97), "ink", 18, "end", 600), text("Linear model", X(165), Y(57), "ink", 18, weight=600)]
chart("speed-curve", 804, 360, "Steady speed of the motor against PWM", "The motor does not move below PWM 50. At PWM 100 it already turns at 79.5 rpm, while the linear model predicts 44 rpm.",
      (0, 260), (0, 125), range(0, 251, 50), range(0, 121, 20), "PWM sent to the motor driver, 0 to 255", "Steady speed (rpm)", curve)

# 3. the antenna before and after compensation
s = np.linspace(0, 6, 1201)
def closed(K, zc, pc, zl, pl):
    c, den = 76.39437268, np.poly([0, -1.48, -150, -pc, -pl])
    num = c * K * np.poly([-zc, -zl])
    return lsim((num, np.polyadd(den, num)), np.ones_like(s), s)[1]
before, after = closed(6.4037, 1.48, 1.48, .05, .05), closed(42, 1.48, 4.2, .05, .0127)
assert abs(after.max() - 1.227) < .001 and abs(before.max() - 1.25) < .001
def antenna(X, Y, line, text, c, box):
    dash = f'stroke="{c["mute"]}" stroke-width="1.5" stroke-dasharray="5 5"'
    o = [f'<path d="M{box[0]} {Y(1.25):.1f}H{X(6):.1f}M{X(2):.1f} {box[2]}V{box[3]}" {dash}/>', text("25% overshoot", X(6), Y(1.25) - 8, anchor="end"), text("2 s", X(2) + 8, box[3] - 12)]
    return o + [line(s, before, "a"), line(s, after, "b", 3), text("Gain only", X(2.75), Y(1.13), "ink", 18, weight=600), text("Lag-lead", X(.1), Y(1.33), "ink", 18, weight=600)]
chart("antenna-step", 804, 360, "Antenna angle after a step, with a gain only and with the lag-lead compensator", "With a gain only the angle peaks at 1.25 rad after 1.9 s and settles after 4.7 s. With the compensator it peaks at 1.23 rad after 0.77 s and settles after 1.8 s.",
      (0, 6), (0, 1.5), range(7), (0, .5, 1, 1.5), "seconds after the step", "Angle (rad)", antenna)
print("docs:", ", ".join(sorted(p.name for p in (ROOT / "docs").glob("*.svg"))))
print("average of three steps: plain peak %.1f rpm, final peak %.1f rpm" % (A.mean(0).max(), C.mean(0).max()))

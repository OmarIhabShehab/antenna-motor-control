"""Independent cross-check of the CIE 318 project results.

This script recomputes the main numbers with Python (numpy, scipy and the
python-control package). It does not use any MATLAB/Octave code, so it is an
independent check of the values reported in results_log.txt.

Run:  pip install numpy scipy control
      python independent_check_python.py
"""
import numpy as np
import control as ct
from scipy.optimize import brentq

# ---------------- given data ----------------
V, n, K1, a, Ra, Ja, Da, Kb, Kt = 10, 1, 150, 150, 5, 0.05, 0.05, 1, 1
N1, N2, N3, JL, DL = 50, 250, 250, 5, 3
Kpot = V / (n * np.pi)
Kg = N1 / N2
Jm = Ja + JL * Kg**2
Dm = Da + DL * Kg**2
Km = Kt / (Ra * Jm)
am = (Dm + Kt * Kb / Ra) / Jm
c = Kpot * K1 * Km * Kg
c2 = Kpot * Km * Kg
s = ct.tf('s')


def zeta_os(os_pct):
    L = np.log(os_pct / 100)
    return -L / np.sqrt(np.pi**2 + L**2)


def metrics(T, tf_end):
    t = np.linspace(0, tf_end, int(tf_end / 0.0005) + 1)
    info = ct.step_info(T, T=t, SettlingTimeThreshold=0.02)
    return info['Overshoot'], info['PeakTime'], info['SettlingTime']


print("Q2  Kpot = %.4f  Jm = %.3f  Dm = %.3f  Km = %.4f  am = %.4f  Kg = %.2f  c = %.4f"
      % (Kpot, Jm, Dm, Km, am, Kg, c))

# Q4
Gw = K1 * Km * Kg / ((s + a) * (s + am))
wn = np.sqrt(a * am); z = (a + am) / (2 * wn)
print("Q4  wn = %.4f rad/s  zeta = %.4f  final value = %.5f rad/s per V" % (wn, z, K1*Km*Kg/(a*am)))

# Q5b
K = 1000
wn2 = np.sqrt(c2 * K); z2 = am / (2 * wn2)
OS, Tp, Ts = metrics(ct.feedback(c2 * K / (s * (s + am)), 1), 10)
print("Q5b wn = %.4f  zeta = %.5f  sim: OS = %.2f %%  Tp = %.4f s  Ts = %.3f s" % (wn2, z2, OS, Tp, Ts))
print("    full model poles at K = 1000:", np.round(ct.poles(ct.feedback(c*K/(s*(s+am)*(s+a)), 1)), 3))

# Q5c
z10 = zeta_os(10); K10 = (am / (2 * z10))**2 / c2
print("Q5c K = %.4f" % K10)

# Q6
print("Q6  Kmax = %.4f  w = %.4f rad/s" % ((a + am) * a * am / c, np.sqrt(a * am)))

# Q7
print("Q7  K for e_ramp = 0.1: %.4f" % (10 * a * am / c))

# Q8
z25 = zeta_os(25); th = np.arccos(z25)
d = np.exp(1j * (np.pi - th))
f = lambda r: np.angle(r*d) + np.angle(r*d + am) + np.angle(r*d + a) - np.pi
r = brentq(f, 1e-3, 100); sp = r * d
K8 = abs(sp) * abs(sp + am) * abs(sp + a) / c
OS, Tp, Ts = metrics(ct.feedback(c * K8 / (s * (s + am) * (s + a)), 1), 12)
print("Q8  s = %.4f + j%.4f  K = %.4f  sim: OS = %.2f %%  Tp = %.3f s  Ts = %.3f s" % (sp.real, sp.imag, K8, OS, Tp, Ts))

# Q9
G = c / (s * (s + am) * (s + a))
designs = {
    'hand': (48.2427, am, 4.1681, 0.10, 0.02947),
    'final': (42.0, am, 4.2, 0.05, 0.0127),
}
for name, (Kc, zc, pc, zl, pl) in designs.items():
    C = Kc * (s + zc) * (s + zl) / ((s + pc) * (s + pl))
    L = C * G
    T = ct.minreal(ct.feedback(L, 1), verbose=False)
    OS, Tp, Ts = metrics(T, 20)
    Kv = c * Kc * zc * zl / (am * a * pc * pl)
    gm, pm, _, _ = ct.margin(L)
    print("Q9  %-5s: OS = %.2f %%  Tp = %.3f s  Ts = %.3f s  Kv = %.3f  PM = %.2f deg  GM = %.2f dB"
          % (name, OS, Tp, Ts, Kv, pm, 20 * np.log10(gm)))

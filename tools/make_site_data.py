"""Write site/data.js from the recorded motor runs, so the web page needs no MATLAB files.

Run:  pip install scipy numpy
      python tools/make_site_data.py
"""
import json, pathlib
import numpy as np
from scipy.io import loadmat

ROOT = pathlib.Path(__file__).resolve().parent.parent
mat = lambda p: loadmat(ROOT / "motor" / p, squeeze_me=True, struct_as_record=False)
S, M = mat("results/sysid_models.mat")["S"], mat("results/static_map.mat")["M"]
CPR, TS = 11 * 4 * 44.3, 0.01
count = 60 / (CPR * TS)          # speed of one encoder count per sample [rpm]

motor = dict(Ts=TS, CPR=CPR, K=S.K, tau=S.tau, tauDown=S.op.tau, tauCoast=S.tauCoast, wmax=S.wmax_meas, TsOpen=S.Ts_ol,
             pwm=[0, *M.pwm.tolist()], rpm=[0, *np.maximum(M.rpm, 0).round(4).tolist()])
runs = []
for name in ("piA_ref70_ts80", "piA_ref50_ts80", "piA_ref90_ts80", "piAb_ref70_ts80", "piC_ref70_ts80",
             "piC_ref50_ts80", "piC_ref90_ts80", "piC_ref70_ts50", "piC_ref70_ts30"):
    D = mat(f"data/{name}.mat")["D"]
    steps = np.rint(D.rpm / count)
    ms = np.rint(D.t * 1000)     # the Arduino clock moves in steps of 1 ms, so a sample can be 1 ms early or late
    assert np.allclose(steps * count, D.rpm, atol=1e-3) and np.abs(np.diff(ms) - 10).max() <= 1
    c = D.cmd                    # the plain PI runs were recorded before the other options existed
    runs.append(dict(name=name, hi=float(c.hi), Kp=c.Kp, Ki=c.Ki, brake=bool(getattr(c, "bip", 0)),
                     uff=float(getattr(c, "uffHi", 0)), iband=float(getattr(c, "iband", 0)),
                     dt=np.diff(ms, prepend=0).astype(int).tolist(), counts=steps.astype(int).tolist(), u=np.rint(D.u).astype(int).tolist()))

out = "// Made by tools/make_site_data.py from motor/data and motor/results.\n"
out += f"export const motor = {json.dumps(motor)};\nexport const runs = {json.dumps(runs, separators=(',', ':'))};\n"
(ROOT / "site").mkdir(exist_ok=True)
(ROOT / "site" / "data.js").write_text(out, encoding="utf-8", newline="\n")
print("site/data.js", len(out) // 1024, "KB,", len(runs), "runs of", len(runs[0]["counts"]), "samples")

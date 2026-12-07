"""The browser simulator (docs/index.html) must match the Python model.

Runs the JavaScript core with Node.js on noise-free configurations, where both sides are
deterministic and must agree to 1e-4 (they agree to ~1e-7 in practice).
Skipped when Node.js is not installed.
"""
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from loslab import AxisParams, LQRController, sine
from loslab.realism import LAYERS, Realism
from loslab.realistic import (DiscreteLQG, DiscreteLQR, DiscretePID, NotchFiltered, rms_after,
                              simulate_realistic)

ROOT = Path(__file__).resolve().parents[1]
NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="Node.js not installed")

# noise-free layer combinations (L2 adds random sensor noise, so it is left out)
CASES = [[], ["L1"], ["L3"], ["L4"], ["L1", "L3", "L4"], ["L1", "L3", "L4", "L5"]]
NAME = {"L1": "L1 Actuator limits", "L3": "L3 500 Hz + delay", "L4": "L4 Friction + cable",
        "L5": "L5 Flexibility"}


def js_core() -> str:
    html = (ROOT / "docs" / "index.html").read_text(encoding="utf-8")
    return html.split("// <loslab-core>")[1].split("// </loslab-core>")[0]


def run_js(jobs):
    harness = js_core() + """
const jobs = %s, out = [];
for (const j of jobs) {
  const o = { L1: 0, L2: 0, L3: 0, L4: 0, L5: 0, bias: 0, flexFreq: 150, notch: j.notch };
  for (const k of j.layers) o[k] = 1;
  const wf = 2 * Math.PI * 2, wb = 10 * DEG;
  const base = t => [-wb / wf * Math.cos(wf * t) + wb / wf, wb * Math.sin(wf * t)];
  const a = makeAxis(o, j.ctrl, 1, t => 0.02 * Math.sin(wf * t), base);
  let s = 0, n = 0;
  for (let k = 0; k < 25000; k++) { a.step(2e-4); if (a.t >= 1 - 1e-9) { s += (a.los() / DEG) ** 2; n++; } }
  out.push(a.diverged ? null : Math.sqrt(s / n));
}
console.log(JSON.stringify({ out, tuned: TUNED }));
""" % json.dumps(jobs)
    r = subprocess.run([NODE, "-e", harness], capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def py_ctrl(name, c, notch):
    p = AxisParams()
    K = LQRController.design(p).K
    tuned = json.loads((ROOT / "results/tables/e7_tuned_params_constrained.json")
                       .read_text(encoding="utf-8"))
    if name == "lqr":
        inner = DiscreteLQR(K)
    elif name == "pid":
        inner = DiscretePID(K)
    elif name == "lqg":
        inner = DiscreteLQG(K, p, c)
    elif name == "pidT":
        inner = DiscretePID.from_gains(*tuned["PID"]["tuned"], u_max=0.025)
    else:  # lqgT
        x = tuned["LQG"]["tuned"]
        from loslab import LQRWeights
        Kt = LQRController.design(p, LQRWeights(Q=np.diag(x[:2]))).K
        inner = DiscreteLQG(Kt, p, c, dist_sigma=x[2], bias_rw=x[3])
    return NotchFiltered(inner, 150.0, zeta_p=1.5) if notch else inner


def test_js_tuned_parameters_match_e7():
    tuned = json.loads((ROOT / "results/tables/e7_tuned_params_constrained.json")
                       .read_text(encoding="utf-8"))
    js = run_js([])["tuned"]
    assert np.allclose([js["pid"]["kp"], js["pid"]["ki"], js["pid"]["kd"]],
                       tuned["PID"]["tuned"], rtol=1e-4)
    x = tuned["LQG"]["tuned"]
    from loslab import LQRWeights
    K = LQRController.design(AxisParams(), LQRWeights(Q=np.diag(x[:2]))).K.ravel()
    assert np.allclose(js["lqg"]["K"], K, rtol=1e-4)
    assert np.allclose([js["lqg"]["dist"], js["lqg"]["brw"]], x[2:], rtol=1e-4)


def test_js_matches_python():
    jobs = []
    for layers in CASES:
        for ctrl in ("lqr", "pid", "lqg", "pidT", "lqgT"):
            notch = ctrl.endswith("T") or "L5" in layers
            jobs.append({"layers": layers, "ctrl": ctrl, "notch": notch})
    js = run_js(jobs)["out"]
    bad = []
    for j, v_js in zip(jobs, js):
        c = Realism()
        for k in j["layers"]:
            c = c.__class__(**{**c.__dict__, **LAYERS[NAME[k]]})
        r = simulate_realistic(AxisParams(), c, py_ctrl(j["ctrl"], c, j["notch"]), sine(0.02, 2.0),
                               feed_applied=j["ctrl"].endswith("T"))
        v_py = rms_after(r)
        if v_js is None or abs(v_js - v_py) > 1e-4 * v_py:
            bad.append((j, v_js, v_py))
    assert not bad, bad

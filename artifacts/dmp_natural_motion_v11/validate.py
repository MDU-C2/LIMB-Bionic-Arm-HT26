# Christian
from aurora.simulation.dmp.v11 import ROOT, initialize, json, p, simulate, summarize

initialize()
state = p.saveState()
reports = []
for x, mu in [(0.110, 1.5), (0.108, 1.5), (0.112, 1.5), (0.110, 1.4), (0.110, 1.6), (0.110, 1.0)]:
    p.restoreState(state)
    trace = simulate(off=(-x, -0.006, -0.06), friction=mu)
    res = summarize(trace)
    print(x, mu, res["passed"], res["final_error_cm"], flush=True)
    reports.append(dict(offset=x, friction=mu, **res))
(ROOT / "cup" / "sensitivity.json").write_text(json.dumps(reports, indent=2))

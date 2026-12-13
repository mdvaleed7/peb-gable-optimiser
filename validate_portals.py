"""Optional live STAAD matrix. Run: python validate_portals.py NEW_OUTPUT_DIRECTORY."""
import copy
import csv
import json
import sys
from pathlib import Path

import numpy as np

import optimiser as o
from peb_frame_model import Plates, end_forces_to_stations


def scenarios():
    # Illustrative coefficients, NOT site design pressures.
    for span, live, sdl, speed in ((15, .75, .15, 44), (12, 1.5, .25, 33),
                                   (18, .75, .15, 50), (24, 1., .30, 39)):
        inp = copy.deepcopy(o.DEFAULT_INPUT)
        inp.update(name=f"P{span}", spans=[float(span)], eave_height=6.)
        inp["templates"]["raf_ext"] = dict(knots=[0, .5, 1], D=[700, 450, 450],
                                            plates=[[8, 250, 14], [6, 200, 10]])
        inp["templates"]["col_ext"] = dict(knots=[0, 1], D=[400, 700], plates=[[8, 250, 14]])
        inp["loads"].update(q_sdl_slope=sdl, q_ll_plan=live)
        cases = [dict(label="+X", walls=[.7, -.3], roof=[-.9, -.4])]
        if span != 15:
            cases.append(dict(label="-X", walls=[-.3, .7], roof=[-.4, -.9]))
        inp["wind"].update(Vb=speed, cases=cases, cpi=[.2] if span == 15 else [.2, -.2])
        yield inp


def reductions(inp, out):
    design = out["design"]
    groups = o.variables(inp, list(design), design)
    indices = o.encode(inp, design, groups)
    seen, feasible = set(), []
    for i, val in enumerate(indices):
        if not val:
            continue
        trial = indices.copy()
        trial[i] -= 1
        d = o.decode(inp, groups, trial, design)
        key = json.dumps(d, sort_keys=True)
        if key in seen:
            continue
        r = o.evaluate(inp, d)
        if r.get("error") or r["cost"] >= out["result"]["cost"] - 1e-6:
            continue
        seen.add(key)
        if r["ok"]:
            feasible.append(d)
    return len(seen), feasible


def dense_peak(inp, result, forces=None, intervals=120):
    """Separate station sampling check, same section equations. No crane or stiffeners."""
    mdl = result["model"]
    lengths = o.restraint_lengths(mdl, inp["restraint"]["fly_every"])
    peak = (0., 0, 0, 0.)
    for i, mid in enumerate(result["mids"]):
        m = mdl.mem_index[mid]
        actions = []
        for lc, ends in result["ends"].items():
            a, b = end_forces_to_stations(m, *(ends[i] if forces is None else forces[mid, lc]))
            actions.append([*a[1:], *b[1:]])
        n, v, moment, ne, ve, me = np.array(actions).T
        for t in np.linspace(0, 1, intervals + 1):
            grid = 1 - t if m["reversed"] else t
            D = (1 - grid) * m["D_a"] + grid * m["D_b"]
            cap = o.capacities(D, Plates(**m["plates"]), inp["fy"], *lengths[mid],
                               sway=mdl.lines[m["line"]]["type"] == "col")
            M = moment * (1 - t) + me * t + m["sign_ic"] * m["L"] * (v - ve) * t * (1 - t) / 2
            checks = o.ratios_v(cap, n * (1 - t) + ne * t, v * (1 - t) + ve * t, M)
            ratios = np.maximum.reduce(list(checks.values()))
            k = int(ratios.argmax())
            if not np.isfinite(ratios).all():
                raise ValueError(f"Nonfinite check in {mid}")
            peak = max(peak, (float(ratios[k]), mid, list(result["ends"])[k], float(grid)))
    return peak


def check_sampling(dest):
    data = json.loads(next(dest.glob("*_design.json")).read_text())
    inp = data["input"]
    r = o.evaluate(inp, data["design"])
    forces = o.parse_forces(next(dest.glob("*_ULS_PDELTA.ANL")).read_text(errors="ignore"))
    checks = dict(internal=dense_peak(inp, r), recheck=dense_peak(inp, r, forces))
    o.save_json(dest / "dense.json", checks)
    print(inp["name"], "dense peaks (including classification):", checks, flush=True)
    return all(check[0] <= inp["limits"]["dc_target"] for check in checks.values())


def run(inp, folder):
    out = o.optimise_verified(inp, folder, workers=1, log=lambda s: print(s, flush=True))
    v, r = out["verify"], out["result"]
    dest = v["files"]["ULS"].parent
    (dest / "report.txt").write_text(o.report(inp, out), encoding="utf-8")
    with (dest / "members.csv").open("w", newline="") as stream:
        w = csv.writer(stream)
        w.writerow(["member", "internal", "on_STAAD_forces", "check", "lc", "grid",
                    "STAAD", "clause", "STAAD_lc", "STAAD_status", "MTH1", "MTH2", "LX_m",
                    "single_LX_diagnostic", "single_LX_check", "single_LX_lc", "single_LX_grid", "absolute_gap"])
        for mid, code in sorted(v["staad_code"].items()):
            w.writerow([mid, r["welded_strength"][mid][0], *v["welded_strength"][mid],
                        code["ratio"], code["condition"], code["load"], code["status"],
                        v["staad_runs"][1][mid]["ratio"], v["staad_runs"][2][mid]["ratio"],
                        round(r["welded_lx"][mid], 3), *v["single_lx_strength"][mid],
                        abs(v["welded_strength"][mid][0] - code["ratio"])])
    n, lighter = reductions(inp, out)
    summary = dict(name=inp["name"], kg=r["weight"], trials=out["evals"], uls=len(r["ends"]),
                   passed=o._feasible(out), members=len(v["staad_code"]), failed=v["staad_fail"],
                   internal=max(r["welded_strength"].values()), recheck=max(v["welded_strength"].values()),
                   staad=v["staad_max"], moment_diff=v["force_diff"], warnings=v["pdelta_warnings"],
                   sls=max(row["ratio"] for row in v["rows"] if not row["member"] and row["lc"]),
                   reductions=n, internally_feasible=lighter)
    summary["sampling_pass"] = check_sampling(dest)
    summary["passed"] &= summary["sampling_pass"]
    summary["max_gap"] = max(abs(v["welded_strength"][mid][0] - code["ratio"])
                             for mid, code in v["staad_code"].items())
    o.save_json(folder / "summary.json", summary)
    print(summary, flush=True)
    return summary["passed"]


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    root.mkdir(parents=True, exist_ok=False)
    results = [run(inp, root / inp["name"]) for inp in scenarios()]
    sys.exit(0 if all(results) else 1)

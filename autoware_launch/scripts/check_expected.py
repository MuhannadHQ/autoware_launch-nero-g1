#!/usr/bin/env python3
"""Check a finished launch.log against config/nero/expected_modules.yaml (set runs, sims, a car start).

    python3 check_expected.py LAUNCH_LOG [--expected FILE] [--json]

Exit 0 = every expected module loaded (READY) and none failed before the stop; 1 = a module missing or failed;
2 = the log or the list cannot be read. A simulator launch has fewer modules than the car (no drivers, no cameras):
the modules it never starts are listed as "not in this launch" separately from real failures, so a set run can tell
a module that failed to load from one the sim does not launch.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from launchlog import read_events  # noqa: E402
from modcheck import Expected, ModuleCheck, short  # noqa: E402

DEFAULT = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "share", "autoware_launch", "config",
                       "nero", "expected_modules.yaml")


def check(launch_log: str, expected: Expected) -> dict:
    ev, (t0, t1, n), _ = read_events(launch_log)
    if t0 is None:
        raise ValueError(f"no timed lines in {launch_log}")
    mc = ModuleCheck(expected, t0)
    containers_seen = set()
    for e in ev:
        if e.kind == "loaded":
            containers_seen.add(e["container"].lstrip("/").rsplit("/", 1)[-1])
        if e.kind in ("user_stop", "signal_sent", "signal_got"):
            mc.feed(e)
            break
        mc.feed(e)
        mc.tick(e.t)
    end = (mc.stop_t or t1 or t0)
    mc.tick(max(end, t0 + expected.start_timeout_s) if mc.stop_t is None else end)
    st = mc.status()
    missing = mc.missing_nodes()
    # a node whose container never loaded anything in this launch: the launch does not have it (a sim, another kit)
    absent = [m for m in missing if expected.nodes[m].lstrip("/").rsplit("/", 1)[-1] not in containers_seen]
    real = [m for m in missing if m not in absent]
    failures = [f for f in st["failures"] if f["kind"] != "timeout"]
    ok = st["phase"] == "READY" or (not real and not failures and st["phase"] in ("READY", "STOPPING"))
    return {"launch_log": launch_log, "ok": ok and not failures and not real, "phase": st["phase"],
            "up": st["up"], "expected": st["expected"], "ready_after_s": (round(mc.t_ready - t0, 1) if mc.t_ready else None),
            "missing": [short(m) for m in real], "not_in_this_launch": [short(m) for m in absent],
            "failures": [{k: f.get(k) for k in ("kind", "module", "why", "during")} for f in failures],
            "warnings": [{k: w.get(k) for k in ("kind", "module", "why")} for w in st.get("warnings", [])][:20]}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("launch_log")
    ap.add_argument("--expected", default=DEFAULT)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    try:
        r = check(a.launch_log, Expected.load(a.expected))
    except (OSError, ValueError) as e:
        print(f"cannot check: {e}", file=sys.stderr)
        return 2
    if a.json:
        print(json.dumps(r, indent=1))
    else:
        print(f"{'OK' if r['ok'] else 'NOT OK'}: {r['phase']}, {r['up']} of {r['expected']} modules"
              + (f", all up {r['ready_after_s']} s after Launch" if r["ready_after_s"] else ""))
        for f in r["failures"]:
            print(f"  FAILED {f['kind']} {f['module']}: {f['why']}")
        for m in r["missing"]:
            print(f"  MISSING {m} (its container loaded other nodes)")
        if r["not_in_this_launch"]:
            print(f"  not in this launch ({len(r['not_in_this_launch'])}): {', '.join(r['not_in_this_launch'][:12])}"
                  + (" ..." if len(r["not_in_this_launch"]) > 12 else ""))
    return 0 if r["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

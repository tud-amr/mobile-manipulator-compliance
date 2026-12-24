"""Last lines of the demo: the pass criteria fixed before the first run, and the parts that work."""

import json
import os
import sys


def main() -> int:
    """Print both lines; exit code 0 if the working parts still work (STRICT=1: if all criteria are met)."""
    results = {}
    for name in ("sim_tests.json", "calibration.json"):
        with open(os.path.join(os.environ["OUT_DIR"], name)) as file:
            results.update(json.load(file))
    good = {name: value["pass"] for name, value in results.items() if name.startswith("C")}
    calibration = all(item["pass"] for item in results["rounds"])
    criteria = {
        "C1 gravity compensation": good["C1_gravity"],
        "C2 stiffness": good["C2_stiffness"],
        "C3 spring experiment": all(good[f"C3_{part}"] for part in ("a", "b", "c", "order")),
        "C4 guidance and tracking": all(ok for name, ok in good.items() if name.startswith("C4_")),
        "C5 calibration": calibration,
    }
    working = {
        "gravity compensation": good["C1_gravity"],
        "spring experiment": criteria["C3 spring experiment"],
        "guidance mode": all(good[f"C4_guidance_{heading}"] for heading in (0, 90, 180)),
    }
    met = sum(criteria.values())
    print("[demo] CRITERIA:", ", ".join(f"{k} {'PASS' if ok else 'FAIL'}" for k, ok in criteria.items()))
    print(f"[demo] CRITERIA MET: {met} of {len(criteria)} (see docker/REPLICATION_LOG.md for the others)")
    print("[demo] WORKING PARTS:", ", ".join(f"{k} {'PASS' if ok else 'FAIL'}" for k, ok in working.items()))
    strict = os.environ.get("STRICT") == "1"
    return 0 if all((criteria if strict else working).values()) else 1


if __name__ == "__main__":
    sys.exit(main())

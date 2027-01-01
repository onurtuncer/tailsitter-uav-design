#!/usr/bin/env python
"""Print the thrust-stand predictions, or turn a results file into configuration values.

python scripts/thrust_stand.py                  # the table of docs/detail-design/how-to-test-thrust.md
python scripts/thrust_stand.py results.csv      # columns T,Q,rpm,V,I,V0; last row full throttle at landing charge
"""
import csv
import json
import sys
from pathlib import Path

import yaml

from conceptual_design.detail.power import Drive, mission
from conceptual_design.detail.stand import limits, table, torque_gap, uncapped, updated

ROOT = Path(__file__).resolve().parents[1]


def main() -> None:
    c = yaml.safe_load((ROOT / "config" / "detail_design.yaml").read_text(encoding="utf-8"))
    M = json.loads((ROOT / "out" / "detail" / "summary.json").read_text(encoding="utf-8"))["M"]
    if len(sys.argv) == 1:
        lim = limits(c, M)
        print(table(c, M))
        print(f"\nLeast thrust at landing charge {lim['T_land']:.1f} N, most hover power {lim['P_hover']:.0f} W")
        u = uncapped(c)
        print(f"Full throttle on a full battery would draw {u['I_motor']:.0f} A at the motor; cap the throttle at {u['share']:.0%} there")
        return
    with open(sys.argv[1], encoding="utf-8", newline="") as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    k = updated(c, rows)
    p = k["power"]
    print("Put these in config/detail_design.yaml, under power:")
    print(yaml.safe_dump({"prop_test": p["prop_test"], "test_motor": p["test_motor"], "battery": {"R_cell": p["battery"]["R_cell"]}},
                         sort_keys=False, default_flow_style=None))
    print(f"Measured torque / torque from power: {torque_gap(k, rows):.2f} (expect 0.9 to 1.1)")
    print(f"Motor loss ratio: {Drive(k).loss_ratio:.2f}")
    for name, cc in (("before", c), ("after", k)):
        m = mission(cc, M)
        print(f"{name:7s} thrust/weight at landing {m['TW_land']:.2f}, hover {m['P_hover']:.0f} W, left after landing {m['soc_land']:.0%}, pack {m['T_batt']:.0f} C")


if __name__ == "__main__":
    main()

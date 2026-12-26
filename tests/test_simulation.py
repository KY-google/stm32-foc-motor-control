#!/usr/bin/env python3
"""Bounds check on the host simulation metrics.

Run directly or via `make test`.  The bounds are regression limits,
not targets: they catch controller changes that break the response
while leaving room for deliberate retuning.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))
from pmsm_sim import run_simulation, compute_metrics  # noqa: E402


def main():
    metrics = compute_metrics(run_simulation())
    checks = [
        ("step_rise_time_s", metrics["step_rise_time_s"] < 0.15),
        ("step_overshoot_pct", metrics["step_overshoot_pct"] < 3.0),
        ("step_settling_time_s",
         metrics["step_settling_time_s"] < 0.25),
        ("steady_state_error_rpm",
         metrics["steady_state_error_rpm"] < 2.0),
        ("peak_current_a", metrics["peak_current_a"] < 8.0),
        ("disturbance_max_dip_rpm",
         metrics["disturbance_max_dip_rpm"] < 60.0),
        ("disturbance_recovery_time_s",
         metrics["disturbance_recovery_time_s"] < 0.15),
        ("loaded_steady_error_rpm",
         metrics["loaded_steady_error_rpm"] < 2.0),
        ("step2_overshoot_pct", metrics["step2_overshoot_pct"] < 3.0),
        ("final_speed_rpm", abs(metrics["final_speed_rpm"] - 2200) < 5),
        ("max_id_a", metrics["max_id_a"] < 0.5),
    ]
    failed = [name for name, ok in checks if not ok]
    for name, ok in checks:
        print(f"{'ok  ' if ok else 'FAIL'} {name} = {metrics[name]}")
    if failed:
        print(f"{len(failed)} simulation checks failed")
        return 1
    print("all simulation checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())

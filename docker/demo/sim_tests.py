"""Simulation tests C1-C4: gravity compensation, stiffness, paper Fig. 13, guidance and tracking."""

from __future__ import annotations

import argparse
import csv
import json
import os
import tempfile
import time

import matplotlib.pyplot as plt
import numpy as np

from compliant_control.kinova.specifications import Position
from rig import Rig

KD = 40.0  # N/m, paper Section V-B and controller.py
# Paper, Experiment 2:
D_FREE, D_TARGET, D_ORIGIN, SPEED = 0.260, 0.315, 0.145, 0.101
SPRINGS = {"a": 10.0, "b": 40.0, "c": 120.0}
# From the vector data of Fig. 13: mean |r - 0.315| (mm) for |phi| < 30 deg, mean radius (m) at 70 deg
PAPER = {"a": (5.0, 0.297), "b": (4.4, 0.270), "c": (4.9, 0.230)}
BALANCE = {"a": 0.308, "b": 0.296, "c": 0.285}  # 40 N/m against the spring, static
LOADS = (1, 2, 3, -1, -2, -3)  # N
PAUSE = 2.0  # s at the ends of the half circle, as in target_mover.py


def gravity_compensation() -> dict:
    """C1: hold the arm with only the gravity current; without it the arm falls."""
    result = {}
    for name in ("compensated", "no_current"):
        rig = Rig()
        rig.start_current_mode()
        if name == "no_current":
            rig.state.ratios = np.zeros(6)
        x0, q0 = rig.ee.copy(), rig.state.kinova_feedback.q.copy()
        rig.run(10.0)
        result[name] = {
            "ee_drift_mm": 1e3 * np.linalg.norm(rig.ee - x0),
            "joint_drift_deg": np.rad2deg(np.abs(rig.state.kinova_feedback.q - q0).max()),
        }
        rig.close()
    good = result["compensated"]
    result["pass"] = bool(
        good["ee_drift_mm"] <= 10
        and good["joint_drift_deg"] <= 2
        and result["no_current"]["ee_drift_mm"] > 50
    )
    return result


def stiffness(
    friction_compensation: bool, order: tuple = LOADS, wait: float = 5.0, joint_friction: bool = True
) -> dict:
    """C2: deflection of the end-effector for static forces."""
    rig = Rig()
    if not joint_friction:
        rig.remove_joint_friction()
    toggles = ["arm", "null"] + (["fric"] if friction_compensation else [])
    rig.start_current_mode(*toggles)
    rig.target_base = rig.ee.copy()
    result = {}
    for axis, name in enumerate("xyz"):
        loads, shifts = [], []
        for load in order:
            goal = np.eye(3)[axis] * load
            for part in np.linspace(0, 1, 101)[1:]:
                rig.force = rig.rotation.T @ goal * part
                rig.run(0.01)
            rig.run(wait)
            samples = []
            rig.run(1.0, lambda: samples.append(rig.ee[axis]))
            loads.append(load)
            shifts.append(np.mean(samples) - rig.target_base[axis])
            rig.force = np.zeros(3)
            rig.run(4.0)
        slope = np.polyfit(shifts, loads, 1)[0]
        # The controller limits the error to 0.1 m, so beyond it the set stiffness does not apply:
        inside = np.abs(shifts) <= 0.1
        limited = np.polyfit(np.array(shifts)[inside], np.array(loads)[inside], 1)[0]
        result[name] = {
            "K_N_per_m": slope,
            "info_K_shifts_below_100mm": limited,
            "loads_N": loads,
            "shifts_mm": [1e3 * s for s in shifts],
        }
    rig.close()
    result["pass"] = bool(all(abs(result[n]["K_N_per_m"] / KD - 1) <= 0.25 for n in "xyz"))
    return result


def half_circles(label: str, stiffness_spring: float, writer: csv.writer) -> tuple[dict, np.ndarray]:
    """C3: one run of the paper's Experiment 2 with a virtual spring."""
    rig = Rig()
    rig.start_current_mode("arm", "null", "fric")
    start = rig.ee.copy()
    height = start[2]
    anchor = np.array([D_ORIGIN, 0.0])

    def spring(ee: np.ndarray) -> np.ndarray:
        offset = ee[:2] - anchor
        distance = np.linalg.norm(offset)
        pull = -stiffness_spring * max(distance - D_FREE, 0) * offset / distance
        return np.array([pull[0], pull[1], 0.0])

    def target(angle: float) -> np.ndarray:
        return np.array([D_TARGET * np.cos(angle), D_TARGET * np.sin(angle), height])

    def sweep(first: float, last: float) -> None:
        count = int(abs(last - first) * D_TARGET / SPEED / 0.01)
        for angle in np.linspace(first, last, count):
            rig.target_base = target(angle)
            rig.run(0.01)
            rows.append([rig.time, *rig.target_base, *rig.ee])

    rows = []
    for part in np.linspace(0, 1, 300):  # to the circle, then to its first end
        rig.target_base = start + part * (target(0.0) - start)
        rig.run(0.01)
    rig.spring = spring
    sweep(0.0, np.pi / 2)
    rig.run(PAUSE)
    rows = []
    side = 1
    for _ in range(4):
        sweep(side * np.pi / 2, -side * np.pi / 2)
        rig.run(PAUSE)
        side = -side
    rig.close()
    data = np.array(rows)
    writer.writerows([label, *np.round(row, 5)] for row in data)
    radius = np.hypot(data[:, 4], data[:, 5])
    angle = np.abs(np.rad2deg(np.arctan2(data[:, 5], data[:, 4])))
    free = 1e3 * np.abs(radius - D_TARGET)[angle < 30]
    error = 1e3 * np.linalg.norm(data[:, 4:7] - data[:, 1:4], axis=1)
    target_angle = np.abs(np.rad2deg(np.arctan2(data[:, 2], data[:, 1])))
    result = {
        "free_radial_error_mm": free.mean(),
        "free_radial_error_p95_mm": np.percentile(free, 95),
        "free_error_to_moving_target_mm": error[target_angle < 30].mean(),
        "radius_70deg_m": radius[(angle > 68) & (angle < 72)].mean(),
        "height_error_mm": 1e3 * np.abs(data[:, 6] - height).mean(),
        "start_radius_m": float(np.hypot(*start[:2])),
        "paper_free_error_mm": PAPER[label][0],
        "paper_radius_70deg_m": PAPER[label][1],
        "balance_radius_70deg_m": BALANCE[label],
    }
    result["pass"] = bool(
        result["free_radial_error_mm"] <= 7.5
        and abs(result["radius_70deg_m"] - BALANCE[label]) <= 0.015
    )
    return result, data


def base_mode(mode: str, heading_deg: float, newtons: float = 3.0) -> dict:
    """C4: push the end-effector for 5 s in guidance or tracking mode, then release it."""
    rig = Rig()
    rig.start_current_mode("arm", "null", "fric")
    if mode == "guidance":
        rig.target_base = rig.ee.copy()
    rig.run(1.0)
    rig.controller.toggle("base")
    rig.run(1.0)
    push = np.array([np.cos(np.deg2rad(heading_deg)), np.sin(np.deg2rad(heading_deg)), 0.0])
    begin = rig.sim.data.qpos[:2].copy()
    rig.force = newtons * push
    rig.run(5.0)
    moved = rig.sim.data.qpos[:2] - begin
    pushed_error = 1e3 * np.linalg.norm(rig.sim.end_effector - rig.sim.target)
    rig.force = np.zeros(3)
    rig.run(10.0)
    samples = []
    rig.run(
        1.0, lambda: samples.append(np.linalg.norm(rig.sim.end_effector - rig.sim.target))
    )
    speed = np.linalg.norm(rig.sim.data.qvel[:2])
    angle = np.rad2deg(np.arccos(np.clip(moved @ push[:2] / max(np.linalg.norm(moved), 1e-9), -1, 1)))
    result = {
        "base_shift_m": np.linalg.norm(moved),
        "angle_to_push_deg": angle,
        "ee_error_pushed_mm": pushed_error,
        "ee_error_released_mm": 1e3 * np.mean(samples),
        "base_speed_released_mm_s": 1e3 * speed,
    }
    rig.close()
    result["pass"] = bool(result["ee_error_released_mm"] <= 20)
    if mode == "guidance":
        result["pass"] &= bool(
            result["base_shift_m"] >= 0.10 and angle <= 30 and result["base_speed_released_mm_s"] < 10
        )
    return result


def plot(runs: dict, path: str) -> None:
    """The simulated counterpart of Fig. 13."""
    figure, axes = plt.subplots(1, 3, figsize=(12, 4), sharey=True)
    circle = np.linspace(0, 2 * np.pi, 200)
    for axis, (label, data) in zip(axes, runs.items()):
        axis.plot(data[:, 2], data[:, 1], color="tab:orange", label="target")
        axis.plot(data[:, 5], data[:, 4], color="tab:blue", lw=0.8, label="end-effector")
        axis.plot(
            D_FREE * np.sin(circle), D_ORIGIN + D_FREE * np.cos(circle), "k", lw=0.6, label="spring limit"
        )
        axis.set(title=f"({label}) spring {SPRINGS[label]:.0f} N/m", xlabel="y (m)", aspect="equal")
    axes[0].set_ylabel("x (m)")
    axes[0].legend(loc="lower center", fontsize=8)
    figure.savefig(path, dpi=120, bbox_inches="tight")


def main() -> None:
    """Run the selected tests."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--tests", default="C1,C2,C3,C4")
    tests = parser.parse_args().tests.split(",")
    out = os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="mmcompliance_")
    os.makedirs(out, exist_ok=True)
    print(f"[demo] preferred position {Position.pref.position}, output in {out}")
    results, begin = {}, time.time()
    if "C1" in tests:
        results["C1_gravity"] = gravity_compensation()
    if "C2" in tests:
        results["C2_stiffness"] = stiffness(True)
        results["C2_info_no_friction_compensation"] = stiffness(False)
    if "C3" in tests:
        runs = {}
        with open(os.path.join(out, "fig13_sim.csv"), "w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["run", "t", "tx", "ty", "tz", "x", "y", "z"])
            for label, value in SPRINGS.items():
                results[f"C3_{label}"], runs[label] = half_circles(label, value, writer)
        radii = [results[f"C3_{label}"]["radius_70deg_m"] for label in SPRINGS]
        results["C3_order"] = {"radii_m": radii, "pass": bool(radii[0] > radii[1] > radii[2])}
        plot(runs, os.path.join(out, "fig13_sim.png"))
    if "C4" in tests:
        for heading in (0, 90, 180):
            results[f"C4_guidance_{heading}"] = base_mode("guidance", heading)
            results[f"C4_tracking_{heading}"] = base_mode("tracking", heading)
    failed = [k for k, v in results.items() if not v["pass"] and "info" not in k]
    for key, value in results.items():
        print(f"[demo] {key}: {json.dumps(value, default=lambda v: round(float(v), 4))}")
    with open(os.path.join(out, "sim_tests.json"), "w") as file:
        json.dump(results, file, indent=1, default=float)
    print(f"[demo] wall time {time.time() - begin:.0f} s")
    print(f"[demo] SIM: {'PASS' if not failed else 'FAIL ' + ','.join(failed)}")
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()

"""Test C5: the authors' calibration (paper Section IV-A) against the known MuJoCo model.

Runs the authors' real-time threads. The MuJoCo model has current = torque (ratio 1.0), 0.2 Nm of
friction in every joint and the manufacturer's centres of mass; the calibration starts from the
centres of mass in GEN3-LITE.urdf, which the authors identified on their real arm.
"""

from __future__ import annotations

import json
import os
import time
from threading import Thread

import mujoco
import numpy as np

from compliant_control.control.calibration import Calibration
from compliant_control.control.state import State
from compliant_control.kinova.kortex_client_simulation import KortexClientSimulation
from compliant_control.mujoco.simulation import Simulation
from headless import disable_viewer

# Order of the values in Calibration.calibrate_lag(): (name, body, axis)
COMS = [
    ("uw-y", "UPPER_WRIST", 1),
    ("lw-y", "LOWER_WRIST", 1),
    ("fa-x", "FOREARM", 0),
    ("ua-x", "ARM", 0),
    ("uw-x", "UPPER_WRIST", 0),
    ("uw-z", "UPPER_WRIST", 2),
    ("lw-x", "LOWER_WRIST", 0),
]
# Joints 4, 3 and 2 with the arm poses of calibrate_lag(); calibrate_all() only does joint 1:
EXTRA = {4: {}, 3: {2: 90}, 2: {3: 90}}


def extra_joints(calibration: Calibration) -> dict:
    """Ratio and friction of the joints that the paper also calibrates."""
    values = {}
    for joint, pose in EXTRA.items():
        start, end = calibration.define_start_and_end(joint)
        for index, angle in pose.items():
            start[index] = end[index] = angle
        q, _, torque = calibration.record_back_and_forth(joint, start, end)
        values[joint] = [float(v) for v in calibration.estimate_ratio_and_friction(joint, q, torque)]
    return values


def main() -> int:
    """Run the calibration rounds; returns the exit code."""
    disable_viewer()
    state = State(simulate=True)
    simulation = Simulation(state)
    kinova = KortexClientSimulation(state, simulation)
    kinova.start_in_new_thread()
    Thread(target=simulation.start).start()
    time.sleep(3)
    truth = [
        1e3 * simulation.model.body_ipos[
            mujoco.mj_name2id(simulation.model, mujoco.mjtObj.mjOBJ_BODY, body)
        ][axis]
        for _, body, axis in COMS
    ]
    passed = True
    rounds = []
    for number in range(int(os.environ.get("ROUNDS", "1"))):
        published = []
        calibration = Calibration(state, kinova, published.append)
        initial = [
            1e3 * calibration.robot.model.inertias[link].lever[axis]
            for link, axis in zip([5, 4, 3, 2, 5, 5, 4], [1, 1, 0, 0, 0, 2, 0])
        ]
        wall, simulated = time.time(), simulation.data.time
        calibration.calibrate_all()
        others = extra_joints(calibration)
        factor = (simulation.data.time - simulated) / (time.time() - wall)
        coms, (ratio, friction), frictions = published
        coms = [1e3 * value for value in coms]
        for (name, _, _), first, found, real in zip(COMS, initial, coms, truth):
            print(f"[demo] C5 {name}: start {first:.1f}, calibrated {found:.1f}, model {real:.1f} mm")
        good = (
            abs(ratio - 1) <= 0.05
            and abs(friction - 0.2) <= 0.05
            and np.abs(np.subtract(coms, truth)).max() <= 4
        )
        passed &= bool(good)
        rounds.append(
            {
                "com_mm": dict(zip([c[0] for c in COMS], coms)),
                "joint1_ratio": ratio,
                "joint1_friction": friction,
                "friction_0_5": frictions,
                "info_ratio_friction_4_3_2": others,
                "real_time_factor": factor,
                "client_rate_hz": kinova.rate_counter.rate,
                "pass": bool(good),
            }
        )
        print(f"[demo] C5 round {number}: {json.dumps(rounds[-1], default=float)}")
    if os.environ.get("OUT_DIR"):
        with open(os.path.join(os.environ["OUT_DIR"], "calibration.json"), "w") as file:
            json.dump({"model_com_mm": truth, "rounds": rounds}, file, indent=1, default=float)
    print(f"[demo] CALIBRATION: {'PASS' if passed else 'FAIL'}", flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    CODE = main()
    os._exit(CODE)  # the authors' rate counter threads never end

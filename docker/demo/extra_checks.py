"""Why C2, C4 and C5 are not fully met: the extra runs of docker/REPLICATION_LOG.md. Not part of the demo.

    python3 docker/demo/extra_checks.py [stiffness] [push] [rounds] [joint5]
"""

from __future__ import annotations

import os
import sys
import time
from threading import Thread

import mujoco
import numpy as np

import compliant_control.kinova.kortex_client_simulation as client_module
from calibration_test import COMS
from compliant_control.control.calibration import Calibration
from compliant_control.control.state import State
from compliant_control.mujoco.simulation import Simulation
from headless import disable_viewer
from sim_tests import LOADS, base_mode, stiffness


def show(name: str, result: dict) -> None:
    """One line for a stiffness test."""
    values = {axis: round(float(result[axis]["K_N_per_m"]), 1) for axis in "xyz"}
    inside = {axis: round(float(result[axis]["info_K_shifts_below_100mm"]), 1) for axis in "xyz"}
    print(f"[extra] stiffness (N/m), {name}: {values}, only shifts below 0.1 m: {inside}", flush=True)


def check_stiffness() -> None:
    """The test C2 without joint friction, in the reverse order and with a longer waiting time."""
    show("no joint friction", stiffness(False, joint_friction=False))
    show("as in C2", stiffness(True))
    show("reverse order of the loads", stiffness(True, order=LOADS[::-1]))
    show("waiting 20 s", stiffness(True, wait=20.0))


def check_push() -> None:
    """Tracking mode after a forward push of different size."""
    for newtons in (1.0, 2.0, 2.5, 3.0):
        result = base_mode("tracking", 0, newtons)
        print(
            f"[extra] tracking, forward push {newtons} N: error {result['ee_error_pushed_mm']:.0f} mm at the"
            f" end of the push, {result['ee_error_released_mm']:.1f} mm 10-11 s after the release",
            flush=True,
        )


def real_time_arm(armature: float = 0.0) -> tuple[Calibration, Simulation, client_module.KortexClientSimulation]:
    """The authors' threads; optionally with an armature for joint 5, as the other joints have."""
    client_module.time = time  # rig.py replaces it by simulated time
    state = State(simulate=True)
    simulation = Simulation(state)
    if armature:
        model = simulation.model
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "Kinova_5")
        model.dof_armature[model.jnt_dofadr[joint]] = armature
        mujoco.mj_setConst(model, mujoco.MjData(model))
    kinova = client_module.KortexClientSimulation(state, simulation)
    kinova.start_in_new_thread()
    Thread(target=simulation.start).start()
    time.sleep(3)
    calibration = Calibration(state, kinova, lambda values: None)
    calibration.log = lambda message: None
    return calibration, simulation, kinova


def stop(simulation: Simulation, kinova: client_module.KortexClientSimulation) -> None:
    """End the threads of one test."""
    simulation.active = kinova.active = False
    time.sleep(1.5)


def check_rounds() -> None:
    """Six successive rounds of calibrate_lag(), as calibrate_all() does with N = 6."""
    calibration, simulation, kinova = real_time_arm()
    model = simulation.model
    names = [name for name, _, _ in COMS]
    truth = [
        model.body_ipos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)][axis]
        for _, body, axis in COMS
    ]
    print("[extra] centres of mass (mm)", names, "simulated:", np.round(1e3 * np.array(truth), 1))
    for number in range(6):
        values = 1e3 * np.array(calibration.calibrate_lag())
        print(f"[extra] successive round {number + 1}:", np.round(values, 1), flush=True)
    stop(simulation, kinova)


def check_joint5() -> None:
    """Friction of joint 5 (simulated: 0.2 Nm) with and without an armature."""
    for armature in (0.0, 0.0002, 0.001):
        calibration, simulation, kinova = real_time_arm(armature)
        start, end = calibration.define_start_and_end(5)
        q, _, torque = calibration.record_back_and_forth(5, start, end)
        friction = calibration.estimate_friction(5, 1.0, q, torque)
        print(f"[extra] joint 5, armature {armature} kg m2: friction {friction:.3f} Nm", flush=True)
        stop(simulation, kinova)


CHECKS = {"stiffness": check_stiffness, "push": check_push, "rounds": check_rounds, "joint5": check_joint5}

if __name__ == "__main__":
    disable_viewer()
    for choice in sys.argv[1:] or CHECKS:
        CHECKS[choice]()
    os._exit(0)  # the authors' rate counter threads never end

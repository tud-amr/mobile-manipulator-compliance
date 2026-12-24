"""The authors' simulation, client and controller, stepped in simulated time without a window.

The authors run the MuJoCo loop, the robot client (1200 Hz), the controller (1000 Hz) and the Dingo
driver (100 Hz) in separate threads that sleep in real time. Here the bodies of the same loops are
called one after the other for every 2 ms step of the simulation, so that the result does not depend
on the load of the computer. No gain, model or control law is changed.
"""

from __future__ import annotations

from types import SimpleNamespace

import mujoco
import numpy as np

import compliant_control.kinova.kortex_client_simulation as client_module
from compliant_control.control.state import State
from compliant_control.dingo.dingo_driver_simulation import DingoDriverSimulation
from compliant_control.mujoco.simulation import Simulation
from compliant_control.mujoco.visualization import quat_rot_matrix

DINGO_EVERY = 5  # simulation steps of 2 ms: 100 Hz


class Rig:
    """The mobile manipulator in simulated time."""

    def __init__(self) -> None:
        self.state = State(simulate=True)
        self.sim = Simulation(self.state)
        self.dt = self.sim.model.opt.timestep
        self.steps = 0
        self.target_base = None  # target fixed in the arm frame, or None (fixed in the world)
        self.force = np.zeros(3)  # external force on the end-effector, world frame
        self.spring = None  # function: end-effector position in the arm frame -> force
        self.kinova = client_module.KortexClientSimulation(self.state, self.sim)
        self.kinova.log = lambda msg: None
        self.controller = self.state.controller
        # The controller is called from step() and not from its own real-time thread:
        self.controller.start_control_loop = lambda: setattr(self.controller, "active", True)
        self.dingo = DingoDriverSimulation(self.state, self.sim)
        self.dingo.active = False  # ends its real-time thread; step() calls it
        # time.sleep() in the authors' joint moves advances the simulation:
        client_module.time = SimpleNamespace(sleep=self.run)
        self.ee_body = mujoco.mj_name2id(
            self.sim.model, mujoco.mjtObj.mjOBJ_BODY, "GRIPPER_FRAME"
        )

    @property
    def time(self) -> float:
        """Simulated time in seconds."""
        return self.sim.data.time

    @property
    def rotation(self) -> np.ndarray:
        """Rotation matrix from the world to the arm frame."""
        return quat_rot_matrix(*self.sim.orientation_arm)

    @property
    def ee(self) -> np.ndarray:
        """True end-effector position in the arm frame (MuJoCo site)."""
        return self.rotation @ (self.sim.end_effector - self.sim.origin_arm)

    def apply_force(self) -> None:
        """Apply the external force at the end-effector point."""
        force = self.force.copy()
        if self.spring is not None:
            force += self.rotation.T @ self.spring(self.ee)
        arm = self.sim.end_effector - self.sim.data.xipos[self.ee_body]
        self.sim.data.xfrc_applied[self.ee_body, :3] = force
        self.sim.data.xfrc_applied[self.ee_body, 3:] = np.cross(arm, force)

    def step(self) -> None:
        """One simulation step with the bodies of the authors' loops."""
        self.kinova._refresh()
        self.kinova.update_state()
        if self.kinova.mode == "LLC_task":
            self.controller.update_command()
            self.kinova.set_command(self.controller.joint_commands)
        if self.steps % DINGO_EVERY == 0:
            self.dingo.update()
            self.dingo.command()
        if self.target_base is not None:
            self.sim.update_target(self.sim.origin_arm + self.rotation.T @ self.target_base)
        self.apply_force()
        self.sim.step()
        self.steps += 1

    def run(self, duration: float, callback: callable = None) -> None:
        """Advance the simulation (at least one step)."""
        for _ in range(max(1, round(duration / self.dt))):
            self.step()
            if callback is not None:
                callback()

    def reset_target(self) -> None:
        """What the button Start LLC Task does with the target."""
        self.target_base = None
        self.sim.reset_target()
        self.state.target = self.state.x

    def start_current_mode(self, *toggles: str) -> None:
        """The buttons Pref, Start LLC, Start LLC Task and the given check boxes."""
        self.run(1.0)
        self.kinova.pref()
        self.kinova.start_LLC()
        self.reset_target()
        self.kinova.connect_LLC()
        self.reset_target()
        for name in toggles:
            self.controller.toggle(name)

    def remove_joint_friction(self) -> None:
        """Only for a diagnosis: arm joints without friction in the simulator."""
        model = self.sim.model
        for joint in range(6):
            index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"Kinova_{joint}")
            model.dof_frictionloss[model.jnt_dofadr[index]] = 0

    def close(self) -> None:
        """Stop the counter threads."""
        for part in (self.kinova, self.controller, self.dingo):
            part.rate_counter.stop_loop()

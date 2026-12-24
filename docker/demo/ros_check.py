"""Press the buttons of the authors' user interface over ROS and measure the simulated arm."""

from __future__ import annotations

import sys

import numpy as np
import rospy
from user_interface_msg.msg import Record, Ucmd, Ufdbk, Ustate


class Check:
    """Sends /command and listens to /record, /feedback and /state."""

    def __init__(self) -> None:
        rospy.init_node("ros_check")
        self.records, self.rates, self.state = [], [], None
        self.command = rospy.Publisher("/command", Ucmd, queue_size=10)
        rospy.Subscriber("/record", Record, self.on_record)
        rospy.Subscriber("/feedback", Ufdbk, self.on_feedback)
        rospy.Subscriber("/state", Ustate, self.on_state)

    def on_record(self, msg: Record) -> None:
        """Keep the end-effector and the target, both in the arm frame."""
        self.records.append([*msg.pos_x, *msg.relative_target])

    def on_feedback(self, msg: Ufdbk) -> None:
        """Keep the loop rates."""
        self.rates.append([msg.kinova_rate, msg.controller_rate, msg.dingo_rate])

    def on_state(self, msg: Ustate) -> None:
        """Keep the last state."""
        self.state = msg

    def press(self, name: str, wait: float = 1.0) -> None:
        """Press a button."""
        self.command.publish(Ucmd(command=name))
        rospy.sleep(wait)

    def measure(self, duration: float) -> np.ndarray:
        """Record for some seconds."""
        self.records = []
        rospy.sleep(duration)
        return np.array(self.records)

    def run(self) -> bool:
        """README steps 1-5."""
        rospy.wait_for_message("/feedback", Ufdbk, timeout=90)
        rospy.sleep(5)
        self.press("Refresh")
        print("[ros] modes at start:", self.state.mode, self.state.servoing_mode)
        self.press("Start LLC")
        self.press("Start LLC Task", 2)
        modes = list(self.state.mode)
        print("[ros] modes in low-level control:", modes, self.state.servoing_mode)
        hold = self.measure(10)
        drift = 1e3 * np.linalg.norm(hold[-1, :3] - hold[0, :3])
        for name in ("arm", "null", "fric"):
            self.press(name)
        self.press("Automove", 0.5)
        track = self.measure(8)
        self.press("Automove", 3)
        error = 1e3 * np.linalg.norm(track[:, :3] - track[:, 3:], axis=1)
        path = np.linalg.norm(np.diff(track[:, 3:], axis=0), axis=1).sum()
        rest = self.measure(1)
        rest_error = 1e3 * np.linalg.norm(rest[:, :3] - rest[:, 3:], axis=1).mean()
        self.press("Stop LLC Task")
        self.press("Stop LLC")
        print("[ros] modes at end:", self.state.mode, self.state.servoing_mode)
        print("[ros] mean rates (arm client, controller, base):", np.mean(self.rates[-1000:], axis=0).round())
        print(f"[ros] gravity compensation: end-effector drift {drift:.1f} mm in 10 s")
        print(f"[ros] impedance control, target path {path:.2f} m in 8 s: mean error {error.mean():.1f} mm,")
        print(f"[ros] {rest_error:.1f} mm after the target stops")
        return modes[:5] == ["CURRENT"] * 5 and drift <= 10 and error.mean() <= 20


if __name__ == "__main__":
    GOOD = Check().run()
    print(f"[ros] RESULT: {'PASS' if GOOD else 'FAIL'}", flush=True)
    sys.exit(0 if GOOD else 1)

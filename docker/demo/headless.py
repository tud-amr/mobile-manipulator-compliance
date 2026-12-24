"""Replace the MuJoCo viewer window by nothing; the authors' simulation loop is unchanged."""

import mujoco.viewer

from compliant_control.mujoco.visualization import Visualization


class NoViewer:
    """Stands for the handle of the passive viewer."""

    def sync(self) -> None:
        """Nothing to draw."""


def disable_viewer() -> None:
    """Let Visualization.start() run without a display."""
    mujoco.viewer.launch_passive = lambda *args, **kwargs: NoViewer()
    Visualization.load_window_commands = lambda self: None

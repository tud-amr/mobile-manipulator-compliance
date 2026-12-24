"""The authors' control_interface_node (simulation) without the viewer window."""

import runpy
from pathlib import Path

from headless import disable_viewer

NODE = "ros/noetic/src/control_interface/control_interface/control_interface_node.py"

if __name__ == "__main__":
    disable_viewer()
    runpy.run_path(str(Path(__file__).resolve().parents[2] / NODE), run_name="__main__")

#!/bin/bash
# The authors' "roslaunch launcher simulation.launch" (MuJoCo viewer and DearPyGui window) on a
# virtual display with software rendering; ros_check.py sends the commands of the buttons.
# With WINDOWS=0 only the control node runs, without windows (the loops are faster).
here="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/noetic/setup.bash
source "$here/../../ros/noetic/devel/setup.bash"
if [ "${WINDOWS:-1}" = 1 ]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    xvfb-run -a -s "-screen 0 1280x720x24 +extension GLX" roslaunch launcher simulation.launch &
    core=
else
    roscore &
    core=$!
    sleep 5
    python3 "$here/headless_node.py" --simulate &
fi
launch=$!
sleep 10
python3 "$here/ros_check.py"
status=$?
kill -INT "$launch"
sleep 5
pkill -P "$launch" 2>/dev/null
kill "$launch" $core 2>/dev/null
exit $status

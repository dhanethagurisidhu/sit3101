#!/bin/bash
set -eo pipefail

HW_PACKAGE="${HW_PACKAGE:-homework7}"
HW_LAUNCH="${HW_LAUNCH:-hw7.launch}"
VEHICLE_NAME="${VEHICLE_NAME:-reaper}"
ROS_MASTER_URI="${ROS_MASTER_URI:-http://${VEHICLE_NAME}.local:11311}"
export VEHICLE_NAME
export ROS_MASTER_URI
STARTUP_WAIT="${STARTUP_WAIT:-2}"
DEMO_TIMEOUT="${DEMO_TIMEOUT:-60}"
LANE_FOLLOWING_PID=""
FSM_MODE_KEEPALIVE_PID=""

source /environment.sh

if [[ -f /code/catkin_ws/devel/setup.bash ]]; then
    source /code/catkin_ws/devel/setup.bash
fi

export ROS_PACKAGE_PATH="/code/catkin_ws/src/sit3101/packages:/code/catkin_ws/src/sit3101/eece5560/packages:${ROS_PACKAGE_PATH:-}"
rospack profile >/dev/null 2>&1 || true

ensure_camera_extrinsic() {
    local calibration_dir="/data/config/calibrations/camera_extrinsic"
    local default_file="${calibration_dir}/default.yaml"
    local vehicle_file="${calibration_dir}/${VEHICLE_NAME}.yaml"

    mkdir -p "$calibration_dir"

    if [[ ! -s "$default_file" ]]; then
        cat >"$default_file" <<'YAML'
homography: [-4.89775e-05, -0.0002150858, -0.1818273, 0.00099274, 1.202336e-06, -0.3280241, -0.0004281805, -0.007185673, 1]
YAML
    fi

    if [[ ! -s "$vehicle_file" ]]; then
        cp "$default_file" "$vehicle_file"
    fi
}

ensure_camera_extrinsic

dt-launchfile-init

set_fsm_state() {
    local target_state="$1"
    local duration="${2:-1.0}"

    python3 - "$VEHICLE_NAME" "$target_state" "$duration" <<'PY'
import sys
import time

import rospy
from duckietown_msgs.msg import FSMState

vehicle_name, target_state, duration = sys.argv[1], sys.argv[2], float(sys.argv[3])

rospy.init_node("hw7_fsm_mode_publisher", anonymous=True, disable_signals=True)
publisher = rospy.Publisher(
    f"/{vehicle_name}/fsm_node/mode",
    FSMState,
    queue_size=1,
    latch=True,
)

deadline = time.time() + duration
rate = rospy.Rate(10)

while time.time() < deadline and not rospy.is_shutdown():
    msg = FSMState()
    msg.header.stamp = rospy.Time.now()
    msg.state = target_state
    publisher.publish(msg)
    rate.sleep()
PY

    echo "FSM mode published as ${target_state}."
}

start_fsm_mode_keepalive() {
    local target_state="$1"

    set_fsm_state "$target_state" "$DEMO_TIMEOUT" &
    FSM_MODE_KEEPALIVE_PID=$!
}

publish_zero_commands() {
    local attempt

    for attempt in 1 2 3 4 5; do
        timeout 3 rostopic pub -1 "/${VEHICLE_NAME}/car_cmd_switch_node/cmd" \
            duckietown_msgs/Twist2DStamped \
            "{header: {stamp: now, frame_id: ''}, v: 0.0, omega: 0.0}" \
            >/dev/null 2>&1 || true
        sleep 0.05
    done
}

cleanup() {
    if [[ -n "$FSM_MODE_KEEPALIVE_PID" ]] && kill -0 "$FSM_MODE_KEEPALIVE_PID" >/dev/null 2>&1; then
        kill "$FSM_MODE_KEEPALIVE_PID" >/dev/null 2>&1 || true
        wait "$FSM_MODE_KEEPALIVE_PID" 2>/dev/null || true
    fi

    publish_zero_commands
    set_fsm_state "NORMAL_JOYSTICK_CONTROL" >/dev/null 2>&1 || true

    if [[ -n "$LANE_FOLLOWING_PID" ]] && kill -0 "$LANE_FOLLOWING_PID" >/dev/null 2>&1; then
        kill "$LANE_FOLLOWING_PID" >/dev/null 2>&1 || true
        wait "$LANE_FOLLOWING_PID" 2>/dev/null || true
    fi

    publish_zero_commands
}

if ! rospack find "$HW_PACKAGE" >/dev/null 2>&1; then
    echo "ROS package '${HW_PACKAGE}' was not found." >&2
    exit 1
fi

if [[ "${DRY_RUN:-0}" == "1" ]]; then
    echo "ROS_MASTER_URI=${ROS_MASTER_URI}"
    rosnode list | grep -E "^/${VEHICLE_NAME}/(anti_instagram|camera|car_cmd|fsm|ground|kinematics|lane|line|wheels)" | sort || true
    rostopic list | grep -E "^/${VEHICLE_NAME}/(camera_node/image/compressed|wheels_driver_node/wheels_cmd|car_cmd_switch_node/cmd|fsm_node/mode)" | sort || true
    exit 0
fi

wait_for_topic() {
    local topic="$1"
    local label="$2"
    local attempt

    for attempt in {1..20}; do
        if timeout 3 rostopic list >/tmp/hw7_topics.log 2>/tmp/hw7_topics.err \
            && grep -Fxq "$topic" /tmp/hw7_topics.log; then
            return 0
        fi
        sleep 0.5
    done

    echo "Missing ${label}: ${topic}" >&2
    cat /tmp/hw7_topics.err >&2 2>/dev/null || true
    return 1
}

wait_for_camera_frame() {
    local topic="/${VEHICLE_NAME}/camera_node/image/compressed"

    if timeout 10 rostopic echo -n 1 "${topic}/header" >/tmp/hw7_camera_frame.log 2>&1; then
        return 0
    fi

    echo "Camera topic exists but no image frame arrived: ${topic}" >&2
    cat /tmp/hw7_camera_frame.log >&2 2>/dev/null || true
    return 1
}

check_required_robot_io() {
    local missing=0

    wait_for_topic "/${VEHICLE_NAME}/camera_node/image/compressed" "camera topic" || missing=1
    wait_for_topic "/${VEHICLE_NAME}/wheels_driver_node/wheels_cmd" "wheel-driver topic" || missing=1

    if [[ "$missing" == "0" ]]; then
        wait_for_camera_frame || missing=1
    fi

    if [[ "$missing" == "1" ]]; then
        echo "Duckiebot base stack is not ready for ${VEHICLE_NAME}; reboot/power-cycle the robot if the camera is stuck." >&2
        exit 2
    fi
}

if [[ "${CHECK_HARDWARE:-1}" == "1" ]]; then
    check_required_robot_io
fi

if [[ "${PREFLIGHT_ONLY:-0}" == "1" ]]; then
    echo "7.1P preflight OK for ${VEHICLE_NAME} at ${ROS_MASTER_URI}."
    exit 0
fi

trap cleanup EXIT

roslaunch "$HW_PACKAGE" "$HW_LAUNCH" veh:="${VEHICLE_NAME}" \
    >/tmp/hw7_lane_following.log 2>&1 &
LANE_FOLLOWING_PID=$!

sleep "$STARTUP_WAIT"

if ! kill -0 "$LANE_FOLLOWING_PID" >/dev/null 2>&1; then
    echo "Lane-following launch exited before the demo started." >&2
    cat /tmp/hw7_lane_following.log >&2 || true
    exit 1
fi

if ! set_fsm_state "LANE_FOLLOWING" "1.5"; then
    cat /tmp/hw7_lane_following.log >&2 || true
    exit 1
fi

start_fsm_mode_keepalive "LANE_FOLLOWING"

sleep "$DEMO_TIMEOUT"

cleanup
trap - EXIT
echo "7.1P lane-following run finished; returned to NORMAL_JOYSTICK_CONTROL."

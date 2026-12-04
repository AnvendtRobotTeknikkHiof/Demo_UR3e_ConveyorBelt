"""List the Omron tray waypoints or move UR3 #2 above one selected slot."""

import argparse

from station2.config import OMRON_ABOVE_M, ROBOT_IP
from station2.station2 import ROBOT_ON, SAFETY_NORMAL, STOPPED, load_poses


def tray_waypoints(poses):
    origin = poses["omron_origin"]["tcp"]
    row_end = poses["omron_row_end"]["tcp"]
    col_end = poses["omron_col_end"]["tcp"]
    fourth = [row_end[i] + col_end[i] - origin[i] for i in range(3)]

    # Same slot order and common tool orientation as station2/robot.script.
    return {
        "omron_origin": origin,
        "omron_col_end": col_end[:3] + origin[3:],
        "omron_row_end": row_end[:3] + origin[3:],
        "omron_fourth": fourth + origin[3:],
    }


def above(pose):
    return [pose[0], pose[1], pose[2] + OMRON_ABOVE_M, *pose[3:]]


def move_above(target, waypoints, tcp_offset):
    from rtde_control import RTDEControlInterface
    from rtde_receive import RTDEReceiveInterface

    receiver = RTDEReceiveInterface(ROBOT_IP, 125.0)
    try:
        if receiver.getRuntimeState() != STOPPED:
            raise RuntimeError("Stop the active station2 program before running this test.")
        if receiver.getRobotMode() != ROBOT_ON or receiver.getSafetyMode() != SAFETY_NORMAL:
            raise RuntimeError("UR3 #2 must be powered on with brakes released and normal safety mode.")

        current = receiver.getActualTCPPose()
        tray = list(waypoints.values())
        tolerance = 0.002  # 2 mm allowance for positioning the starting TCP on the pendant
        for axis in (0, 1):
            low = min(pose[axis] for pose in tray) - tolerance
            high = max(pose[axis] for pose in tray) + tolerance
            if not low <= current[axis] <= high:
                raise RuntimeError("Jog the empty gripper above the Omron tray before moving between slots.")
        if current[2] < min(pose[2] for pose in tray) + OMRON_ABOVE_M - tolerance:
            raise RuntimeError("Jog the gripper up to the approach height before moving between slots.")

        controller = RTDEControlInterface(ROBOT_IP, 125.0)
        try:
            active_tcp = controller.getTCPOffset()
            if len(active_tcp) != len(tcp_offset) or any(
                abs(a - b) > 0.0001 for a, b in zip(active_tcp, tcp_offset)
            ):
                raise RuntimeError(f"Select the taught TCP on UR3 #2 before moving: {tcp_offset}")
            if not controller.getInverseKinematicsHasSolution(target, receiver.getActualQ()):
                raise RuntimeError("The selected approach pose has no inverse kinematics solution.")
            if not controller.isPoseWithinSafetyLimits(target):
                raise RuntimeError("The selected approach pose is outside the configured safety limits.")
            if not controller.moveL(target, 0.03, 0.05):
                raise RuntimeError("UR3 #2 did not reach the selected approach pose.")
        finally:
            try:
                controller.stopScript()
            finally:
                controller.disconnect()
    finally:
        receiver.disconnect()


def main():
    poses = load_poses()
    waypoints = tray_waypoints(poses)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("waypoint", nargs="?", choices=waypoints, help="slot to inspect")
    parser.add_argument("--move", action="store_true", help="move to the approach pose above the selected slot")
    args = parser.parse_args()
    if args.move and args.waypoint is None:
        parser.error("--move requires a waypoint name")

    print("UR3 #2, base coordinates in mm:")
    for number, (name, pose) in enumerate(waypoints.items(), start=1):
        if args.waypoint is None or name == args.waypoint:
            x, y, z = (value * 1000 for value in pose[:3])
            print(f"{number}. {name:16} X={x:7.2f} Y={y:7.2f} Z={z:6.2f}  "
                  f"approach Z={above(pose)[2] * 1000:.2f}")

    if args.move:
        tcp_offset = poses.get("tcp_offset")
        if tcp_offset is None:
            parser.error("poses.json must contain the taught tcp_offset before moving")
        try:
            move_above(above(waypoints[args.waypoint]), waypoints, tcp_offset)
        except (OSError, RuntimeError) as exc:
            print(f"STOP: {exc}")
            return 1
        print(f"UR3 #2 is above {args.waypoint}.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

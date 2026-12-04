"""List, record, check, or test the Omron poses on UR3 #2."""

import argparse
import json
from math import cos, dist, hypot, isfinite, sin
from pathlib import Path
from tempfile import NamedTemporaryFile

from station2.config import ROBOT_IP
from station2.station2 import Link, POSES_FILE, ROBOT_ON, SAFETY_NORMAL, STOPPED, load_poses


def record_waypoint(name):
    fields = ["actual_q", "actual_TCP_pose", "actual_qd", "tcp_offset"]
    link = Link(outputs=fields, inputs=(), output_types=["VECTOR6D"] * len(fields))
    try:
        state = link.state
        link.check_connected()
        if any(abs(speed) > 0.01 for speed in state.actual_qd):
            raise RuntimeError("Wait for UR3 #2 to come to a standstill before recording.")
        q, tcp = list(state.actual_q), list(state.actual_TCP_pose)
    finally:
        link.close()

    if any(len(values) != 6 or not all(map(isfinite, values)) for values in (tcp, q)):
        raise RuntimeError("UR3 #2 did not supply a valid TCP pose and joint configuration.")
    poses = load_poses()
    tcp_offset = poses.get("tcp_offset")
    if tcp_offset is not None and dist(state.tcp_offset, tcp_offset) > 0.0001:
        raise RuntimeError(f"Select the taught TCP on UR3 #2 before recording: {tcp_offset}")
    poses[name].update(q=q, tcp=tcp)

    path = Path(POSES_FILE)
    temporary = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as f:
            temporary = Path(f.name)
            json.dump(poses, f, indent=2)
            f.write("\n")
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)

    x, y, z = (value * 1000 for value in tcp[:3])
    print(f"Recorded {name}: X={x:.2f} mm, Y={y:.2f} mm, Z={z:.2f} mm")


def quaternion(rotation):
    angle = hypot(*rotation)
    scale = sin(angle / 2) / angle if angle else 0.5
    return [cos(angle / 2), *(value * scale for value in rotation)]


def move_to_waypoint(tcp, q, *, tcp_offset=None, use_q=False, check_only=False):
    """Check the saved TCP against forward kinematics, then move to the saved joints."""
    from rtde_control import RTDEControlInterface
    from rtde_receive import RTDEReceiveInterface

    if any(len(values) != 6 or not all(map(isfinite, values)) for values in (tcp, q)):
        raise ValueError("tcp and q must each contain six finite numbers.")

    receiver = RTDEReceiveInterface(ROBOT_IP, 125.0)
    try:
        if receiver.getRuntimeState() != STOPPED:
            raise RuntimeError("Stop the active station2 program before running this test.")
        if receiver.getRobotMode() != ROBOT_ON or receiver.getSafetyMode() != SAFETY_NORMAL:
            raise RuntimeError("UR3 #2 must be powered on with brakes released and normal safety mode.")

        controller = RTDEControlInterface(ROBOT_IP, 125.0)
        try:
            active_tcp = controller.getTCPOffset()
            expected_tcp = active_tcp if tcp_offset is None else tcp_offset
            actual = controller.getForwardKinematics(q, expected_tcp)
            print(f"Saved TCP:            {tcp}")
            print(f"TCP calculated from q: {actual}")
            if dist(active_tcp, expected_tcp) > 0.0001:
                detail = f"Active TCP offset {active_tcp} differs from poses.json {expected_tcp}."
                if not check_only:
                    raise RuntimeError(f"{detail} Select the saved TCP on UR3 #2 before moving.")
                print(detail)
            position_error = dist(actual[:3], tcp[:3])
            orientation_match = abs(sum(a * b for a, b in zip(
                quaternion(actual[3:]), quaternion(tcp[3:])
            ))) >= cos(0.02 / 2)
            if position_error > 0.002 or not orientation_match:
                detail = f"Saved TCP and q differ (XYZ difference {position_error * 1000:.1f} mm)."
                if not use_q and not check_only:
                    raise RuntimeError(f"{detail} Inspect the calculated TCP before using --use-q.")
                print(detail)

            if check_only:
                return
            if not controller.isJointsWithinSafetyLimits(q) or not controller.isPoseWithinSafetyLimits(actual):
                raise RuntimeError("The waypoint is outside the configured safety limits.")
            if not controller.moveJ(q, 0.1, 0.2):
                raise RuntimeError("UR3 #2 did not reach the waypoint.")
            print(f"Measured TCP after movement: {receiver.getActualTCPPose()}")
        finally:
            try:
                controller.stopScript()
            finally:
                controller.disconnect()
    finally:
        receiver.disconnect()


def main():
    data = load_poses()
    poses = {name: pose for name, pose in data.items() if name.startswith("omron_row")
             and "_column" in name}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("waypoint", nargs="?", choices=poses, help="waypoint from poses.json")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--record", action="store_true", help="save current q and TCP for this waypoint without moving")
    action.add_argument("--check", action="store_true", help="calculate TCP from q on the controller without moving")
    action.add_argument("--move", action="store_true", help="move to the selected waypoint")
    parser.add_argument("--use-q", action="store_true", help="with --move, use q even if it disagrees with the saved TCP")
    args = parser.parse_args()
    if (args.move or args.check or args.record) and args.waypoint is None:
        parser.error("--record, --check and --move require a waypoint name")
    if args.use_q and not args.move:
        parser.error("--use-q requires --move")

    try:
        if args.record:
            record_waypoint(args.waypoint)
        elif args.move or args.check:
            pose = poses[args.waypoint]
            move_to_waypoint(pose["tcp"], pose["q"], tcp_offset=data.get("tcp_offset"),
                             use_q=args.use_q, check_only=args.check)
        else:
            for name, pose in poses.items():
                if args.waypoint is None or name == args.waypoint:
                    x, y, z = (value * 1000 for value in pose["tcp"][:3])
                    print(f"{name}  X={x:.3f} mm, Y={y:.3f} mm, Z={z:.3f} mm")
                    print(f"  tcp: {pose['tcp']}\n  q:   {pose['q']}")
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"STOP: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

import math
import rtde_control
import socket

from .robotiq_gripper import RobotiqGripper

ROBOT_IP = "158.39.162.177"
CAMERA_IP = "158.39.162.190"

def get_cylinder():
    # Åpne resultatforbindelsen før vi trigger et nytt bilde.
    with socket.create_connection((CAMERA_IP, 2114), timeout=5) as results:
        results.settimeout(5)

        with socket.create_connection((CAMERA_IP, 2116), timeout=5) as trigger:
            trigger.sendall(b"TRIG")

            with results.makefile("rb") as stream:
                line = stream.readline(4096)

    if not line:
        raise ConnectionError("The camera closed the connection without a result")

    if not line.endswith(b"\n"):
        raise ValueError("Incomplete or overly long camera result.")

    response = line.decode("ascii").strip()
    print("Response from camera", response)

    if not (response.startswith("(") and response.endswith(")")):
        raise ValueError(f"Unexpected camera-format: {response}")

    x_text, y_text, decision_text = response[1:-1].split(",")

    x_camera = float(x_text)
    y_camera = float(y_text)
    decision = int(decision_text)

    if decision == 0:
        return None

    if decision != 1:
        raise RuntimeError(f"Camera reported status {decision}.")

    if not all(math.isfinite(v) for v in (x_camera, y_camera)):
        raise ValueError("Invalid camera-coordinates")

    return x_camera, y_camera

def camera_to_robot(x_camera, y_camera):
    """Kamera-X/Y i mm → robot-X/Y i meter."""
    x_mm = (
        -0.0791247634 * x_camera
        -1.0666737228 * y_camera
        -578.6051916691
    )

    y_mm = (
        1.0147659773 * x_camera
        -0.0368430408 * y_camera
        -230.1471779448
    )

    return x_mm / 1000, y_mm / 1000


OVER_OMRON_POSE = [
    -0.4824265489325402,
    0.13379673875754,
    0.1252543309912533,
    -3.1171032742055313,
    -0.10335468407691768,
    0.013541815871586557
]


OVER_OMRON_Q = [
    3.147784948348999,
    -2.7340575657286585,
    0.23809463182558233,
    -2.204583784142965,
    1.5446803569793701,
    1.511902928352356
]


ABOVE_BELT_Q = [
    1.3437376022338867,
    -2.733847280541891,
    0.24566537538637334,
    -2.207254549066061,
    1.5564402341842651,
    1.345993161201477
]


ABOVE_BELT_POSE = [
    0.2388462659511113,
    0.4393824241576029,
    0.1270328099694973,
    -2.207654933366616,
    2.2098259446338457,
    -0.002185313946462375
]

PLACE_BELT_POSE = [
    0.22979389509768283,
    0.4354531201053143,
    0.01516989030691851,
    -2.2075389742052587,
    2.2099637508251337,
    -0.0021735930346070743
]

def pick_object(x_camera, y_camera, decision):
    if decision != 1:
        raise ValueError("Camera didn't find a cylinder")

    if not all(math.isfinite(v) for v in (x_camera, y_camera)):
        raise ValueError("Invalid camera-coordinates.")

    x_robot, y_robot = camera_to_robot(x_camera, y_camera)

    above = OVER_OMRON_POSE.copy()
    above[0] = x_robot
    above[1] = y_robot

    pick = above.copy()
    pick[2] = 44.929 / 1000  # 0.044929 meter

    lift = pick.copy()
    lift[2] = 0.121

    if not pick[2] < lift[2] <= above[2]:
        raise ValueError("The lifting height must be greater than the picking height and at most equal to the approach height.")

    gripper = RobotiqGripper()
    controller = None
    gripper_connected = False

    try:
        gripper.connect(ROBOT_IP, 63352)
        gripper_connected = True

        controller = rtde_control.RTDEControlInterface(ROBOT_IP, 125.0)

        if not controller.isProgramRunning():
            raise RuntimeError("The RTDE control script is not running.")

        # Behold mest mulig klaring ved innkjøring, med løftehøyden som nedre grense.
        while above[2] > lift[2] and not controller.getInverseKinematicsHasSolution(
            above, OVER_OMRON_Q
        ):
            above[2] = max(above[2] - 0.010, lift[2])

        targets = [
            ("Above the cylinder", above, OVER_OMRON_Q),
            ("Pick", pick, OVER_OMRON_Q),
            ("Picking up straight from the pick up location", lift, OVER_OMRON_Q),
            ("Above the conveyor belt", ABOVE_BELT_POSE, ABOVE_BELT_Q),
            ("Placing the cylinder on the belt", PLACE_BELT_POSE, ABOVE_BELT_Q),
        ]

        for name, pose, q_near in targets:
            x_mm, y_mm, z_mm = (value * 1000 for value in pose[:3])
            target = f"{name} (X={x_mm:.3f}, Y={y_mm:.3f}, Z={z_mm:.3f} mm)"
            if not controller.getInverseKinematicsHasSolution(pose, q_near):
                raise RuntimeError(f"{target}: No kinematic solution was found")

            if not controller.isPoseWithinSafetyLimits(pose):
                raise RuntimeError(f"{target}: Outside the security perimeters.")

        print("1. Activates and opens the gripper")
        gripper.activate(auto_calibrate=False)
        _, status = gripper.move_and_wait_for_pos(0, 40, 30)

        if status != RobotiqGripper.ObjectStatus.AT_DEST:
            raise RuntimeError("The gripper could not open fully.")

        print("2. Going to OVER-OMRON")
        if not controller.moveJ(OVER_OMRON_Q, 1.5, 0.20):
            raise RuntimeError("The movement to OVER_OMRON failed.")

        print(f"3. Going over the cylinder of Z = {above[2] * 1000:.3f} mm")
        if not controller.moveL(above, 0.06, 0.05):
            raise RuntimeError("The movement across the cylinder failed.")

        print(f"4. Lowering to Z = {pick[2] * 1000:.3f} mm")
        if not controller.moveL(pick, 0.7, 0.03):
            raise RuntimeError("Lowering failed.")

        print("5. Closing the gripper")
        position, status = gripper.move_and_wait_for_pos(255, 40, 30)
        print("Gripper-position:", position, "Status:", status)

        # Status 2: fingrene stoppet mot noe under lukking.
        if status != RobotiqGripper.ObjectStatus.STOPPED_INNER_OBJECT:
            raise RuntimeError(
                "No object detection expected during closing. "
                "Aborting without lifting."
            )

        print("6. Lifts the cylinder straight up at the pick-up location")
        if not controller.moveL(lift, 0.05, 0.03):
            raise RuntimeError("The vertical lift from the picking location failed.")

        print("7. Moves from the waypoint above the Omron to a position above the conveyor belt")
        if not controller.moveJ(ABOVE_BELT_Q, 1.5, 0.20):
            raise RuntimeError("The movement across the conveyor belt failed.")

        print("8. Lowers the cylinder onto the belt")
        if not controller.moveL(PLACE_BELT_POSE, 0.10, 0.03):
            raise RuntimeError("The lowering on the belt failed.")

        print("9. Opening the gripper")
        _, status = gripper.move_and_wait_for_pos(0, 40, 30)

        if status != RobotiqGripper.ObjectStatus.AT_DEST:
            raise RuntimeError("Gripper couldn't open as expected")

        print("10. Lifting the gripper from the belt")
        if not controller.moveL(ABOVE_BELT_POSE, 0.10, 0.03):
            raise RuntimeError("Tilbaketrekkingen fra båndet mislyktes.")

        print("Plukk og plassering fullført.")


    finally:
        # Ikke åpne automatisk ved avslutning eller feil.
        try:
            if controller is not None:
                try:
                    controller.stopScript()
                finally:
                    controller.disconnect()
        finally:
            if gripper_connected:
                gripper.disconnect()


def main():
    completed = 0
    max_cycles = 4  # Grense under første test.

    for _ in range(max_cycles):
        print("\nChecking Omron for a cylinger …")
        cylinder = get_cylinder()

        if cylinder is None:
            print(
                f"Camera couldn't find any cylinders "
                f"Completed sequences: {completed}."
            )
            return

        x_camera, y_camera = cylinder
        print(f"Cylinder found: X={x_camera}, Y={y_camera}")

        # Må inkludere både plukking og plassering på båndet.
        pick_object(x_camera, y_camera, decision=1)

        completed += 1
        print(f"Cylinder {completed} positioned")

        # Neste runde tar et nytt bilde etter fullført plassering.

if __name__ == "__main__":
    main()

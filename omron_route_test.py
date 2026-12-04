"""Test a MobilePlanner route directly on the Omron, independently of the UR3 stations."""

import argparse
import math
import time

from omron import ARCL, HOST, PASSWORD, PORT


def get_routes(robot, timeout=5.0):
    robot.send("getRoutes")
    routes = []
    end = time.monotonic() + timeout
    while (remaining := end - time.monotonic()) > 0:
        line = robot.read_line(timeout=remaining)
        if line is None:
            break
        if line.casefold() == "end of routes":
            return routes
        if line.casefold().startswith("route:"):
            routes.append(line.split(":", 1)[1].strip())
    raise TimeoutError("Omron did not return a complete route list.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", nargs="?", default="Route1", help="route to test (default: Route1)")
    parser.add_argument("--timeout", type=float, default=180.0, help="maximum route time in seconds")
    parser.add_argument("--status-only", action="store_true", help="show status and list routes without driving")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be a positive number")

    robot = None
    driving = False
    try:
        robot = ARCL(HOST, PORT, PASSWORD)
        robot.status()
        routes = get_routes(robot)
        if args.route not in routes:
            print(f"Route {args.route!r} was not found on the active map.")
            return 1
        if args.status_only:
            return 0

        start = time.monotonic()
        driving = True
        completed = robot.run_route(args.route, timeout=args.timeout, status_interval=5.0)
        driving = False
        result = "completed" if completed else "completion not confirmed"
        print(f"{args.route}: {result} after {time.monotonic() - start:.1f} s")
        robot.status()
        return 0 if completed else 1
    except KeyboardInterrupt:
        print("\nTest interrupted.")
        return 130
    except OSError as exc:
        print(f"Omron ARCL: {exc}")
        return 1
    finally:
        if robot is not None:
            try:
                if driving:
                    robot.send("stop")
            except OSError as exc:
                print(f"Could not send stop to the Omron: {exc}")
            finally:
                robot.close()


if __name__ == "__main__":
    raise SystemExit(main())

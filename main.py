"""
The whole loop from one PC. The Omron starts at station1, loaded with ITEMS cylinders.

  1. station2 starts filling its temp board from the belt (in a thread)
  2. station1 (UR3e#1) feeds cylinders as the belt clears the placement area
  3. when all ITEMS are on the board, the Omron drives Route1 to station2
  4. station2 (UR3e#2) moves the cylinders to the Omron
  5. the Omron drives Route2 back to station1, repeat

    python main.py          run until Ctrl+C
    python main.py 2        run 2 rounds

Both UR3e in Remote mode. station2's program is sent at the start; station1 uploads its
own (ur_rtde) for every cylinder.
"""
import argparse
import threading
import time
from queue import Empty, Queue


from omron import ARCL, HOST, PORT, PASSWORD
from station1.station1 import get_cylinder, pick_object
from station2.config import TICKS_PER_M
from station2.station2 import Station2, StationError

ITEMS = 4                 # cylinders in the loop, max 4 (the 2x2 boards)
ROUTE_TO_2 = "Route1"     # MobilePlanner route station1 -> station2
ROUTE_TO_1 = "Route2"     # station2 -> station1
START_GOAL = "UR3_1_1"    # the Omron's goal at station1, where every round starts
START_LOCATION = (7124, -3221, -177)   # x mm, y mm, heading deg there (oneLineStatus after Route2)
START_TOLERANCE = (150, 5)              # closer than this (mm, deg): already there, no goto
TRANSFER_TIMEOUT_S = 30   # wait for belt start or for one cylinder to reach the board
PLACE_GAP_M = 0.15         # minimum conveyor travel between placements in overlap mode
CAMERA_ATTEMPTS = 3       # confirm a missing cylinder with fresh images
CAMERA_RETRY_S = 0.25


class Background(threading.Thread):
    """Runs fn in a thread; join() returns its result or raises its error here."""

    def __init__(self, fn, *args, **kwargs):
        super().__init__(daemon=True)
        self.fn, self.args, self.kwargs = fn, args, kwargs
        self.result, self.error = None, None
        self.start()

    def run(self):
        try:
            self.result = self.fn(*self.args, **self.kwargs)
        except BaseException as e:
            self.error = e

    def join(self, timeout=None):
        super().join(timeout)
        if self.error:
            raise self.error
        return self.result


def at_start(status):
    """True if a oneLineStatus line ("... Location: x y heading ...") puts the Omron at
    START_LOCATION. No line or no location: False, so it drives there."""
    words = (status or "").split()
    if "Location:" not in words:
        return False
    i = words.index("Location:")
    try:
        x, y, th = (float(w) for w in words[i + 1:i + 4])
    except ValueError:
        return False
    x0, y0, th0 = START_LOCATION
    off_mm = ((x - x0) ** 2 + (y - y0) ** 2) ** 0.5
    off_deg = abs((th - th0 + 180) % 360 - 180)
    print(f"Omron: {off_mm:.0f} mm and {off_deg:.0f} deg from {START_GOAL}")
    return off_mm <= START_TOLERANCE[0] and off_deg <= START_TOLERANCE[1]


def wait_for_transfer(filling, confirmations, count):
    end = time.monotonic() + TRANSFER_TIMEOUT_S
    while True:
        try:
            confirmed = confirmations.get(timeout=0.1)
        except Empty:
            if not filling.is_alive():
                filling.join()     # propagate a fault from station2
                raise StationError("station2 finished without confirming the transfer")
            if time.monotonic() >= end:
                waiting_for = f"cylinder {count} on the board" if count else "belt movement"
                raise StationError(f"station2 did not confirm {waiting_for} within {TRANSFER_TIMEOUT_S} s.")
        else:
            if confirmed != count:
                raise StationError(f"Expected station2 confirmation {count}, got {confirmed}.")
            return


def unload_station1(station, filling, confirmations, *, wait_for_pick=False):
    """Feed cylinders once the belt is moving and the placement area is clear."""
    wait_for_transfer(filling, confirmations, 0)
    last_tick = None
    for placed in range(ITEMS):
        cylinder = get_cylinder()
        if cylinder is None:
            for attempt in range(2, CAMERA_ATTEMPTS + 1):
                print(f"station1: camera found no cylinder after {placed}/{ITEMS} placements,"
                      f" taking image {attempt}/{CAMERA_ATTEMPTS}")
                time.sleep(CAMERA_RETRY_S)
                cylinder = get_cylinder()
                if cylinder is not None:
                    break
        if cylinder is None:
            return placed
        end = time.monotonic() + TRANSFER_TIMEOUT_S
        wait_reported = False
        while True:
            if not filling.is_alive():
                filling.join()
                raise StationError("station2 stopped filling the board")
            tick = station.link.state.output_double_register_24
            gap_clear = last_tick is None or tick - last_tick >= PLACE_GAP_M * TICKS_PER_M
            if gap_clear and station.belt_is_moving():
                break
            if time.monotonic() >= end:
                raise StationError(f"station1: belt movement or spacing not confirmed before cylinder {placed + 1}.")
            if not wait_reported:
                reason = "belt movement" if gap_clear else f"{PLACE_GAP_M * 100:g} cm of belt travel"
                print(f"station1: waiting for {reason} before cylinder {placed + 1}")
                wait_reported = True
            time.sleep(0.05)
        try:
            pick_object(*cylinder, decision=1)
        except (OSError, RuntimeError) as exc:
            raise StationError(f"station1: transfer of cylinder {placed + 1} failed: {exc}") from exc
        print(f"station1: {placed + 1} transferred to the belt")
        if wait_for_pick:
            wait_for_transfer(filling, confirmations, placed + 1)
        else:
            last_tick = station.link.state.output_double_register_24
    if get_cylinder() is not None:
        raise StationError(f"station1 camera sees another cylinder on the Omron after {ITEMS} transfers.")
    return ITEMS


def run_omron_route(omron, route, destination):
    print(f"Omron: opening a fresh ARCL connection for {route} to {destination}")
    try:
        omron.reconnect()
        if omron.status() is None:
            raise TimeoutError("Omron did not answer oneLineStatus")
    except OSError as exc:
        raise StationError(f"Omron: ARCL check failed before sending {route}: {exc}") from exc

    try:
        completed = omron.run_route(route, status_interval=5.0)
    except OSError as exc:
        raise StationError(f"Omron: ARCL communication failed while running {route}: {exc}") from exc
    if not completed:
        raise StationError(f"Omron: completion of {route} was not confirmed. See the ARCL replies above.")
    print(f"Omron: {route} completed")
    try:
        final = omron.status()       # where it stopped: compare arrivals at the same station
    except OSError:
        final = None
    words = (final or "").split()
    if "Location:" in words:
        i = words.index("Location:")
        print(f"Omron: stopped at {destination}: x {words[i + 1]} y {words[i + 2]} mm,"
              f" heading {words[i + 3]} deg")


def run_round(n, station, omron, *, wait_for_pick=False):
    print(f"\n===== round {n} =====")
    station.prepare_board()
    confirmations = Queue()
    filling = Background(station.fill_board, ITEMS, confirmations=confirmations)
    k = unload_station1(station, filling, confirmations, wait_for_pick=wait_for_pick)
    if k < ITEMS:
        raise StationError(f"station1 placed {k} of {ITEMS} cylinders on the belt. The camera"
                           f" found no cylinder on the Omron in {CAMERA_ATTEMPTS} consecutive images.")
    if not wait_for_pick:
        print(f"station1: all {k} cylinders fed. Waiting for station2 to finish the board before {ROUTE_TO_2}.")
        for count in range(1, ITEMS + 1):
            wait_for_transfer(filling, confirmations, count)
    placed = filling.join()
    if placed != ITEMS:
        raise StationError(f"station2 has {placed} of {ITEMS} on the board")
    print(f"station2: all {placed} cylinders confirmed on the board")
    run_omron_route(omron, ROUTE_TO_2, "station2")
    moved = station.board_to_omron(placed)
    if moved != ITEMS:
        raise StationError(f"station2 moved {moved} of {ITEMS} to the Omron: check the board")
    run_omron_route(omron, ROUTE_TO_1, "station1")


def main():
    parser = argparse.ArgumentParser(description="Run the Omron and two UR3 stations.")
    parser.add_argument("rounds", type=int, nargs="?", help="rounds to run (default: until Ctrl+C)")
    feed_mode = parser.add_mutually_exclusive_group()
    feed_mode.add_argument("--wait-for-pick", action="store_true",
                           help="wait for station2 to place each cylinder before feeding the next")
    feed_mode.add_argument("--no-wait-for-pick", dest="wait_for_pick", action="store_false",
                           help=f"feed the next cylinder once the belt has moved {PLACE_GAP_M * 100:g} cm (default)")
    parser.set_defaults(wait_for_pick=False)
    args = parser.parse_args()
    mode = ("wait for each station2 placement" if args.wait_for_pick
            else f"parallel feeding (min. {PLACE_GAP_M * 100:g} cm of belt travel)")
    print(f"station1 feed mode: {mode}")
    station = omron = None
    try:
        station = Station2()
        station.start()
        omron = ARCL(HOST, PORT, PASSWORD)
        # ARCL can't say which goal the Omron is at, so compare its location. A goto to
        # where it already stands makes it turn on the spot and stop a bit off.
        if at_start(omron.status()):
            print(f"Omron: already at {START_GOAL}")
        else:
            print(f"Omron: driving to {START_GOAL}")
            if not omron.goto(START_GOAL):
                raise StationError(f"Omron: did not arrive at {START_GOAL}. See the ARCL replies above.")
        n = 0
        while args.rounds is None or n < args.rounds:
            n += 1
            run_round(n, station, omron, wait_for_pick=args.wait_for_pick)
        print(f"\n{n} round(s) done.")
    except KeyboardInterrupt:
        print("\nStopped by Ctrl+C.")
    except (StationError, OSError) as e:
        print(f"\nSTOP: {e}")
    finally:
        if station:
            try:
                station.stop()
            except (OSError, StationError) as exc:
                print(f"station2: could not complete shutdown: {exc}")
            finally:
                station.close()
        if omron:
            try:
                omron.send("stop")
            except OSError as exc:
                print(f"Omron: could not send stop: {exc}")
            finally:
                omron.close()


if __name__ == "__main__":
    main()

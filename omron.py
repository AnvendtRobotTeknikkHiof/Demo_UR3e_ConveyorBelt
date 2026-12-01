"""
Minimal ARCL client for Omron LD-series AMRs (e.g. LD-90).
Uses only the Python standard library.
"""
import socket
import time

HOST = "158.39.162.122"   # <-- the robot's IP (same as in PuTTY)
PORT = 7171              # <-- ARCL port (same as in PuTTY)
PASSWORD = "12345"       # <-- the ARCL password configured in MobilePlanner


class ARCL:
    def __init__(self, host, port, password, timeout=5.0):
        self.host, self.port = host, port
        self.password, self.timeout = password, timeout
        self.sock = None
        self.reconnect()

    def reconnect(self):
        """Open and log in on a fresh socket before sending a new motion command."""
        self.close()
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.buf = ""
        try:
            self.read_until("Enter password", timeout=self.timeout, quiet=True)
            self.send(self.password, quiet=True)
            # ARCL prints the command list after login.
            self.read_until("End of commands", timeout=self.timeout, quiet=True)
        except BaseException:
            self.close()
            raise
        print("Connected to ARCL")

    def send(self, cmd, quiet=False):
        if self.sock is None:
            raise ConnectionError("ARCL connection is closed")
        if not quiet:
            print(f">> {cmd}")
        self.sock.sendall((cmd + "\r\n").encode())

    def read_line(self, timeout=1.0, quiet=False):
        """Return one line, or None if nothing arrives within timeout."""
        end = time.time() + timeout
        while "\n" not in self.buf:
            remaining = end - time.time()
            if remaining <= 0:
                return None
            self.sock.settimeout(remaining)
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not data:
                raise ConnectionError("ARCL connection closed")
            self.buf += data.decode(errors="ignore")
        line, self.buf = self.buf.split("\n", 1)
        line = line.strip()
        if line and not quiet:
            print(f"<< {line}")
        return line

    def read_until(self, text, timeout=10.0, quiet=False):
        """Read lines until one contains text. Returns that line or None."""
        end = time.time() + timeout
        while time.time() < end:
            line = self.read_line(timeout=end - time.time(), quiet=quiet)
            if line and text.lower() in line.lower():
                return line
        return None

    def drain(self):
        """Discard anything ARCL sent while we were not listening."""
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            if self.read_line(timeout=0.1, quiet=True) is None:
                return

    def goto(self, goal, timeout=120.0):
        """Send the robot to a goal and wait. True = arrived, False = failed/timeout."""
        self.drain()
        self.send(f"goto {goal}")
        end = time.time() + timeout
        while time.time() < end:
            line = self.read_line(timeout=1.0)
            if not line:
                continue
            low = line.lower()
            if low.startswith("arrived at"):
                return True
            if low == "interrupted: parking":
                continue    # goto can interrupt the robot's parking activity
            if "failed" in low or "interrupted" in low or low.startswith("error"):
                return False
        print(f"Timeout going to {goal}, stopping robot")
        self.send("stop")
        return False

    def run_route(self, route, timeout=180.0, *, status_interval=None):
        """Drive a MobilePlanner route once and wait. True = finished, False = failed/timeout.
        Unlike goto, "Arrived at" lines are goals on the way, not the end."""
        self.drain()
        self.send(f"patrolOnce {route}")
        started = time.monotonic()
        end = started + timeout
        next_status = started + status_interval if status_interval is not None else end
        accepted = f"patrolling route {route} once".casefold()
        finished = f"finished patrolling route {route}".casefold()
        route_started = False
        while (now := time.monotonic()) < end:
            if now >= next_status:
                self.send("oneLineStatus")
                next_status = now + status_interval
            line = self.read_line(timeout=min(1.0, end - now, next_status - now))
            if not line:
                continue
            low = line.casefold()
            if low == finished:
                return True
            if low == accepted:
                route_started = True
                continue
            if low.startswith("status:"):
                continue    # a status reply is telemetry, not a patrol command result
            if not route_started and low == "interrupted: parking":
                continue    # patrolOnce can interrupt the previous parking activity
            if "failed" in low or "interrupted" in low or "error" in low:
                self.send("stop")
                return False
        print(f"Timeout on route {route}, stopping robot")
        self.send("stop")
        return False

    def status(self):
        self.send("oneLineStatus")
        return self.read_until("Status:", timeout=3.0)

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None


if __name__ == "__main__":
    # Standalone Omron test without the UR3s. The full loop lives in main.py.
    robot = ARCL(HOST, PORT, PASSWORD)
    try:
        robot.status()
        for route in ["Route1", "Route2"]:   # station1 -> station2, station2 -> station1
            ok = robot.run_route(route)
            print(f"{route}: {'finished' if ok else 'FAILED'}")
            if not ok:
                break
    finally:
        robot.close()

"""
ifm O5D laser distance sensors on the ifm AL1120 IO-Link master (standard library only).

Process data, 16 bits: bits 15-4 = distance in cm (valid 5-200), bit 0 = OUT1.
The sensors look across the belt, so the distance is the item's near face.
"""
import http.client
import json
import time

from . import config


class SensorDataError(RuntimeError):
    """The IO-Link master responded, but a sensor did not supply valid readings."""


class SensorCommunicationError(ConnectionError):
    """The IO-Link HTTP connection or response failed."""


class SensorReader:
    """Reads all sensors with one HTTP request (~73 ms) over a kept-open connection."""

    def __init__(self, host=config.IOLINK_HOST, timeout=config.IOLINK_TIMEOUT_S):
        self.host, self.timeout, self.conn = host, timeout, None
        self.keys = {f"/iolinkmaster/port[{port}]/iolinkdevice/pdin": name
                     for name, (port, _) in config.SENSORS.items()}
        self.body = json.dumps({"code": "request", "cid": 1, "adr": "/getdatamulti",
                                "data": {"datatosend": list(self.keys)}}).encode()

    def _post(self):
        if self.conn is None:
            self.conn = http.client.HTTPConnection(self.host, timeout=self.timeout)
        if self.conn.sock is None:
            try:
                self.conn.connect()
            except OSError as exc:
                raise SensorCommunicationError(f"TCP connection to {self.host}:{self.conn.port}: {exc}") from exc
        try:
            self.conn.request("POST", "/", body=self.body, headers={"Content-Type": "application/json"})
            response = self.conn.getresponse()
            if response.status != 200:
                raise http.client.HTTPException(f"HTTP {response.status} {response.reason}")
            return json.loads(response.read())
        except (OSError, http.client.HTTPException, ValueError) as exc:
            raise SensorCommunicationError(f"HTTP sensor request to {self.host}:{self.conn.port}: {exc}") from exc

    def read(self):
        """Return (time, {name: distance_cm or None}). The time is the middle of the request."""
        for attempt in range(2):
            t0 = time.monotonic()
            try:
                reply = self._post()
                break
            except SensorCommunicationError:
                self.close()          # the master closes idle connections: reconnect once
                if attempt == 1:
                    raise
        t = (t0 + time.monotonic()) / 2
        values = {}
        for key, name in self.keys.items():
            entry = reply.get("data", {}).get(key, {})
            raw = int(entry["data"], 16) if entry.get("code") == 200 else None
            values[name] = raw >> 4 if raw is not None and 5 <= raw >> 4 <= 200 else None
        return t, values

    def baseline(self, seconds=2.0):
        """Median distance per sensor with the belt empty."""
        samples = {name: [] for name in config.SENSORS}
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for name, d in self.read()[1].items():
                if d is not None:
                    samples[name].append(d)
        missing = [name for name, s in samples.items() if not s]
        if missing:
            raise SensorDataError(f"No valid reading from {', '.join(missing)}")
        return {name: sorted(s)[len(s) // 2] for name, s in samples.items()}

    def close(self):
        if self.conn:
            self.conn.close()
            self.conn = None


class Edge:
    """One sensor: sees an item come and go, and reports when its centre passed."""

    def __init__(self, empty_cm):
        self.empty = empty_cm
        self.t_in = None
        self.last_t = None

    def update(self, t, distance_cm):
        """Return (centre t, readings, nearest cm) when an item has just left, else None.
        t is a time or an encoder tick; with ticks the centre stays right if the belt stops."""
        if distance_cm is None:
            return None
        previous_t = self.last_t
        self.last_t = t

        if self.t_in is None:
            if distance_cm < self.empty - config.EMPTY_DROP_CM:
                self.t_in = t if previous_t is None else (previous_t + t) / 2
                self.readings, self.nearest = 1, distance_cm
            return None
        if distance_cm >= self.empty - 2:
            # Estimate both crossings halfway between adjacent valid samples.
            t_out = (previous_t + t) / 2
            passed = ((self.t_in + t_out) / 2, self.readings, self.nearest)
            self.t_in = None
            return passed
        self.readings += 1
        self.nearest = min(self.nearest, distance_cm)
        return None


if __name__ == "__main__":
    t, values = SensorReader().read()
    print("  ".join(f"{name} {d} cm" for name, d in values.items()))

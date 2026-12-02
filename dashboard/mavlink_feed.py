# AP_FLAKE8_CLEAN
"""
Live MAVLink telemetry feed for the Abyssal monitoring dashboard.

Connects to a real or SITL Abyssal over MAVLink (e.g.
``udp:127.0.0.1:14550``) and maps standard messages onto the same sample
dict the simulated feed produces:

- HEARTBEAT ``custom_mode`` -> mode name (Abyssal mode numbers)
- GLOBAL_POSITION_INT ``relative_alt`` (mm above home) -> depth in
  metres (depth = -relative_alt / 1000; 0 at the surface). VFR_HUD
  ``alt`` is NOT used: it is MSL altitude, so at a home 583 m above
  sea level it reads 583.86 at the surface.
- SCALED_PRESSURE ``press_abs`` (hPa) -> pressure; ``temperature``
  (0.01 degC) -> internal temperature (the barometer temperature).
  Both are sanity-checked: a reading outside the physical range of
  the sensor is reported as unknown (None) instead of displayed.
  In SITL at the default Canberra home (583 m MSL) the simulated
  depth sensor reads far out of range, so pressure and temperature
  show as unknown there; on real hardware at sea level they read
  correctly.
- SYS_STATUS ``voltage_battery`` (mV) / ``current_battery`` (cA) /
  ``battery_remaining`` (%) -> battery
- GLOBAL_POSITION_INT ``lat`` / ``lon`` (degE7) / ``hdg`` (cdeg) ->
  position and heading
- Rangefinder altitude above the seabed is not in a standard message,
  so ``alt_above_seabed_m`` stays None on this feed.

Leak status has no standard MAVLink message on this firmware (the leak
failsafe is reported as a status text + mode change), so ``leak`` is
None here — never guessed. The dashboard shows it as "unknown".

Requires the ``pymavlink`` package. The import is done lazily inside
the constructor so the dashboard can run (on the simulated feed) on a
machine without pymavlink installed.
"""

import time

# Abyssal mode numbers (ArduSub/mode.h) mapped to names.
MODE_NAMES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    7: "CIRCLE",
    9: "SURFACE",
    16: "POSHOLD",
    19: "MANUAL",
    20: "MOTOR_DETECT",
    21: "SURFTRAK",
    22: "INSPECT",
    23: "TRACK",
}


class MAVLinkFeed:
    """Live telemetry from an Abyssal MAVLink link."""

    def __init__(self, connection_string, timeout_s=5.0):
        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise ImportError(
                "pymavlink is required for the MAVLink feed "
                "(pip install pymavlink)"
            ) from exc
        self._mavutil = mavutil
        self._conn = mavutil.mavlink_connection(connection_string)
        self._conn.wait_heartbeat(timeout=timeout_s)
        self._samples = 0
        self._last = {
            "depth_m": None,
            "pressure_pa": None,
            "pressure_mbar": None,
            "internal_temp_c": None,
            "battery_voltage_v": None,
            "battery_current_a": None,
            "battery_pct": None,
            "mode": "UNKNOWN",
            "latitude": None,
            "longitude": None,
            "heading_deg": None,
        }

    def _drain(self):
        """Read all pending messages, updating the last-known values."""
        while True:
            msg = self._conn.recv_match(blocking=False)
            if msg is None:
                return
            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                self._last["mode"] = MODE_NAMES.get(msg.custom_mode, "UNKNOWN")
            elif mtype == "SCALED_PRESSURE":
                # Absolute pressure: ~1013 hPa at the surface, about
                # +100 hPa per 10 m of depth. Anything outside
                # 300-20000 hPa is not a real reading (in SITL at a
                # high-altitude home the simulated depth sensor reads
                # far negative) so it is reported as unknown.
                if 300.0 <= msg.press_abs <= 20000.0:
                    self._last["pressure_mbar"] = round(msg.press_abs, 1)
                    self._last["pressure_pa"] = round(msg.press_abs * 100.0, 1)
                temp_c = msg.temperature / 100.0
                if -20.0 <= temp_c <= 85.0:
                    self._last["internal_temp_c"] = round(temp_c, 1)
            elif mtype == "SYS_STATUS":
                if msg.voltage_battery > 0:
                    self._last["battery_voltage_v"] = round(msg.voltage_battery / 1000.0, 2)
                if msg.current_battery >= 0:
                    self._last["battery_current_a"] = round(msg.current_battery / 100.0, 2)
                if msg.battery_remaining >= 0:
                    self._last["battery_pct"] = round(float(msg.battery_remaining), 1)
            elif mtype == "GLOBAL_POSITION_INT":
                self._last["latitude"] = round(msg.lat / 1e7, 6)
                self._last["longitude"] = round(msg.lon / 1e7, 6)
                if msg.hdg < 65535:
                    self._last["heading_deg"] = round(msg.hdg / 100.0, 1)
                # relative_alt is mm above the home position (negative
                # when below it), so depth is its negation. VFR_HUD alt
                # is MSL altitude and is not used for depth.
                self._last["depth_m"] = round(-msg.relative_alt / 1000.0, 2)

    def sample(self):
        """Return the latest telemetry sample as a dict."""
        self._drain()
        self._samples += 1
        out = {"timestamp": time.time(), "sample": self._samples, "feed": "mavlink"}
        out.update(self._last)
        out["leak"] = None  # no standard MAVLink leak message on this firmware
        out["alt_above_seabed_m"] = None  # not in a standard message
        return out

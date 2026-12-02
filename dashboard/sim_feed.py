# AP_FLAKE8_CLEAN
"""
Simulated ROV telemetry feed for the Abyssal monitoring dashboard.

Generates realistic, slowly varying telemetry with no hardware and no
MAVLink link, so the dashboard runs anywhere. Values are a simple
deterministic walk (seeded) around a 12 m operating depth:

- depth: sine around 12 m, plus a slow drift
- pressure: 1013.25 mbar at the surface + ~100 mbar per metre of depth
- internal temperature: around 28 C with a slow rise under load
- battery: 16.4 V full, draining slowly; current around 8 A
- leak: always False (a real leak is a failsafe event, never simulated)
- mode: SURFTRAK (the vehicle is holding above the seafloor)
- position: small drift around a fixed lat/lon; heading slowly changes
- altitude above seabed (rangefinder): around 2.0 m

The sample dict matches the shape produced by MAVLinkFeed, so the
dashboard code treats both feeds identically. Fields that a feed cannot
provide are None, never invented.
"""

import math
import random
import time


class SimFeed:
    """Deterministic simulated telemetry source."""

    def __init__(self, seed=42):
        self._rng = random.Random(seed)
        self._t0 = time.time()
        self._samples = 0
        self._depth_base_m = 12.0
        self._voltage_v = 16.4
        self._lat = 36.1911  # Gulf of Tunis, arbitrary demo position
        self._lon = 10.1817
        self._heading_deg = 90.0

    def sample(self):
        """Return the next telemetry sample as a dict."""
        now = time.time()
        elapsed = now - self._t0
        self._samples += 1

        # gentle sine + noise, clamped to a sane envelope
        depth_m = self._depth_base_m + 0.8 * math.sin(elapsed / 25.0)
        depth_m += self._rng.uniform(-0.05, 0.05)
        depth_m = max(0.5, min(40.0, depth_m))

        # ~100 mbar per metre of seawater, 1013.25 mbar at the surface
        pressure_mbar = 1013.25 + depth_m * 100.0
        pressure_pa = pressure_mbar * 100.0

        temp_c = 28.0 + 1.5 * math.sin(elapsed / 120.0)
        temp_c += self._rng.uniform(-0.1, 0.1)

        # slow battery drain: 0.5 mV per sample at 1 Hz
        self._voltage_v = max(13.5, self._voltage_v - 0.0005)
        current_a = 8.0 + 1.5 * math.sin(elapsed / 40.0)
        current_a += self._rng.uniform(-0.3, 0.3)
        battery_pct = max(0.0, min(100.0, (self._voltage_v - 13.2) / (16.8 - 13.2) * 100.0))

        # slow position drift + heading wander
        self._lat += self._rng.uniform(-1e-6, 1e-6)
        self._lon += self._rng.uniform(-1e-6, 1e-6)
        self._heading_deg = (self._heading_deg + self._rng.uniform(-0.5, 0.5)) % 360.0

        alt_above_seabed_m = 2.0 + 0.15 * math.sin(elapsed / 18.0)
        alt_above_seabed_m += self._rng.uniform(-0.03, 0.03)

        return {
            "timestamp": now,
            "sample": self._samples,
            "feed": "simulated",
            "depth_m": round(depth_m, 2),
            "pressure_pa": round(pressure_pa, 1),
            "pressure_mbar": round(pressure_mbar, 1),
            "internal_temp_c": round(temp_c, 1),
            "battery_voltage_v": round(self._voltage_v, 2),
            "battery_current_a": round(current_a, 2),
            "battery_pct": round(battery_pct, 1),
            "leak": False,
            "mode": "SURFTRAK",
            "latitude": round(self._lat, 6),
            "longitude": round(self._lon, 6),
            "heading_deg": round(self._heading_deg, 1),
            "alt_above_seabed_m": round(max(0.0, alt_above_seabed_m), 2),
        }

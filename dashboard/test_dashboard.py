# AP_FLAKE8_CLEAN
"""Tests for the Abyssal monitoring dashboard.

Standard library only (unittest + urllib). Starts the real server in a
thread on an ephemeral port with the simulated feed and checks the HTTP
endpoints and the feed itself. No hardware and no pymavlink needed.

Run:  python3 test_dashboard.py
"""

import json
import sys
import threading
import unittest
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import server as dashboard_server
from sim_feed import SimFeed


class DashboardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        feed = SimFeed(seed=7)
        dashboard_server.Handler.state = dashboard_server.DashboardState(feed, "simulated")
        cls.httpd = dashboard_server.ThreadingHTTPServer(("127.0.0.1", 0),
                                                        dashboard_server.Handler)
        cls.port = cls.httpd.server_address[1]
        cls.thread = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()

    def _get(self, path):
        with urllib.request.urlopen("http://127.0.0.1:%d%s" % (self.port, path),
                                    timeout=5) as resp:
            return resp.status, resp.read()

    def test_telemetry_endpoint(self):
        status, body = self._get("/api/telemetry")
        self.assertEqual(status, 200)
        data = json.loads(body)
        required = ["timestamp", "sample", "feed", "depth_m", "pressure_pa",
                    "pressure_mbar", "internal_temp_c", "battery_voltage_v",
                    "battery_current_a", "battery_pct", "leak", "mode",
                    "latitude", "longitude", "heading_deg",
                    "alt_above_seabed_m"]
        for field in required:
            self.assertIn(field, data, "missing field %s" % field)
        self.assertEqual(data["feed"], "simulated")
        self.assertEqual(data["leak"], False)
        self.assertEqual(data["mode"], "SURFTRAK")
        self.assertGreaterEqual(data["depth_m"], 0.5)
        self.assertLessEqual(data["depth_m"], 40.0)
        self.assertGreater(data["pressure_mbar"], 1013.0)
        self.assertGreater(data["battery_voltage_v"], 13.0)
        self.assertGreaterEqual(data["battery_pct"], 0.0)
        self.assertLessEqual(data["battery_pct"], 100.0)

    def test_telemetry_samples_advance(self):
        _, body1 = self._get("/api/telemetry")
        _, body2 = self._get("/api/telemetry")
        s1 = json.loads(body1)["sample"]
        s2 = json.loads(body2)["sample"]
        self.assertGreater(s2, s1)

    def test_health_endpoint(self):
        status, body = self._get("/api/health")
        self.assertEqual(status, 200)
        data = json.loads(body)
        self.assertEqual(data["status"], "ok")
        self.assertEqual(data["feed"], "simulated")
        self.assertIn("uptime_s", data)
        self.assertIn("last_sample_age_s", data)

    def test_index_page(self):
        status, body = self._get("/")
        self.assertEqual(status, 200)
        text = body.decode("utf-8")
        self.assertIn("Abyssal Dashboard", text)
        self.assertIn("/api/telemetry", text)

    def test_unknown_path_404(self):
        try:
            self._get("/nope")
        except urllib.error.HTTPError as exc:
            self.assertEqual(exc.code, 404)
        else:
            self.fail("expected HTTP 404")

    def test_sim_feed_ranges(self):
        feed = SimFeed(seed=1)
        for _ in range(50):
            sample = feed.sample()
            self.assertGreaterEqual(sample["depth_m"], 0.5)
            self.assertLessEqual(sample["depth_m"], 40.0)
            self.assertGreater(sample["pressure_mbar"], 1013.0)
            self.assertGreaterEqual(sample["battery_pct"], 0.0)
            self.assertLessEqual(sample["battery_pct"], 100.0)
            self.assertFalse(sample["leak"])
            self.assertGreaterEqual(sample["alt_above_seabed_m"], 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)

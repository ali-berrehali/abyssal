# AP_FLAKE8_CLEAN
"""
Abyssal monitoring dashboard server.

Serves the dashboard page and a JSON telemetry API. Telemetry comes from
one of two feeds:

- SimFeed (default): a built-in simulated ROV feed, so the dashboard runs
  with no hardware and no MAVLink link.
- MAVLinkFeed (with --mavlink <connection string>): live telemetry from a
  real or SITL Abyssal over MAVLink. Requires the ``pymavlink`` package;
  if it is not installed the server falls back to the simulated feed and
  logs a clear warning.

Usage:
    python3 server.py [--host 127.0.0.1] [--port 8080]
                      [--mavlink udp:127.0.0.1:14550]

Endpoints:
    GET /                dashboard page (index.html)
    GET /api/telemetry   latest telemetry as JSON
    GET /api/health      server/feed health as JSON

English only. Standard library only (the MAVLink feed is an optional
import in mavlink_feed.py).
"""

import argparse
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from sim_feed import SimFeed

HERE = Path(__file__).resolve().parent
INDEX_HTML = HERE / "index.html"


class DashboardState:
    """Holds the active telemetry feed and the latest sample."""

    def __init__(self, feed, feed_name):
        self.feed = feed
        self.feed_name = feed_name
        self.lock = threading.Lock()
        self.latest = feed.sample()
        self.started = time.time()

    def refresh(self):
        """Poll the feed for a fresh sample (thread-safe)."""
        with self.lock:
            self.latest = self.feed.sample()
            return self.latest

    def snapshot(self):
        with self.lock:
            return dict(self.latest)


def build_feed(args):
    """Pick the telemetry feed. Returns (feed, feed_name)."""
    if args.mavlink:
        try:
            from mavlink_feed import MAVLinkFeed

            feed = MAVLinkFeed(args.mavlink)
            return feed, "mavlink:" + args.mavlink
        except ImportError as exc:
            print("WARNING: pymavlink is not installed (%s)." % exc, file=sys.stderr)
            print("WARNING: falling back to the simulated feed.", file=sys.stderr)
        except Exception as exc:  # connection problem: still serve sim data
            print("WARNING: MAVLink feed failed to start (%s)." % exc, file=sys.stderr)
            print("WARNING: falling back to the simulated feed.", file=sys.stderr)
    return SimFeed(), "simulated"


class Handler(BaseHTTPRequestHandler):
    state = None  # set by main() before serving

    def log_message(self, fmt, *args):  # keep stdout quiet
        sys.stderr.write("%s - %s\n" % (self.address_string(), fmt % args))

    def _send_json(self, payload, status=200):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_html(self, path):
        body = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self._send_html(INDEX_HTML)
        elif self.path == "/api/telemetry":
            self._send_json(self.state.refresh())
        elif self.path == "/api/health":
            snap = self.state.snapshot()
            self._send_json({
                "status": "ok",
                "feed": self.state.feed_name,
                "uptime_s": round(time.time() - self.state.started, 1),
                "last_sample_age_s": round(time.time() - snap.get("timestamp", 0), 2),
                "leak": snap.get("leak"),
            })
        else:
            self._send_json({"error": "not found"}, status=404)


def main():
    parser = argparse.ArgumentParser(description="Abyssal monitoring dashboard")
    parser.add_argument("--host", default="127.0.0.1", help="bind address")
    parser.add_argument("--port", type=int, default=8080, help="bind port")
    parser.add_argument("--mavlink", default=None,
                        help="MAVLink connection string, e.g. udp:127.0.0.1:14550")
    args = parser.parse_args()

    feed, feed_name = build_feed(args)
    Handler.state = DashboardState(feed, feed_name)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print("Abyssal dashboard at http://%s:%d/ (feed: %s)" % (args.host, args.port, feed_name))
    print("Press Ctrl-C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.shutdown()


if __name__ == "__main__":
    main()

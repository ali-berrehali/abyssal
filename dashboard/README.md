# Abyssal Web Monitoring Dashboard

Standalone dashboard showing live ROV telemetry: depth, pressure,
internal temperature, battery, leak status, mode, and position.

## Run it (no hardware needed)

```sh
python3 server.py
```

Then open http://127.0.0.1:8080/ — the page polls `/api/telemetry`
once a second. By default it runs on a built-in simulated feed, so it
works with no vehicle attached.

Options:

```sh
python3 server.py --host 127.0.0.1 --port 8080
python3 server.py --mavlink udp:127.0.0.1:14550   # live vehicle / SITL
```

## Files

| File | Role |
|---|---|
| `server.py` | HTTP server (standard library only): serves the page, `/api/telemetry`, `/api/health` |
| `index.html` | Self-contained dashboard page (no CDN, no external resources) |
| `sim_feed.py` | Simulated telemetry feed (default) |
| `mavlink_feed.py` | Live MAVLink feed (optional `pymavlink`) |
| `test_dashboard.py` | Tests: server endpoints + simulated feed |

## Telemetry fields

| Field | Simulated feed | MAVLink feed |
|---|---|---|
| `depth_m` | sine around 12 m | GLOBAL_POSITION_INT relative_alt (mm above home; depth = -relative_alt / 1000). VFR_HUD alt is MSL altitude and is not used. |
| `pressure_mbar` / `pressure_pa` | 1013.25 + 100 per metre | SCALED_PRESSURE press_abs, sanity-checked to 300–20000 hPa (outside that range it is reported as `null`, not displayed). In SITL at the default Canberra home (583 m MSL) the simulated depth sensor reads far out of range, so pressure shows as unknown there; on real hardware at sea level it reads correctly. |
| `internal_temp_c` | around 28 °C | SCALED_PRESSURE temperature (barometer temperature — an approximation of the enclosure temperature), sanity-checked to -20–85 °C (outside that range it is reported as `null`). |
| `battery_voltage_v` / `battery_current_a` / `battery_pct` | slow drain from 16.4 V | SYS_STATUS |
| `leak` | always `false` | `null` (unknown) — there is no standard MAVLink leak message on this firmware; the leak failsafe is reported as a status text + mode change |
| `mode` | SURFTRAK | HEARTBEAT custom_mode (Abyssal mode numbers) |
| `latitude` / `longitude` / `heading_deg` | slow drift | GLOBAL_POSITION_INT |
| `alt_above_seabed_m` | around 2.0 m | `null` — not in a standard MAVLink message |

Fields a feed cannot provide are `null`, never invented.

## Tests

```sh
python3 test_dashboard.py
```

Starts the server on an ephemeral port with the simulated feed and
checks `/api/telemetry` and `/api/health` plus the feed itself.
No hardware and no `pymavlink` needed.

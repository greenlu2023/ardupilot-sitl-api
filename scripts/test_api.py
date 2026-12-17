#!/usr/bin/env python3
"""CLI test tool for the ArduPilot SITL FastAPI drone control service.

Zero external dependencies (uses Python stdlib only).

Examples:
  python3 scripts/test_api.py status
  python3 scripts/test_api.py takeoff --alt 12
  python3 scripts/test_api.py land
  python3 scripts/test_api.py goto --lat 25.0347 --lon 121.5645 --alt 15
  python3 scripts/test_api.py rtl
  python3 scripts/test_api.py --auto          # Automated end-to-end flight test
  python3 scripts/test_api.py --walkthrough   # Interactive 7-step QGC acceptance guide
"""

import argparse
import json
import math
import sys
import time
import urllib.error
import urllib.request


def api_request(base_url: str, method: str, path: str, payload=None):
    url = f"{base_url.rstrip('/')}{path}"
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=35) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")
        try:
            parsed = json.loads(body)
        except json.JSONDecodeError:
            parsed = {"raw": body}
        return exc.code, parsed


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def wait_until(base_url: str, description: str, predicate, timeout: float = 60.0):
    print(f"  Waiting for {description} (timeout={timeout:.0f}s)...")
    deadline = time.time() + timeout
    last_status = None
    while time.time() < deadline:
        code, st = api_request(base_url, "GET", "/status")
        if code == 200:
            last_status = st
            if predicate(st):
                print(
                    f"  OK: mode={st['mode']} armed={st['armed']} "
                    f"alt={st['relative_alt']}m pos=({st['lat']}, {st['lon']})"
                )
                return st
        time.sleep(1.5)
    raise RuntimeError(f"Timed out waiting for {description}. Last status: {last_status}")


def run_auto_test(base_url: str) -> None:
    print("=== Automated End-to-End Flight Verification ===")
    st = wait_until(
        base_url,
        "SITL connection and GPS fix",
        lambda s: s["connected"] and (abs(s["lat"]) > 0.001 or abs(s["lon"]) > 0.001),
        timeout=40,
    )
    home_lat = st["home_lat"] or st["lat"]
    home_lon = st["home_lon"] or st["lon"]
    print(f"Home position: ({home_lat}, {home_lon})")

    print("\n[1/5] POST /takeoff (10m)")
    code, res = api_request(base_url, "POST", "/takeoff", {"altitude": 10.0})
    assert code == 200 and res.get("ok"), f"Takeoff 1 failed: {code} {res}"
    wait_until(base_url, "altitude >= 8.5m", lambda s: s["relative_alt"] >= 8.5, timeout=35)

    print("\n[2/5] POST /land")
    code, res = api_request(base_url, "POST", "/land")
    assert code == 200 and res.get("ok"), f"Land failed: {code} {res}"
    wait_until(
        base_url,
        "touchdown & disarm",
        lambda s: s["relative_alt"] <= 0.5 and not s["armed"],
        timeout=45,
    )

    print("\n[3/5] POST /takeoff (2nd takeoff, 12m)")
    code, res = api_request(base_url, "POST", "/takeoff", {"altitude": 12.0})
    assert code == 200 and res.get("ok"), f"Takeoff 2 failed: {code} {res}"
    wait_until(base_url, "altitude >= 10.0m", lambda s: s["relative_alt"] >= 10.0, timeout=35)

    target_lat = round(home_lat + 60.0 / 111111.0, 6)
    target_lon = round(home_lon + 60.0 / (111111.0 * math.cos(math.radians(home_lat))), 6)
    print(f"\n[4/5] POST /goto -> ({target_lat}, {target_lon}, alt=15m)")
    code, res = api_request(
        base_url, "POST", "/goto", {"lat": target_lat, "lon": target_lon, "alt": 15.0}
    )
    assert code == 200 and res.get("ok"), f"Goto failed: {code} {res}"
    wait_until(
        base_url,
        "arrival within 8m of target",
        lambda s: haversine_m(s["lat"], s["lon"], target_lat, target_lon) <= 8.0,
        timeout=45,
    )

    print("\n[5/5] POST /rtl")
    code, res = api_request(base_url, "POST", "/rtl")
    assert code == 200 and res.get("ok"), f"RTL failed: {code} {res}"
    wait_until(
        base_url,
        "return near home (< 8m) and landing",
        lambda s: haversine_m(s["lat"], s["lon"], home_lat, home_lon) <= 8.0
        and s["mode"] == "RTL",
        timeout=50,
    )
    print("\nALL AUTOMATED FLIGHT CHECKS PASSED!")


def run_walkthrough(base_url: str) -> None:
    print("=== Interactive 7-Step QGroundControl Acceptance Walkthrough ===")
    st = wait_until(
        base_url,
        "SITL connection and GPS fix",
        lambda s: s["connected"] and (abs(s["lat"]) > 0.001 or abs(s["lon"]) > 0.001),
        timeout=40,
    )
    home_lat = st["home_lat"] or st["lat"]
    home_lon = st["home_lon"] or st["lon"]

    input("\n[Step 1] Open QGroundControl on the host and confirm the drone is visible. Press Enter...")

    input("[Step 2] Press Enter to call POST /takeoff (10m)...")
    print(json.dumps(api_request(base_url, "POST", "/takeoff", {"altitude": 10.0})[1], indent=2))
    wait_until(base_url, "climb to >= 8.5m", lambda s: s["relative_alt"] >= 8.5, timeout=35)

    input("\n[Step 3] Press Enter to call POST /land...")
    print(json.dumps(api_request(base_url, "POST", "/land")[1], indent=2))
    wait_until(
        base_url,
        "landing & disarm",
        lambda s: s["relative_alt"] <= 0.5 and not s["armed"],
        timeout=45,
    )

    input("\n[Step 4] Press Enter to call POST /takeoff again (12m)...")
    print(json.dumps(api_request(base_url, "POST", "/takeoff", {"altitude": 12.0})[1], indent=2))
    wait_until(base_url, "climb to >= 10m", lambda s: s["relative_alt"] >= 10.0, timeout=35)

    input(
        "\n[Step 5] On QGroundControl map, click a point and use 'Go to location'. "
        "Confirm the drone flies there, then press Enter..."
    )

    target_lat = round(home_lat + 80.0 / 111111.0, 6)
    target_lon = round(home_lon + 80.0 / (111111.0 * math.cos(math.radians(home_lat))), 6)
    input(f"\n[Step 6] Press Enter to call POST /goto to ({target_lat}, {target_lon}, 15m)...")
    print(
        json.dumps(
            api_request(
                base_url, "POST", "/goto", {"lat": target_lat, "lon": target_lon, "alt": 15.0}
            )[1],
            indent=2,
        )
    )
    wait_until(
        base_url,
        "arrival within 8m of target",
        lambda s: haversine_m(s["lat"], s["lon"], target_lat, target_lon) <= 8.0,
        timeout=45,
    )

    input("\n[Step 7] Press Enter to call POST /rtl (return to launch)...")
    print(json.dumps(api_request(base_url, "POST", "/rtl")[1], indent=2))
    print("Watch QGroundControl as the drone returns to Home and lands!")


def main() -> int:
    parser = argparse.ArgumentParser(description="Test ArduPilot SITL FastAPI endpoints")
    parser.add_argument("--url", default="http://localhost:8000", help="FastAPI base URL")
    parser.add_argument("--auto", action="store_true", help="Run automated end-to-end flight test")
    parser.add_argument("--walkthrough", action="store_true", help="Run interactive 7-step QGC walkthrough")

    sub = parser.add_subparsers(dest="cmd")
    sub.add_parser("status")
    p_to = sub.add_parser("takeoff")
    p_to.add_argument("--alt", type=float, default=10.0)
    sub.add_parser("land")
    sub.add_parser("rtl")
    p_go = sub.add_parser("goto")
    p_go.add_argument("--lat", type=float, required=True)
    p_go.add_argument("--lon", type=float, required=True)
    p_go.add_argument("--alt", type=float, default=15.0)

    args = parser.parse_args()

    if args.auto:
        run_auto_test(args.url)
        return 0
    if args.walkthrough:
        run_walkthrough(args.url)
        return 0

    if args.cmd == "status" or args.cmd is None:
        code, res = api_request(args.url, "GET", "/status")
    elif args.cmd == "takeoff":
        code, res = api_request(args.url, "POST", "/takeoff", {"altitude": args.alt})
    elif args.cmd == "land":
        code, res = api_request(args.url, "POST", "/land")
    elif args.cmd == "rtl":
        code, res = api_request(args.url, "POST", "/rtl")
    elif args.cmd == "goto":
        code, res = api_request(
            args.url, "POST", "/goto", {"lat": args.lat, "lon": args.lon, "alt": args.alt}
        )
    else:
        parser.print_help()
        return 1

    print(f"HTTP {code}")
    print(json.dumps(res, indent=2))
    return 0 if 200 <= code < 300 else 1


if __name__ == "__main__":
    sys.exit(main())

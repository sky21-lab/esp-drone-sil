"""Local Three.js replay of the native fixed-wing SIL."""
import argparse
import json
import math
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

from .bindings import SilSimulator, find_sil_library
from .design import AIRFRAME, CONDITION, LOOPS, RUNWAY, configure, defaults, redesign, trim, verify_trim
from .runway import phase_trims, run_profile
from .types import FeedbackSource, FlightMode

WEB = Path(__file__).with_name("web")
# Same mission as the native CLI. North, east, altitude, speed, acceptance, loiter.
WAYPOINTS = (
    (180, 0, 100, 16, 20, 0),
    (180, 180, 115, 16, 20, 0),
    (0, 180, 110, 16, 20, 0),
    (0, 0, 100, 16, 20, 45),
)
DURATIONS = {"waypoint": 60, "stabilize": 30, "trim": 20}
FIELDS = (
    "timeSec", "truePn", "truePe", "truePd", "trueRollDeg", "truePitchDeg",
    "trueYawDeg", "trueAirspeedMps", "trueVd", "actThrottle", "actAileron",
    "actElevator", "actRudder", "navWpReached", "estPn", "estPe", "estPd",
)
# The bundled core has process-wide state. Serialize native runs across tabs.
_run_lock = threading.Lock()


def mission(values):
    angle = math.radians(values["heading"])
    c, s = math.cos(angle), math.sin(angle)
    return [(n*c-e*s, n*s+e*c, values["altitude"]+h-100, values["speed"], radius, loiter)
            for n, e, h, _, radius, loiter in WAYPOINTS]


def simulate(scenario, feedback, lib_path=None, settings=None):
    source = FeedbackSource[feedback.upper()]
    cfg = SilSimulator.default_config(lib_path)
    values = configure(cfg, {} if settings is None else settings)
    route = mission(values) if scenario == "waypoint" else []
    params = cfg.plantParams
    metadata = {
        "scenario": scenario, "feedback": feedback, "settings": values,
        "waypoints": [wp[:3] for wp in route], "span": params.wingSpan,
        "limits": [params.maxAileronRad, params.maxElevatorRad, params.maxRudderRad],
    }
    with _run_lock:
        if scenario == "runway":
            return {**metadata, **run_profile(cfg, values, lib_path, source, FIELDS)}
        result = verify_trim(cfg, values, lib_path)
        with SilSimulator(cfg, lib_path) as sim:
            trim(sim, values)
            sim.set_feedback_source(source)
            if scenario == "waypoint":
                sim.set_waypoints(route)
                sim.set_flight_mode(FlightMode.WAYPOINT)
            else:
                sim.set_flight_mode(FlightMode.STABILIZE)
                if scenario == "stabilize":
                    sim.set_setpoint(roll_deg=20, pitch_deg=max(5, result["pitch"]+3),
                                     airspeed_mps=values["speed"])
            start = sim.telemetry()
            samples = sim.run_seconds(DURATIONS[scenario], record_hz=50)
            end = sim.telemetry()
            if sim.assert_fail_count():
                raise RuntimeError("Native SIL assertion failed during flight")

    # silStepBatch samples at step 1, 21, ... . Preserve actual sample times
    # and both endpoints so seeking to zero or the last frame is exact.
    series = {
        key: [getattr(start, key), *samples[key].tolist(), getattr(end, key)]
        for key in FIELDS
    }
    return {**metadata, "trim": result, "series": series}


class ViewerHandler(SimpleHTTPRequestHandler):
    extensions_map = {**SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript"}

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEB), **kwargs)

    def do_GET(self):
        path = urlsplit(self.path).path
        if not path.startswith("/api/"):
            return super().do_GET()
        if path == "/api/design":
            cfg = SilSimulator.default_config(self.server.lib_path)
            return self.send_json({"defaults": defaults(cfg), "condition": CONDITION,
                                   "airframe": AIRFRAME, "loops": LOOPS, "runway": RUNWAY})
        self.run_api(path, {})

    def do_POST(self):
        if self.headers.get_content_type() != "application/json":
            return self.send_json({"error": "Expected JSON settings."}, 415)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 16384:
                raise ValueError
            settings = json.loads(self.rfile.read(size))
            if not isinstance(settings, dict):
                raise ValueError
        except (ValueError, RecursionError):
            return self.send_json({"error": "Invalid settings object or size."}, 400)
        self.run_api(urlsplit(self.path).path, settings)

    def run_api(self, path, settings):
        parts = path.split("/")
        lib = self.server.lib_path
        try:
            if path in ("/api/trim", "/api/redesign", "/api/runway-trim", "/api/runway-redesign") and self.command == "POST":
                cfg = SilSimulator.default_config(lib)
                values = configure(cfg, settings)
                with _run_lock:
                    if path.startswith("/api/runway-"):
                        points = phase_trims(cfg, values, lib)
                        result = {"trims": points, "trim": points["Cruise"]}
                        values.update(speed=values["cruiseSpeed"], altitude=values["cruiseHeight"])
                    else:
                        result = {"trim": verify_trim(cfg, values, lib)}
                    if path.endswith("redesign"):
                        result.update(redesign(cfg, values, lib))
            elif (len(parts) == 4 and parts[1] == "api" and (parts[2] in DURATIONS or parts[2] == "runway")
                  and parts[3] in ("truth", "kalman")):
                result = simulate(parts[2], parts[3], lib, settings)
            else:
                return self.send_error(404, "Unknown flight or feedback source")
            self.send_json(result)
        except ValueError as exc:
            self.send_json({"error": str(exc)}, 422)
        except (RuntimeError, OSError) as exc:
            self.log_error("%s", exc)
            self.send_json({"error": "Simulation failed. Check the server log."}, 500)

    def send_json(self, result, status=200):
        body = json.dumps(result, allow_nan=False, separators=(",", ":")).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--lib", help="Path to the native SIL library")
    args = parser.parse_args()
    try:
        path = str(find_sil_library(args.lib).resolve())
        with SilSimulator(lib_path=path) as sim:
            if sim.verify_bundled_math():
                parser.error("Native SIL math verification failed")
    except OSError as exc:
        parser.error(f"{exc} See Readme.md for native build instructions.")
    with ThreadingHTTPServer(("127.0.0.1", args.port), ViewerHandler) as server:
        server.lib_path = path
        print(f"Using {path}\nFlight viewer at http://127.0.0.1:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()

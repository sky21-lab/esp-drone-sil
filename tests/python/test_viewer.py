import json
import threading
import unittest
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from esp_drone_sil.bindings import find_sil_library
from esp_drone_sil.viewer import DURATIONS, ViewerHandler


class ViewerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        server = ThreadingHTTPServer(("127.0.0.1", 0), ViewerHandler)
        cls.addClassCleanup(server.server_close)
        server.lib_path = str(find_sil_library().resolve())
        cls.url = f"http://127.0.0.1:{server.server_port}"
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        cls.addClassCleanup(thread.join)
        cls.addClassCleanup(server.shutdown)

    def test_native_flights(self):
        for mission, duration in DURATIONS.items():
            for source in ("truth", "kalman"):
                with self.subTest(mission=mission, feedback=source):
                    with urlopen(f"{self.url}/api/{mission}/{source}") as response:
                        data = json.load(response)
                    samples = data["series"]
                    times = samples["timeSec"]
                    self.assertEqual(times[0], 0)
                    self.assertAlmostEqual(times[-1], duration, places=4)
                    self.assertTrue(all(b > a for a, b in zip(times, times[1:])))
                    self.assertTrue(all(len(v) == len(times) for v in samples.values()))
                    self.assertAlmostEqual(samples["truePd"][0], -100)
                    self.assertAlmostEqual(samples["trueAirspeedMps"][0], 16, places=4)
                    if source == "truth" and mission == "waypoint":
                        self.assertEqual(len(data["waypoints"]), 4)
                        self.assertEqual(samples["navWpReached"][-1], 4)
                        self.assertLess(max(samples["truePd"]), -90)
                    if source == "truth" and mission == "stabilize":
                        self.assertAlmostEqual(samples["trueRollDeg"][-1], 20, delta=1)

    def post(self, path, values):
        req = Request(self.url + "/api/" + path, data=json.dumps(values).encode(),
                      headers={"Content-Type": "application/json"})
        with urlopen(req, timeout=30) as response:
            return json.load(response)

    def test_design_workflow(self):
        with urlopen(self.url + "/api/design") as response:
            settings = json.load(response)["defaults"]
        initial = self.post("trim", settings)["trim"]
        settings.update(mass=2.5, wingSpan=1.7, speed=17, altitude=125, heading=90, altKp=1.1)
        trim = self.post("trim", settings)["trim"]
        self.assertGreater(trim["alpha"], initial["alpha"])
        self.assertLess(trim["drift"], .02)
        design = self.post("redesign", settings)
        self.assertLess(design["after"]["score"], design["before"]["score"])
        self.assertEqual(design["gains"]["altKp"], 1.1)
        settings.update(design["gains"])
        flight = self.post("waypoint/truth", settings)
        self.assertAlmostEqual(flight["span"], 1.7, places=5)
        self.assertAlmostEqual(flight["waypoints"][0][0], 0)
        self.assertEqual(flight["waypoints"][1][2], 140)
        self.assertAlmostEqual(flight["series"]["trueYawDeg"][0], 90, places=4)
        self.assertAlmostEqual(flight["series"]["actThrottle"][0]*100, trim["throttle"])
        self.assertEqual(flight["series"]["navWpReached"][-1], 4)

    def test_manual_gains_change_response_and_do_not_leak(self):
        no_roll = self.post("stabilize/truth", {"rollKp": 0, "rollKi": 0, "rollKd": 0})
        normal = self.post("stabilize/truth", {})
        self.assertLess(abs(no_roll["series"]["trueRollDeg"][-1]), 1)
        self.assertGreater(normal["series"]["trueRollDeg"][-1], 18)

    def test_runway_flight(self):
        settings = {"heading": 90, "climbSpeed": 17, "cruiseSpeed": 18, "cruiseHeight": 30,
                    "cruiseTime": 6, "approachSpeed": 15, "glideAngle": 4,
                    "flareHeight": 1, "braking": 3.5}
        points = self.post("runway-trim", settings)["trims"]
        self.assertGreater(points["Climb"]["climb"], 0)
        self.assertAlmostEqual(points["Cruise"]["climb"], 0, places=4)
        self.assertLess(points["Approach"]["climb"], 0)
        for point in points.values():
            self.assertLess(point["drift"], .02)
        for mode, inputs in (("truth", settings), ("kalman", {})):
            flight = self.post("runway/" + mode, inputs)
            events = {e["name"]: e["time"] for e in flight["phases"]}
            self.assertEqual(list(events), ["Takeoff roll", "Rotation", "Climb", "Cruise",
                                            "Approach", "Flare", "Rollout", "Stopped"])
            s = flight["series"]
            self.assertEqual(s["trueAirspeedMps"][0], 0)
            self.assertEqual(s["trueAirspeedMps"][-1], 0)
            self.assertEqual(max(s["truePd"]), 0)
            self.assertEqual(s["truePd"][-1], 0)
            self.assertAlmostEqual(events["Approach"]-events["Cruise"],
                                   flight["settings"]["cruiseTime"], delta=.021)
            if mode == "truth":
                self.assertGreater(s["truePe"][-1], 600)
                self.assertAlmostEqual(s["truePn"][-1], 0, delta=.01)
                self.assertAlmostEqual(-min(s["truePd"]), 30, delta=1)
                self.assertEqual(flight["trims"], points)

    def test_invalid_runway_inputs(self):
        for values in ({"rotateSpeed": 20}, {"takeoffPower": 40}, {"approachSpeed": 8, "mass": 4}):
            with self.subTest(values=values), self.assertRaises(HTTPError) as error:
                self.post("runway-trim", values)
            self.assertEqual(error.exception.code, 422)
            error.exception.close()

    def test_invalid_inputs(self):
        for values in ({"speed": 8, "mass": 5}, {"mass": -2}, {"mass": True},
                       {"rollKp": float("nan")}, {"Jxz": .1, "Jx": .03},
                       {"kMotor": 15}, {"simDtSec": .3}):
            with self.subTest(values=values), self.assertRaises(HTTPError) as error:
                self.post("trim", values)
            self.assertEqual(error.exception.code, 422)
            self.assertTrue(json.load(error.exception)["error"])
            error.exception.close()

    def test_local_modules_and_bad_requests(self):
        for name in ("viewer.js", "vendor/three/three.module.min.js", "vendor/three/three.core.min.js"):
            with urlopen(self.url + "/" + name) as response:
                self.assertEqual(response.headers.get_content_type(), "text/javascript")
        for path in ("/api/invalid/truth", "/api/trim/invalid", "/../bindings.py"):
            with self.assertRaises(HTTPError) as error:
                urlopen(self.url + path)
            self.assertEqual(error.exception.code, 404)
            error.exception.close()

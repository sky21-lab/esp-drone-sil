"""Straight runway departure, level segment and approach using one SIL trajectory."""
import math

from .bindings import SilSimulator
from .design import verify_trim
from .types import FlightMode, RunwayMode


def phase_trims(cfg, v, lib):
    if v["rotateSpeed"] > v["climbSpeed"]:
        raise ValueError("Rotation speed must not exceed climb speed.")
    result = {}
    for name, speed, angle in (
        ("Climb", v["climbSpeed"], v["climbAngle"]),
        ("Cruise", v["cruiseSpeed"], 0),
        ("Approach", v["approachSpeed"], -v["glideAngle"]),
    ):
        condition = dict(v, speed=speed, altitude=100)
        try:
            point = verify_trim(cfg, condition, lib, angle)
        except ValueError as exc:
            raise ValueError(f"{name} trim failed. {exc}") from exc
        if not -cfg.stabCfg.maxPitchDownDeg < point["pitch"] < cfg.stabCfg.maxPitchUpDeg:
            raise ValueError(f"{name} trim exceeds pitch limits.")
        result[name] = point
    if v["takeoffPower"] <= result["Climb"]["throttle"]:
        raise ValueError("Increase takeoff throttle above the required climb throttle.")
    return result


def run_profile(cfg, v, lib, source, fields):
    trims = phase_trims(cfg, v, lib)
    events = []
    series = {key: [] for key in fields}
    with SilSimulator(cfg, lib) as sim:
        sim.trim_path(0, 0, v["heading"], 0)
        sim.set_feedback_source(source)
        sim.set_flight_mode(FlightMode.MANUAL)
        sim.set_setpoint(manual_actuators=(0, 0, 0, v["takeoffPower"]/100))
        frame = sim.telemetry()

        def enter(name):
            events.append({"name": name, "time": frame.timeSec})
            if name in ("Rotation", "Cruise", "Approach"):
                # A change of trim resets PID integrals without moving the plant.
                point = trims["Climb" if name == "Rotation" else name]
                stab = cfg.stabCfg
                stab.trimElevator = math.radians(point["elevator"]) / cfg.plantParams.maxElevatorRad
                # The native speed loop already adds pitch feed-forward.
                stab.trimThrottle = point["throttle"]/100 - .45*math.sin(math.radians(point["pitch"]))
                sim.update_stabilizer_config(stab)
                sim.set_flight_mode(FlightMode.STABILIZE)
                sim.set_setpoint(pitch_deg=point["pitch"], airspeed_mps=point["speed"])

        enter("Takeoff roll")
        # The supervisor samples the true runway height and speed at 50 Hz.
        # The native feedback selector still drives the inner control loops.
        for _ in range(50*240):
            for key in fields:
                series[key].append(getattr(frame, key))
            phase = events[-1]["name"]
            elapsed = frame.timeSec - events[-1]["time"]
            height = -frame.truePd
            speed = frame.trueAirspeedMps
            if not math.isfinite(height + speed):
                raise ValueError(f"Flight diverged during {phase}. Review gains and airframe.")
            if phase == "Takeoff roll":
                if speed >= v["rotateSpeed"]:
                    sim.set_runway_mode(RunwayMode.ROTATE)
                    enter("Rotation")
                elif elapsed > 20:
                    raise ValueError("Rotation speed could not be reached. Check propulsion and mass.")
            elif phase == "Rollout":
                if speed == 0:
                    enter("Stopped")
                    break
            elif phase == "Rotation":
                if height > .1:
                    enter("Climb")
                elif elapsed > 6:
                    raise ValueError("No liftoff. Check rotation speed and climb settings.")
            elif height <= 0:
                if phase not in ("Flare", "Approach"):
                    enter("Ground contact")
                    break
                sim.set_runway_mode(RunwayMode.BRAKE, v["braking"])
                sim.set_flight_mode(FlightMode.MANUAL)
                sim.set_setpoint(manual_actuators=(0, 0, 0, 0))
                enter("Rollout")
            elif phase == "Climb":
                if height >= v["cruiseHeight"] - .5*trims["Climb"]["climb"]:
                    enter("Cruise")
            elif phase == "Cruise":
                if elapsed >= v["cruiseTime"]:
                    enter("Approach")
                else:
                    correction = .9*(v["cruiseHeight"]-height) + .55*frame.trueVd
                    sim.set_setpoint(pitch_deg=trims["Cruise"]["pitch"]+max(-6,min(6,correction)),
                                     airspeed_mps=v["cruiseSpeed"])
            elif phase == "Approach" and height <= v["flareHeight"]:
                sim.set_setpoint(pitch_deg=v["flarePitch"], hold_airspeed=False, throttle=0)
                enter("Flare")
            frame = sim.advance(20)
        else:
            raise ValueError("Runway flight exceeded 240 seconds. Check climb and descent settings.")
        if sim.assert_fail_count():
            raise RuntimeError("Native SIL assertion failed during runway flight")
    return {"series": series, "phases": events, "trims": trims, "trim": trims["Cruise"]}

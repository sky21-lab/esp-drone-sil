"""Airframe inputs, native trim verification and PID tuning for replay flights."""
import math

import numpy as np

from .bindings import SilSimulator
from .types import FeedbackSource, FlightMode

# Label, minimum, maximum, input increment. Values use the native SI fields.
AIRFRAME = {
    "mass": ("Mass · kg", .6, 6, .1),
    "wingArea": ("Wing area · m²", .12, .9, .01),
    "wingSpan": ("Span · m", .8, 2.8, .05),
    "chord": ("Mean chord · m", .1, .5, .01),
    "rho": ("Air density · kg/m³", .6, 1.4, .005),
    "actuatorTau": ("Servo lag · s", .005, .15, .005),
    "Jx": ("Jx · kg m²", .03, .6, .005),
    "Jy": ("Jy · kg m²", .04, .8, .005),
    "Jz": ("Jz · kg m²", .05, 1, .005),
    "Jxz": ("Jxz · kg m²", -.1, .1, .001),
    "kMotor": ("Motor speed · m/s", 15, 55, 1),
    "propArea": ("Prop area · m²", .015, .1, .001),
    "CL0": ("Lift offset", 0, .6, .01),
    "CL_alpha": ("Lift slope · 1/rad", 2, 7, .1),
    "CDp": ("Parasitic drag", .01, .12, .001),
    "oswaldE": ("Oswald efficiency", .4, 1, .01),
}
RUNWAY = {
    "rotateSpeed": ("Rotation · m/s", 7, 24, .5, 13),
    "takeoffPower": ("Takeoff throttle · %", 35, 100, 5, 80),
    "climbSpeed": ("Climb speed · m/s", 9, 26, .5, 16),
    "climbAngle": ("Climb angle · °", 3, 15, .5, 8),
    "cruiseSpeed": ("Cruise speed · m/s", 9, 26, .5, 16),
    "cruiseHeight": ("Height · m", 10, 100, 1, 24),
    "cruiseTime": ("Duration · s", 3, 45, 1, 10),
    "approachSpeed": ("Approach speed · m/s", 8, 24, .5, 14),
    "glideAngle": ("Descent angle · °", 2, 8, .5, 3),
    "flareHeight": ("Flare height · m", .3, 5, .1, 1.5),
    "flarePitch": ("Flare pitch · °", 0, 12, .5, 3),
    "braking": ("Braking · m/s²", .5, 6, .25, 2.5),
}
CONDITION = {
    "speed": ("Airspeed · m/s", 8, 28, .5),
    "altitude": ("Altitude · m", 10, 300, 5),
    "heading": ("Heading · °", 0, 360, 5),
    "response": ("Target time constant · s", .25, 1.5, .05),
}
LOOPS = {
    "roll": ("Roll", 10, 3, .25),
    "pitch": ("Pitch", 10, 3, .25),
    "rollRate": ("Roll rate", .03, .04, .0006),
    "pitchRate": ("Pitch rate", .04, .05, .0008),
    "yawRate": ("Yaw rate", .04, .04, .0006),
    "speed": ("Airspeed", .4, .25, .02),
    "alt": ("Altitude", 4, .6, 1.5),
}
TERMS = ("Kp", "Ki", "Kd")
GAINS = {loop + term: (label + " " + term, 0, maximum, None)
         for loop, (label, *limits) in LOOPS.items()
         for term, maximum in zip(TERMS, limits)}
FIELDS = {**CONDITION, **AIRFRAME, **GAINS, **RUNWAY}


def defaults(cfg):
    values = {"speed": 16, "altitude": 100, "heading": 0, "response": .5}
    values.update({key: spec[-1] for key, spec in RUNWAY.items()})
    for key in AIRFRAME:
        values[key] = float(f"{getattr(cfg.plantParams, key):.6g}")
    for key in GAINS:
        values[key] = float(f"{getattr(cfg.navCfg if key.startswith('alt') else cfg.stabCfg, key):.6g}")
    return values


def configure(cfg, changes):
    if not isinstance(changes, dict) or changes.keys() - FIELDS.keys():
        raise ValueError("Unexpected aircraft or controller setting.")
    values = defaults(cfg)
    for key, value in changes.items():
        name, low, high, *_ = FIELDS[key]
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{name} must be between {low} and {high}.")
        values[key] = value
        if key in AIRFRAME:
            setattr(cfg.plantParams, key, value)
        elif key in GAINS:
            setattr(cfg.navCfg if key.startswith("alt") else cfg.stabCfg, key, value)
    p = cfg.plantParams
    if p.Jxz**2 >= .9 * p.Jx * p.Jz:
        raise ValueError("Inertia matrix is singular or nearly singular. Reduce |Jxz|.")
    return values


def trim(sim, values, path_deg=0):
    if path_deg:
        sim.trim_path(values["speed"], values["altitude"], values["heading"], path_deg)
    else:
        sim.trim_level(values["speed"], values["altitude"], values["heading"])
    start = sim.telemetry()
    p = sim.get_config().plantParams
    if abs(start.trueAlphaDeg) >= math.degrees(p.alphaStall) - .001:
        raise ValueError("Insufficient lift before stall. Increase speed or wing area, or reduce mass.")
    if abs(start.actElevator) >= .99999:
        raise ValueError("Required trim exceeds elevator travel. Change speed or wing loading.")
    if not .05 < start.actThrottle < .99999:
        raise ValueError("Trim throttle is outside the controller range. Check motor and airspeed.")
    return {
        "pitch": start.truePitchDeg, "alpha": start.trueAlphaDeg,
        "speed": start.trueAirspeedMps, "climb": -start.trueVd,
        "elevator": math.degrees(start.actElevator * p.maxElevatorRad),
        "throttle": start.actThrottle * 100,
        "pressure": .5 * p.rho * values["speed"]**2,
        "loading": p.mass * p.gravity / p.wingArea,
    }


def verify_trim(cfg, values, lib_path, path_deg=0):
    with SilSimulator(cfg, lib_path) as sim:
        result = trim(sim, values, path_deg)
        start = sim.telemetry()
        sim.set_flight_mode(FlightMode.MANUAL)
        sim.set_setpoint(manual_actuators=(0, start.actElevator, 0, start.actThrottle))
        sim.run_seconds(2, 10)
        end = sim.telemetry()
        drift = abs(end.truePd - start.truePd - 2*start.trueVd)
        if not (drift < .02 and abs(end.trueAirspeedMps-start.trueAirspeedMps) < .02
                and abs(end.truePitchDeg-start.truePitchDeg) < .05):
            raise ValueError("Trim failed the two-second check. Adjust speed or use a shallower path.")
        result["drift"] = drift
        return result


def step_test(cfg, values, gains, lib_path):
    """Compare controllers on the same six-second, combined command step."""
    for key, value in gains.items():
        if not key.startswith("alt"):
            setattr(cfg.stabCfg, key, value)
    with SilSimulator(cfg, lib_path) as sim:
        initial = trim(sim, values)
        sim.set_feedback_source(FeedbackSource.TRUTH)
        sim.set_flight_mode(FlightMode.STABILIZE)
        sim.set_setpoint(roll_deg=15, pitch_deg=initial["pitch"]+2, airspeed_mps=values["speed"]+1)
        data = sim.run_seconds(6, 25)
    t = data["timeSec"]
    target = 1 - np.exp(-t / values["response"])
    roll = data["trueRollDeg"] / 15
    pitch = (data["truePitchDeg"] - initial["pitch"]) / 2
    speed = data["trueAirspeedMps"] - values["speed"]
    # Unitless tracking errors plus sideslip and a penalty for servo chatter.
    error = (roll-target)**2 + (pitch-target)**2 + (speed-target)**2 + (data["trueBetaDeg"]/5)**2
    effort = sum(np.mean(np.diff(data[k])**2) for k in ("actAileron", "actElevator", "actRudder"))
    score = float(np.sqrt(np.mean(error) + 2*effort))
    if not math.isfinite(score) or np.any(data["truePd"] >= 0):
        raise ValueError("Step test diverged or hit the ground. Try restoring the default gains.")
    return {"score": score, "roll": data["trueRollDeg"].tolist(),
            "pitch": (pitch*2).tolist(), "speed": speed.tolist(), "time": t.tolist()}


def redesign(cfg, values, lib_path):
    # One bounded coordinate search. Keep the existing P:I:D ratio within
    # each loop, and include the native defaults as a recovery candidate.
    original = {key: values[key] for key in GAINS}
    before = step_test(cfg, values, original, lib_path)
    best, gains = before, original
    native = defaults(SilSimulator.default_config(lib_path))
    for loop in ("rollRate", "pitchRate", "yawRate", "roll", "pitch", "speed"):
        keys = [loop + term for term in TERMS]
        base = gains
        for factor in (.7, 1.35, None):
            candidate = base.copy()
            for k in keys:
                change = native[k] if factor is None else base[k]*factor
                candidate[k] = min(GAINS[k][2], round(change, 9))
            if candidate == base:
                continue
            try:
                trial = step_test(cfg, values, candidate, lib_path)
            except ValueError:
                continue
            if trial["score"] < best["score"]:
                best, gains = trial, candidate
    return {"gains": gains, "before": before, "after": best}

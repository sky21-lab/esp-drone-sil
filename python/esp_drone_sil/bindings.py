import ctypes
import os
import platform
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .types import (
    FeedbackSource,
    FlightMode,
    FwActuators,
    FwKalmanConfig,
    FwStabilizerConfig,
    FwStabilizerSetpoint,
    FwWaypoint,
    FwWaypointNavConfig,
    RunwayMode,
    SilConfig,
    SilTelemetry,
)


def find_sil_library(explicit_path: Optional[str] = None) -> Path:
    if explicit_path:
        p = Path(explicit_path)
        if p.exists():
            return p
        raise FileNotFoundError(f"SIL library not found at {explicit_path}")

    env_path = os.environ.get("ESP_DRONE_SIL_LIB")
    if env_path and Path(env_path).exists():
        return Path(env_path)

    repo_root = Path(__file__).resolve().parents[2]
    sys_name = platform.system()
    # CMake uses PREFIX "" on all platforms.
    suffix = {"Windows": ".dll", "Darwin": ".dylib"}.get(sys_name, ".so")
    lib_name = "esp_drone_sil" + suffix
    names = [lib_name] if sys_name == "Windows" else [lib_name, "lib" + lib_name]
    candidates = [
        repo_root / folder / name
        for folder in ("build-viewer/bin", "build/bin", "build")
        for name in names
    ]
    for c in candidates:
        if c.exists():
            return c
    raise FileNotFoundError(
        f"Could not locate {lib_name}. Searched: {[str(c) for c in candidates]}. Build the C/C++ project first."
    )


def _configure_lib(lib: ctypes.CDLL) -> ctypes.CDLL:
    c_void_p = ctypes.c_void_p
    c_float = ctypes.c_float
    c_bool = ctypes.c_bool
    c_int = ctypes.c_int
    c_uint32 = ctypes.c_uint32

    lib.silCreate.argtypes = [ctypes.POINTER(SilConfig)]
    lib.silCreate.restype = c_void_p

    lib.silDestroy.argtypes = [c_void_p]
    lib.silDestroy.restype = None

    lib.silDefaultConfig.argtypes = [ctypes.POINTER(SilConfig)]
    lib.silDefaultConfig.restype = None

    lib.silReset.argtypes = [c_void_p, ctypes.POINTER(SilConfig)]
    lib.silReset.restype = None

    lib.silSetPoseEuler.argtypes = [
        c_void_p,
        c_float, c_float, c_float,
        c_float, c_float, c_float,
        c_float, c_float, c_float,
        c_float, c_float, c_float,
    ]
    lib.silSetPoseEuler.restype = None

    lib.silTrimLevel.argtypes = [c_void_p, c_float, c_float, c_float]
    lib.silTrimLevel.restype = None

    if hasattr(lib, "silTrimPath"):
        lib.silTrimPath.argtypes = [c_void_p, c_float, c_float, c_float, c_float]
        lib.silTrimPath.restype = None
        lib.silSetRunwayMode.argtypes = [c_void_p, c_int, c_float]
        lib.silSetRunwayMode.restype = None

    lib.silSetWind.argtypes = [c_void_p, c_float, c_float, c_float]
    lib.silSetWind.restype = None

    lib.silSetGpsDropout.argtypes = [c_void_p, c_bool]
    lib.silSetGpsDropout.restype = None

    lib.silSetFeedbackSource.argtypes = [c_void_p, c_int]
    lib.silSetFeedbackSource.restype = None

    lib.silSetFlightMode.argtypes = [c_void_p, c_int]
    lib.silSetFlightMode.restype = None

    lib.silSetSetpoint.argtypes = [c_void_p, ctypes.POINTER(FwStabilizerSetpoint)]
    lib.silSetSetpoint.restype = None

    lib.silGetConfig.argtypes = [c_void_p, ctypes.POINTER(SilConfig)]
    lib.silGetConfig.restype = None

    lib.silUpdateStabilizerConfig.argtypes = [c_void_p, ctypes.POINTER(FwStabilizerConfig)]
    lib.silUpdateStabilizerConfig.restype = None

    lib.silUpdateKalmanConfig.argtypes = [c_void_p, ctypes.POINTER(FwKalmanConfig)]
    lib.silUpdateKalmanConfig.restype = None

    lib.silClearWaypoints.argtypes = [c_void_p]
    lib.silClearWaypoints.restype = None

    lib.silAddWaypoint.argtypes = [c_void_p, ctypes.POINTER(FwWaypoint)]
    lib.silAddWaypoint.restype = c_bool

    lib.silSetNavConfig.argtypes = [c_void_p, ctypes.POINTER(FwWaypointNavConfig)]
    lib.silSetNavConfig.restype = None

    lib.silStepOne.argtypes = [c_void_p]
    lib.silStepOne.restype = None

    lib.silStepBatch.argtypes = [c_void_p, c_uint32, c_uint32, ctypes.POINTER(SilTelemetry), c_uint32]
    lib.silStepBatch.restype = c_uint32

    lib.silGetTelemetry.argtypes = [c_void_p, ctypes.POINTER(SilTelemetry)]
    lib.silGetTelemetry.restype = None

    lib.silGetAssertFailCount.argtypes = []
    lib.silGetAssertFailCount.restype = c_uint32

    lib.silResetAssertFailCount.argtypes = []
    lib.silResetAssertFailCount.restype = None

    lib.silVerifyBundledMath.argtypes = []
    lib.silVerifyBundledMath.restype = c_uint32

    return lib


class SilSimulator:
    """High-level Python interface to the C/C++ Fixed-Wing ESP-Drone SIL engine."""

    def __init__(self, config: Optional[SilConfig] = None, lib_path: Optional[str] = None):
        path = find_sil_library(lib_path)
        self._lib = _configure_lib(ctypes.CDLL(str(path)))
        self._lib.silResetAssertFailCount()
        cfg_ptr = ctypes.byref(config) if config is not None else None
        self._handle = self._lib.silCreate(cfg_ptr)
        if not self._handle:
            raise RuntimeError("Failed to create SIL simulator handle")

    def __enter__(self) -> "SilSimulator":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self):
        self.close()

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._lib.silDestroy(self._handle)
            self._handle = None

    @classmethod
    def default_config(cls, lib_path: Optional[str] = None) -> SilConfig:
        lib = _configure_lib(ctypes.CDLL(str(find_sil_library(lib_path))))
        cfg = SilConfig()
        lib.silDefaultConfig(ctypes.byref(cfg))
        return cfg

    def verify_bundled_math(self) -> int:
        return int(self._lib.silVerifyBundledMath())

    def assert_fail_count(self) -> int:
        return int(self._lib.silGetAssertFailCount())

    def reset(self, config: Optional[SilConfig] = None) -> None:
        cfg_ptr = ctypes.byref(config) if config is not None else None
        self._lib.silReset(self._handle, cfg_ptr)

    def get_config(self) -> SilConfig:
        cfg = SilConfig()
        self._lib.silGetConfig(self._handle, ctypes.byref(cfg))
        return cfg

    def trim_level(self, airspeed_mps: float = 16.0, altitude_m: float = 100.0, heading_deg: float = 0.0) -> None:
        self._lib.silTrimLevel(self._handle, airspeed_mps, altitude_m, heading_deg)

    def trim_path(self, speed: float, altitude: float, heading: float, path_deg: float) -> None:
        if not hasattr(self._lib, "silTrimPath"):
            raise RuntimeError("Rebuild the SIL library for runway flights")
        self._lib.silTrimPath(self._handle, speed, altitude, heading, path_deg)

    def set_runway_mode(self, mode: RunwayMode, brake_decel: float = 0.0) -> None:
        self._lib.silSetRunwayMode(self._handle, int(mode), brake_decel)

    def advance(self, steps: int) -> SilTelemetry:
        if not 1 <= steps <= 0xffffffff:
            raise ValueError("Invalid SIL step count")
        self._lib.silStepBatch(self._handle, steps, 1, None, 0)
        return self.telemetry()

    def set_pose_euler(
        self,
        pn: float, pe: float, pd: float,
        roll_deg: float, pitch_deg: float, yaw_deg: float,
        u: float, v: float, w: float,
        p_deg: float = 0.0, q_deg: float = 0.0, r_deg: float = 0.0,
    ) -> None:
        self._lib.silSetPoseEuler(
            self._handle, pn, pe, pd, roll_deg, pitch_deg, yaw_deg, u, v, w, p_deg, q_deg, r_deg
        )

    def set_wind(self, wind_n: float, wind_e: float, wind_d: float = 0.0) -> None:
        self._lib.silSetWind(self._handle, wind_n, wind_e, wind_d)

    def set_gps_dropout(self, active: bool) -> None:
        self._lib.silSetGpsDropout(self._handle, bool(active))

    def set_feedback_source(self, source: FeedbackSource) -> None:
        self._lib.silSetFeedbackSource(self._handle, int(source))

    def set_flight_mode(self, mode: FlightMode) -> None:
        self._lib.silSetFlightMode(self._handle, int(mode))

    def set_setpoint(
        self,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
        roll_rate_deg: float = 0.0,
        pitch_rate_deg: float = 0.0,
        yaw_rate_deg: float = 0.0,
        airspeed_mps: float = 16.0,
        throttle: float = 0.47,
        hold_airspeed: bool = True,
        manual_actuators: Optional[Tuple[float, float, float, float]] = None,
    ) -> None:
        sp = FwStabilizerSetpoint()
        sp.rollDeg = roll_deg
        sp.pitchDeg = pitch_deg
        sp.yawDeg = yaw_deg
        sp.rollRateDeg = roll_rate_deg
        sp.pitchRateDeg = pitch_rate_deg
        sp.yawRateDeg = yaw_rate_deg
        sp.airspeedMps = airspeed_mps
        sp.throttle = throttle
        sp.holdAirspeed = hold_airspeed
        if manual_actuators is not None:
            sp.manualActuators = FwActuators(*manual_actuators)
        self._lib.silSetSetpoint(self._handle, ctypes.byref(sp))

    def update_stabilizer_config(self, cfg: FwStabilizerConfig) -> None:
        self._lib.silUpdateStabilizerConfig(self._handle, ctypes.byref(cfg))

    def update_kalman_config(self, cfg: FwKalmanConfig) -> None:
        self._lib.silUpdateKalmanConfig(self._handle, ctypes.byref(cfg))

    def set_nav_config(self, cfg: FwWaypointNavConfig) -> None:
        self._lib.silSetNavConfig(self._handle, ctypes.byref(cfg))

    def clear_waypoints(self) -> None:
        self._lib.silClearWaypoints(self._handle)

    def add_waypoint(
        self,
        north_m: float,
        east_m: float,
        alt_m: float,
        speed_mps: float = 16.0,
        acceptance_radius_m: float = 20.0,
        loiter_radius_m: float = 0.0,
    ) -> bool:
        wp = FwWaypoint(north_m, east_m, alt_m, speed_mps, acceptance_radius_m, loiter_radius_m)
        return bool(self._lib.silAddWaypoint(self._handle, ctypes.byref(wp)))

    def set_waypoints(self, waypoints: Sequence[Tuple[float, float, float, float, float, float]]) -> None:
        self.clear_waypoints()
        for wp in waypoints:
            if not self.add_waypoint(*wp):
                raise RuntimeError("Failed to add waypoint (exceeded FW_MAX_WAYPOINTS)")

    def step(self) -> SilTelemetry:
        self._lib.silStepOne(self._handle)
        return self.telemetry()

    def telemetry(self) -> SilTelemetry:
        t = SilTelemetry()
        self._lib.silGetTelemetry(self._handle, ctypes.byref(t))
        return t

    def run_seconds(self, duration_sec: float, record_hz: float = 100.0) -> Dict[str, np.ndarray]:
        cfg = self.get_config()
        dt = cfg.simDtSec if cfg.simDtSec > 0 else 0.001
        num_steps = max(1, int(round(duration_sec / dt)))
        stride = max(1, int(round((1.0 / record_hz) / dt))) if record_hz > 0 else 1
        max_records = (num_steps + stride - 1) // stride + 1

        buf = (SilTelemetry * max_records)()
        written = self._lib.silStepBatch(self._handle, num_steps, stride, buf, max_records)
        return telemetry_array_to_dict(buf, written)


def telemetry_array_to_dict(buf: ctypes.Array, count: int) -> Dict[str, np.ndarray]:
    if count <= 0:
        return {}
    arr = np.ctypeslib.as_array(buf)[:count]
    out: Dict[str, np.ndarray] = {}
    for name in arr.dtype.names:
        out[name] = np.array(arr[name], copy=True)
    return out

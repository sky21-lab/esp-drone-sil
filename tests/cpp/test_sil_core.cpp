#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "sil_api.h"

static bool approxEqual(float a, float b, float tol) {
  return std::fabs(a - b) <= tol;
}

static float wrapDeg(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

int main() {
  std::printf("Running C++ SIL core verification tests...\n");

  // 1. Verify bundled esp-drone math functions
  uint32_t mathErr = silVerifyBundledMath();
  if (mathErr != 0) {
    std::fprintf(stderr, "FAIL: silVerifyBundledMath returned 0x%x\n", mathErr);
    return 1;
  }
  std::printf("[PASS] Bundled esp-drone DSP, math3d, num, filter functions\n");

  // 2. Verify 6-DOF Trim Hold in Manual Mode
  silConfig_t cfg;
  silDefaultConfig(&cfg);
  silHandle_t sim = silCreate(&cfg);
  assert(sim != nullptr);

  silTrimLevel(sim, 16.0f, 100.0f, 0.0f);
  silSetFlightMode(sim, FW_MODE_MANUAL);
  silTelemetry_t initTel{};
  silGetTelemetry(sim, &initTel);

  fwStabilizerSetpoint_t manSp{};
  manSp.manualActuators.aileron = initTel.actAileron;
  manSp.manualActuators.elevator = initTel.actElevator;
  manSp.manualActuators.rudder = initTel.actRudder;
  manSp.manualActuators.throttle = initTel.actThrottle;
  silSetSetpoint(sim, &manSp);

  silStepBatch(sim, 2000, 1000, nullptr, 0);
  silTelemetry_t trimTel{};
  silGetTelemetry(sim, &trimTel);
  if (!approxEqual(-trimTel.truePd, 100.0f, 0.8f) ||
      !approxEqual(trimTel.trueAirspeedMps, 16.0f, 0.5f) ||
      std::fabs(trimTel.trueRollDeg) > 1.0f) {
    std::fprintf(stderr, "FAIL: 6-DOF trim drift alt=%.2f Va=%.2f roll=%.2f\n",
                 -trimTel.truePd, trimTel.trueAirspeedMps, trimTel.trueRollDeg);
    return 1;
  }
  std::printf("[PASS] 6-DOF straight-and-level trim hold (alt=%.2fm Va=%.2fm/s)\n",
              -trimTel.truePd, trimTel.trueAirspeedMps);

  // 3. Verify Body Stabilizing + Kalman Filtering during Banked Turn & Pitch Step
  silReset(sim, &cfg);
  silTrimLevel(sim, 16.0f, 100.0f, 0.0f);
  silSetFeedbackSource(sim, SIL_FEEDBACK_KALMAN);
  silSetFlightMode(sim, FW_MODE_STABILIZE);

  fwStabilizerSetpoint_t stabSp{};
  stabSp.rollDeg = 25.0f;
  stabSp.pitchDeg = 6.0f;
  stabSp.airspeedMps = 16.0f;
  stabSp.holdAirspeed = true;
  silSetSetpoint(sim, &stabSp);

  std::vector<silTelemetry_t> log(400);
  uint32_t n = silStepBatch(sim, 4000, 10, log.data(), static_cast<uint32_t>(log.size()));
  assert(n > 100);
  const auto &endStab = log[n - 1];
  float rollErr = std::fabs(endStab.trueRollDeg - 25.0f);
  float pitchErr = std::fabs(endStab.truePitchDeg - 6.0f);
  float ekfRollErr = std::fabs(endStab.estRollDeg - endStab.trueRollDeg);
  float ekfPitchErr = std::fabs(endStab.estPitchDeg - endStab.truePitchDeg);
  float ekfYawErr = std::fabs(wrapDeg(endStab.estYawDeg - endStab.trueYawDeg));

  if (rollErr > 2.5f || pitchErr > 2.5f || ekfRollErr > 3.0f || ekfPitchErr > 3.0f || ekfYawErr > 5.0f) {
    std::fprintf(stderr, "FAIL: Stabilize/EKF roll=(true %.2f est %.2f) pitch=(true %.2f est %.2f) yaw=(true %.2f est %.2f)\n",
                 endStab.trueRollDeg, endStab.estRollDeg,
                 endStab.truePitchDeg, endStab.estPitchDeg,
                 endStab.trueYawDeg, endStab.estYawDeg);
    return 1;
  }
  std::printf("[PASS] Body Stabilizing + Kalman Filter (roll=%.2f/est=%.2f, pitch=%.2f/est=%.2f, yaw=%.2f/est=%.2f)\n",
              endStab.trueRollDeg, endStab.estRollDeg,
              endStab.truePitchDeg, endStab.estPitchDeg,
              endStab.trueYawDeg, endStab.estYawDeg);

  // 4. Verify Waypoint Navigation Closed-Loop with Kalman Estimator
  silReset(sim, &cfg);
  silTrimLevel(sim, 16.0f, 100.0f, 0.0f);
  silSetFeedbackSource(sim, SIL_FEEDBACK_KALMAN);
  silSetFlightMode(sim, FW_MODE_WAYPOINT);

  fwWaypoint_t wps[3] = {
    {160.0f,   0.0f, 100.0f, 16.0f, 22.0f, 0.0f},
    {160.0f, 160.0f, 115.0f, 16.0f, 22.0f, 0.0f},
    {  0.0f, 160.0f, 105.0f, 16.0f, 22.0f, 40.0f}
  };
  for (const auto &wp : wps) {
    assert(silAddWaypoint(sim, &wp));
  }

  silStepBatch(sim, 40000, 1000, nullptr, 0); // 40 seconds
  silTelemetry_t navEnd{};
  silGetTelemetry(sim, &navEnd);
  if (navEnd.navWpReached < 3 || silGetAssertFailCount() != 0) {
    std::fprintf(stderr, "FAIL: Waypoint Nav reached=%u/3 assertFails=%u\n",
                 navEnd.navWpReached, silGetAssertFailCount());
    return 1;
  }
  std::printf("[PASS] Waypoint Navigation closed-loop (reached %u/3 waypoints, assertFails=%u)\n",
              navEnd.navWpReached, silGetAssertFailCount());

  silDestroy(sim);
  std::printf("All C++ SIL tests PASSED!\n");
  return 0;
}

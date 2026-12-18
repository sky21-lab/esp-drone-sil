#include "sil_api.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static void printUsage(const char *exe) {
  std::printf("Usage: %s [--scenario trim|stabilize|waypoint] [--seconds N]\n", exe);
}

int main(int argc, char **argv) {
  const char *scenario = "waypoint";
  float durationSec = 40.0f;

  for (int i = 1; i < argc; i++) {
    if (std::strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
      scenario = argv[++i];
    } else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
      durationSec = static_cast<float>(std::atof(argv[++i]));
    } else if (std::strcmp(argv[i], "--help") == 0) {
      printUsage(argv[0]);
      return 0;
    }
  }

  uint32_t mathErr = silVerifyBundledMath();
  if (mathErr != 0) {
    std::fprintf(stderr, "Bundled esp-drone math verification failed: 0x%x\n", mathErr);
    return 1;
  }

  silConfig_t cfg;
  silDefaultConfig(&cfg);
  silHandle_t sim = silCreate(&cfg);
  if (!sim) {
    std::fprintf(stderr, "Failed to allocate SIL instance\n");
    return 1;
  }

  silTrimLevel(sim, 16.0f, 100.0f, 0.0f);

  if (std::strcmp(scenario, "stabilize") == 0) {
    silSetFlightMode(sim, FW_MODE_STABILIZE);
    fwStabilizerSetpoint_t sp{};
    sp.rollDeg = 20.0f;
    sp.pitchDeg = 5.0f;
    sp.airspeedMps = 16.0f;
    sp.holdAirspeed = true;
    silSetSetpoint(sim, &sp);
  } else if (std::strcmp(scenario, "waypoint") == 0) {
    silSetFlightMode(sim, FW_MODE_WAYPOINT);
    fwWaypoint_t wps[4] = {
      {180.0f,   0.0f, 100.0f, 16.0f, 20.0f, 0.0f},
      {180.0f, 180.0f, 115.0f, 16.0f, 20.0f, 0.0f},
      {  0.0f, 180.0f, 110.0f, 16.0f, 20.0f, 0.0f},
      {  0.0f,   0.0f, 100.0f, 16.0f, 20.0f, 45.0f}
    };
    for (const auto &wp : wps) {
      silAddWaypoint(sim, &wp);
    }
  } else {
    silSetFlightMode(sim, FW_MODE_STABILIZE);
  }

  const uint32_t totalSteps = static_cast<uint32_t>(durationSec / cfg.simDtSec);
  const uint32_t stride = 100; // 10 Hz summary
  std::vector<silTelemetry_t> log((totalSteps / stride) + 2);
  uint32_t count = silStepBatch(sim, totalSteps, stride, log.data(), static_cast<uint32_t>(log.size()));

  std::printf("t(s),pn(m),pe(m),alt(m),va(m/s),roll(deg),pitch(deg),yaw(deg),estRoll,estPitch,estYaw,wp,wpReached\n");
  for (uint32_t i = 0; i < count; i += 10) {
    const auto &r = log[i];
    std::printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u\n",
                r.timeSec, r.truePn, r.truePe, -r.truePd, r.trueAirspeedMps,
                r.trueRollDeg, r.truePitchDeg, r.trueYawDeg,
                r.estRollDeg, r.estPitchDeg, r.estYawDeg,
                r.navActiveWp, r.navWpReached);
  }

  silTelemetry_t finalTel{};
  silGetTelemetry(sim, &finalTel);
  std::printf("Final t=%.2fs pos=(%.1f, %.1f, %.1f)m wpReached=%u assertFails=%u\n",
              finalTel.timeSec, finalTel.truePn, finalTel.truePe, -finalTel.truePd,
              finalTel.navWpReached, silGetAssertFailCount());

  silDestroy(sim);
  return 0;
}

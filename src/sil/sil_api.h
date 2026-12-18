#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sil_loop.h"

#ifdef _WIN32
  #ifdef ESP_DRONE_SIL_EXPORTS
    #define SIL_API __declspec(dllexport)
  #else
    #define SIL_API __declspec(dllimport)
  #endif
#else
  #define SIL_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef void* silHandle_t;

SIL_API silHandle_t silCreate(const silConfig_t *cfg);
SIL_API void silDestroy(silHandle_t handle);
SIL_API void silDefaultConfig(silConfig_t *cfgOut);
SIL_API void silReset(silHandle_t handle, const silConfig_t *cfg);

SIL_API void silSetPoseEuler(silHandle_t handle,
                             float pn, float pe, float pd,
                             float rollDeg, float pitchDeg, float yawDeg,
                             float u, float v, float w,
                             float pDeg, float qDeg, float rDeg);

SIL_API void silTrimLevel(silHandle_t handle,
                          float targetAirspeed,
                          float altitudeM,
                          float headingDeg);

SIL_API void silSetWind(silHandle_t handle, float windN, float windE, float windD);
// Zero speed starts at rest on the runway. Otherwise use steady flight trim.
SIL_API void silTrimPath(silHandle_t handle, float speed, float altitude, float headingDeg, float pathDeg);
SIL_API void silSetRunwayMode(silHandle_t handle, fwRunwayMode_t mode, float brakeDecel);
SIL_API void silSetGpsDropout(silHandle_t handle, bool dropoutActive);
SIL_API void silSetFeedbackSource(silHandle_t handle, silFeedbackSource_t source);
SIL_API void silSetFlightMode(silHandle_t handle, fwFlightMode_t mode);

SIL_API void silSetSetpoint(silHandle_t handle, const fwStabilizerSetpoint_t *sp);
SIL_API void silGetConfig(silHandle_t handle, silConfig_t *cfgOut);
SIL_API void silUpdateStabilizerConfig(silHandle_t handle, const fwStabilizerConfig_t *stabCfg);
SIL_API void silUpdateKalmanConfig(silHandle_t handle, const fwKalmanConfig_t *kalmanCfg);

SIL_API void silClearWaypoints(silHandle_t handle);
SIL_API bool silAddWaypoint(silHandle_t handle, const fwWaypoint_t *wp);
SIL_API void silSetNavConfig(silHandle_t handle, const fwWaypointNavConfig_t *navCfg);

SIL_API void silStepOne(silHandle_t handle);
SIL_API uint32_t silStepBatch(silHandle_t handle,
                              uint32_t numSteps,
                              uint32_t recordStride,
                              silTelemetry_t *outRecords,
                              uint32_t maxRecords);

SIL_API void silGetTelemetry(silHandle_t handle, silTelemetry_t *outTelemetry);
SIL_API uint32_t silGetAssertFailCount(void);
SIL_API void silResetAssertFailCount(void);

/**
 * Exercise bundled esp-drone DSP, math3d, filter, and num utilities.
 * Returns 0 if all internal checks pass, non-zero bitmask otherwise.
 */
SIL_API uint32_t silVerifyBundledMath(void);

#ifdef __cplusplus
}
#endif

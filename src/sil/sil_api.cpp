#define ESP_DRONE_SIL_EXPORTS
#include "sil_api.h"

#include <cmath>
#include <cstring>
#include <new>

extern "C" {
#include "cf_math.h"
#include "cfassert.h"
#include "filter.h"
#include "math3d.h"
#include "num.h"
}

static silContext_t* asCtx(silHandle_t handle) {
  return static_cast<silContext_t*>(handle);
}

silHandle_t silCreate(const silConfig_t *cfg) {
  silContext_t *ctx = new (std::nothrow) silContext_t();
  if (!ctx) return nullptr;
  silInit(ctx, cfg);
  return ctx;
}

void silDestroy(silHandle_t handle) {
  delete asCtx(handle);
}

void silDefaultConfig(silConfig_t *cfgOut) {
  silGetDefaultConfig(cfgOut);
}

void silReset(silHandle_t handle, const silConfig_t *cfg) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  silInit(ctx, cfg);
}

void silSetPoseEuler(silHandle_t handle,
                     float pn, float pe, float pd,
                     float rollDeg, float pitchDeg, float yawDeg,
                     float u, float v, float w,
                     float pDeg, float qDeg, float rDeg) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  fw6dofSetPoseEuler(&ctx->plant,
                     pn, pe, pd,
                     rollDeg * DEG_TO_RAD,
                     pitchDeg * DEG_TO_RAD,
                     yawDeg * DEG_TO_RAD,
                     u, v, w,
                     pDeg * DEG_TO_RAD,
                     qDeg * DEG_TO_RAD,
                     rDeg * DEG_TO_RAD);
}

void silTrimLevel(silHandle_t handle,
                  float targetAirspeed,
                  float altitudeM,
                  float headingDeg) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  silTrimAndSyncEstimator(ctx, targetAirspeed, altitudeM, headingDeg);
}

void silTrimPath(silHandle_t handle, float speed, float altitude, float headingDeg, float pathDeg) {
  silInitFlightPath(asCtx(handle), speed, altitude, headingDeg, pathDeg);
}

void silSetRunwayMode(silHandle_t handle, fwRunwayMode_t mode, float brakeDecel) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  ctx->plant.runwayMode = mode;
  ctx->plant.brakeDecel = brakeDecel;
}

void silSetWind(silHandle_t handle, float windN, float windE, float windD) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  ctx->plant.wind.windN = windN;
  ctx->plant.wind.windE = windE;
  ctx->plant.wind.windD = windD;
}

void silSetGpsDropout(silHandle_t handle, bool dropoutActive) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  ctx->sensors.gps.cfg.dropoutActive = dropoutActive;
}

void silSetFeedbackSource(silHandle_t handle, silFeedbackSource_t source) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  ctx->cfg.feedbackSource = source;
}

void silSetFlightMode(silHandle_t handle, fwFlightMode_t mode) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  fwStabilizerSetMode(&ctx->stabilizer, mode);
}

void silSetSetpoint(silHandle_t handle, const fwStabilizerSetpoint_t *sp) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx || !sp) return;
  ctx->setpoint = *sp;
}

void silGetConfig(silHandle_t handle, silConfig_t *cfgOut) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx || !cfgOut) return;
  *cfgOut = ctx->cfg;
}

void silUpdateStabilizerConfig(silHandle_t handle, const fwStabilizerConfig_t *stabCfg) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx || !stabCfg) return;
  fwFlightMode_t prevMode = ctx->stabilizer.mode;
  fwStabilizerInit(&ctx->stabilizer, stabCfg);
  fwStabilizerSetMode(&ctx->stabilizer, prevMode);
}

void silUpdateKalmanConfig(silHandle_t handle, const fwKalmanConfig_t *kalmanCfg) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx || !kalmanCfg) return;
  ctx->cfg.kalmanCfg = *kalmanCfg;
  fwKalmanInit(&ctx->kalman, kalmanCfg);
}

void silClearWaypoints(silHandle_t handle) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  fwWaypointNavClear(&ctx->nav);
}

bool silAddWaypoint(silHandle_t handle, const fwWaypoint_t *wp) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx || !wp) return false;
  return fwWaypointNavAdd(&ctx->nav, wp);
}

void silSetNavConfig(silHandle_t handle, const fwWaypointNavConfig_t *navCfg) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx || !navCfg) return;
  ctx->cfg.navCfg = *navCfg;
  ctx->nav.cfg = *navCfg;
}

void silStepOne(silHandle_t handle) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return;
  silStep(ctx);
}

uint32_t silStepBatch(silHandle_t handle,
                      uint32_t numSteps,
                      uint32_t recordStride,
                      silTelemetry_t *outRecords,
                      uint32_t maxRecords) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx) return 0;
  if (recordStride == 0) recordStride = 1;

  uint32_t written = 0;
  for (uint32_t i = 0; i < numSteps; i++) {
    silStep(ctx);
    if (outRecords && written < maxRecords && ((i % recordStride) == 0)) {
      outRecords[written++] = ctx->telemetry;
    }
  }
  return written;
}

void silGetTelemetry(silHandle_t handle, silTelemetry_t *outTelemetry) {
  silContext_t *ctx = asCtx(handle);
  if (!ctx || !outTelemetry) return;
  *outTelemetry = ctx->telemetry;
}

uint32_t silGetAssertFailCount(void) {
  return silAssertGetFailCount();
}

void silResetAssertFailCount(void) {
  silAssertResetFailCount();
}

uint32_t silVerifyBundledMath(void) {
  uint32_t errMask = 0;

  // 1. Test dsp_lib matrix multiply, transpose, and inverse
  alignas(4) float aData[9] = {
    2.0f, 1.0f, 0.0f,
    0.0f, 3.0f, 1.0f,
    1.0f, 0.0f, 2.0f
  };
  alignas(4) float aCopyData[9];
  std::memcpy(aCopyData, aData, sizeof(aData));

  alignas(4) float aInvData[9] = {0};
  alignas(4) float prodData[9] = {0};
  alignas(4) float transData[9] = {0};

  dsp_matrix_instance_f32 mA = {3, 3, aData};
  dsp_matrix_instance_f32 mACopy = {3, 3, aCopyData};
  dsp_matrix_instance_f32 mAInv = {3, 3, aInvData};
  dsp_matrix_instance_f32 mProd = {3, 3, prodData};
  dsp_matrix_instance_f32 mTrans = {3, 3, transData};

  mat_inv(&mA, &mAInv);
  mat_mult(&mACopy, &mAInv, &mProd);
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      float expected = (r == c) ? 1.0f : 0.0f;
      if (std::fabs(prodData[r * 3 + c] - expected) > 1e-4f) {
        errMask |= (1u << 0);
      }
    }
  }

  mat_trans(&mACopy, &mTrans);
  if (std::fabs(transData[1 * 3 + 0] - 1.0f) > 1e-5f ||
      std::fabs(transData[0 * 3 + 2] - 1.0f) > 1e-5f) {
    errMask |= (1u << 1);
  }

  // 2. Test dsp_sin_f32, dsp_cos_f32, cf_sqrt
  float s = dsp_sin_f32(0.5f);
  float c = dsp_cos_f32(0.5f);
  if (std::fabs(s - std::sin(0.5f)) > 5e-4f ||
      std::fabs(c - std::cos(0.5f)) > 5e-4f ||
      std::fabs(cf_sqrt(9.0f) - 3.0f) > 1e-5f) {
    errMask |= (1u << 2);
  }

  // 3. Test math3d vectors, matrices, quaternions
  struct vec v = mkvec(1.0f, 0.0f, 0.0f);
  struct quat qz = qaxisangle(mkvec(0.0f, 0.0f, 1.0f), PI / 2.0f);
  struct vec vr = qvrot(qz, v);
  if (std::fabs(vr.x) > 1e-5f || std::fabs(vr.y - 1.0f) > 1e-5f || std::fabs(vr.z) > 1e-5f) {
    errMask |= (1u << 3);
  }

  // 4. Test num.c (constrain, deadband, fp16)
  if (std::fabs(constrain(5.0f, -1.0f, 2.0f) - 2.0f) > 1e-6f ||
      std::fabs(deadband(0.2f, 0.5f)) > 1e-6f ||
      std::fabs(deadband(1.5f, 0.5f) - 1.0f) > 1e-6f) {
    errMask |= (1u << 4);
  }

  // 5. Test filter.c (lpf2p convergence on DC step)
  lpf2pData lpf;
  lpf2pInit(&lpf, 1000.0f, 30.0f);
  float y = 0.0f;
  for (int i = 0; i < 500; i++) {
    y = lpf2pApply(&lpf, 10.0f);
  }
  if (std::fabs(y - 10.0f) > 1e-3f) {
    errMask |= (1u << 5);
  }

  return errMask;
}

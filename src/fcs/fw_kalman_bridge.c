#include "fw_kalman_bridge.h"

#include <math.h>
#include <string.h>
#include "physicalConstants.h"

static float wrapPi(float a) {
  while (a > M_PI_F)  a -= 2.0f * M_PI_F;
  while (a < -M_PI_F) a += 2.0f * M_PI_F;
  return a;
}

void fwKalmanGetDefaultConfig(fwKalmanConfig_t *cfg) {
  if (!cfg) return;
  memset(cfg, 0, sizeof(*cfg));
  kalmanCoreGetDefaultConfig(&cfg->coreCfg);

  cfg->coreCfg.procNoiseAcc_xy = 0.6f;
  cfg->coreCfg.procNoiseAcc_z  = 0.8f;
  cfg->coreCfg.procNoiseVel    = 0.05f;
  cfg->coreCfg.procNoisePos    = 0.01f;
  cfg->coreCfg.procNoiseAtt    = 0.002f;
  cfg->coreCfg.measNoiseGyro_rollpitch = 0.03f;
  cfg->coreCfg.measNoiseGyro_yaw       = 0.04f;
  cfg->coreCfg.disableZeroReversion    = true;

  cfg->estimatorRateHz    = 250.0f;
  cfg->gpsPosStdHorizM    = 1.5f;
  cfg->gpsPosStdVertM     = 2.5f;
  cfg->gpsVelStdHorizMps  = 0.18f;
  cfg->gpsVelStdVertMps   = 0.25f;
  cfg->magYawStdRad       = 0.06f;
  cfg->accelGravStdMps2   = 0.8f;

  cfg->enableGpsPosFusion    = true;
  cfg->enableGpsVelFusion    = true;
  cfg->enableMagYawFusion    = true;
  cfg->enableAccelGravFusion = true;

  cfg->maxPosBoundM   = 20000.0f;
  cfg->maxVelBoundMps = 120.0f;
}

void fwKalmanInit(fwKalmanBridge_t *bridge, const fwKalmanConfig_t *cfg) {
  if (!bridge) return;
  fwKalmanConfig_t localCfg;
  if (cfg) {
    localCfg = *cfg;
  } else {
    fwKalmanGetDefaultConfig(&localCfg);
  }
  memset(bridge, 0, sizeof(*bridge));
  bridge->cfg = localCfg;
  kalmanSupervisorSetBounds(bridge->cfg.maxPosBoundM, bridge->cfg.maxVelBoundMps);
  kalmanCoreInitWithConfig(&bridge->core, &bridge->cfg.coreCfg);
  Axis3f zeroAcc = {.axis = {0.0f, 0.0f, 1.0f}};
  kalmanCoreExternalizeState(&bridge->core, &bridge->cfState, &zeroAcc, 0);
}

static void extractAerospaceOutputs(fwKalmanBridge_t *bridge) {
  const state_t *s = &bridge->cfState;
  fwKalmanOutput_t *o = &bridge->out;

  // ENU (x=East, y=North, z=Up) -> NED (pn=North, pe=East, pd=-Up)
  o->pn = s->position.y;
  o->pe = s->position.x;
  o->pd = -s->position.z;

  o->vn = s->velocity.y;
  o->ve = s->velocity.x;
  o->vd = -s->velocity.z;
  o->groundSpeedMps = sqrtf(o->vn * o->vn + o->ve * o->ve);

  // Attitude: esp-drone externalizes roll (+RWD), pitch (+nose up), yaw_enu (CCW from East)
  o->rollRad  = s->attitude.roll * DEG_TO_RAD;
  o->pitchRad = s->attitude.pitch * DEG_TO_RAD;
  const float yawEnuRad = s->attitude.yaw * DEG_TO_RAD;
  o->yawRad   = wrapPi(M_PI_2_F - yawEnuRad);

  o->posStdDiag[0] = sqrtf(fmaxf(bridge->core.P[KC_STATE_X][KC_STATE_X], 0.0f));
  o->posStdDiag[1] = sqrtf(fmaxf(bridge->core.P[KC_STATE_Y][KC_STATE_Y], 0.0f));
  o->posStdDiag[2] = sqrtf(fmaxf(bridge->core.P[KC_STATE_Z][KC_STATE_Z], 0.0f));
  o->attStdDiag[0] = sqrtf(fmaxf(bridge->core.P[KC_STATE_D0][KC_STATE_D0], 0.0f));
  o->attStdDiag[1] = sqrtf(fmaxf(bridge->core.P[KC_STATE_D1][KC_STATE_D1], 0.0f));
  o->attStdDiag[2] = sqrtf(fmaxf(bridge->core.P[KC_STATE_D2][KC_STATE_D2], 0.0f));
}

void fwKalmanStep(fwKalmanBridge_t *bridge, const sensorsSimSuite_t *sensors, float dt) {
  if (!bridge || !sensors || dt <= 0.0f) return;

  // Accumulate IMU (MPU6050) readings in esp-drone FLU frame
  bridge->accAccumG.x += sensors->crazyflieSensorData.acc.x;
  bridge->accAccumG.y += sensors->crazyflieSensorData.acc.y;
  bridge->accAccumG.z += sensors->crazyflieSensorData.acc.z;
  bridge->gyroAccumDeg.x += sensors->crazyflieSensorData.gyro.x;
  bridge->gyroAccumDeg.y += sensors->crazyflieSensorData.gyro.y;
  bridge->gyroAccumDeg.z += sensors->crazyflieSensorData.gyro.z;
  bridge->imuAccumCount++;

  bridge->accumTimeSec += (double)dt;
  const float estPeriod = (bridge->cfg.estimatorRateHz > 0.0f) ? (1.0f / bridge->cfg.estimatorRateHz) : dt;

  bool didUpdate = false;
  Axis3f latestAccG = sensors->crazyflieSensorData.acc;

  if (bridge->accumTimeSec + 1e-9 >= (double)estPeriod && bridge->imuAccumCount > 0) {
    const float predDt = (float)bridge->accumTimeSec;
    bridge->accumTimeSec = 0.0;

    const float invN = 1.0f / (float)bridge->imuAccumCount;
    Axis3f accMps2 = {
      .x = bridge->accAccumG.x * invN * GRAVITY_MAGNITUDE,
      .y = bridge->accAccumG.y * invN * GRAVITY_MAGNITUDE,
      .z = bridge->accAccumG.z * invN * GRAVITY_MAGNITUDE
    };
    Axis3f gyroRad = {
      .x = bridge->gyroAccumDeg.x * invN * DEG_TO_RAD,
      .y = bridge->gyroAccumDeg.y * invN * DEG_TO_RAD,
      .z = bridge->gyroAccumDeg.z * invN * DEG_TO_RAD
    };

    bridge->accAccumG = (Axis3f){.axis = {0.0f, 0.0f, 0.0f}};
    bridge->gyroAccumDeg = (Axis3f){.axis = {0.0f, 0.0f, 0.0f}};
    bridge->imuAccumCount = 0;

    // Predict using full 3-axis accelerometer (quadIsFlying = false, with disableZeroReversion = true)
    kalmanCorePredict(&bridge->core, 0.0f, &accMps2, &gyroRad, predDt, false);
    kalmanCoreAddProcessNoise(&bridge->core, predDt);
    bridge->out.predictCount++;
    didUpdate = true;

    // Centrifugal-compensated gravity alignment in FLU body frame
    if (bridge->cfg.enableAccelGravFusion) {
      const float px = bridge->core.S[KC_STATE_PX];
      const float py = bridge->core.S[KC_STATE_PY];
      const float pz = bridge->core.S[KC_STATE_PZ];
      // omega x p in FLU
      const float wxpx = gyroRad.y * pz - gyroRad.z * py;
      const float wxpy = gyroRad.z * px - gyroRad.x * pz;
      const float wxpz = gyroRad.x * py - gyroRad.y * px;

      const float gx = accMps2.x - wxpx;
      const float gy = accMps2.y - wxpy;
      const float gz = accMps2.z - wxpz;
      const float gMag = sqrtf(gx*gx + gy*gy + gz*gz);
      const float gErr = fabsf(gMag - GRAVITY_MAGNITUDE);
      if (gMag > 3.0f && gErr < 3.5f) {
        Axis3f gravG = {
          .x = gx / GRAVITY_MAGNITUDE,
          .y = gy / GRAVITY_MAGNITUDE,
          .z = gz / GRAVITY_MAGNITUDE
        };
        // Adapt stdDev based on non-gravitational linear acceleration residual
        const float stdG = bridge->cfg.accelGravStdMps2 * (1.0f + 4.0f * gErr * gErr);
        kalmanCoreUpdateWithAccelGravity(&bridge->core, &gravG, stdG);
        bridge->out.gravUpdateCount++;
      }
    }
  }

  // QMC5883P Magnetometer tilt-compensated yaw update
  if (bridge->cfg.enableMagYawFusion && sensors->qmcOut.dataReady) {
    // Use current estimated roll & pitch (in FRD aerospace convention)
    const float phi = bridge->out.rollRad;
    const float theta = bridge->out.pitchRad;
    const float cp = cosf(phi), sp = sinf(phi);
    const float ct = cosf(theta), st = sinf(theta);

    // magOut.magGauss is in Body FRD
    const float mx = sensors->qmcOut.magGauss[0];
    const float my = sensors->qmcOut.magGauss[1];
    const float mz = sensors->qmcOut.magGauss[2];

    const float mxh = mx * ct + my * sp * st + mz * cp * st;
    const float myh = my * cp - mz * sp;
    if ((mxh*mxh + myh*myh) > 1e-4f) {
      const float psiMeasNed = atan2f(-myh, mxh);
      const float yawMeasEnu = wrapPi(M_PI_2_F - psiMeasNed);
      const float yawEstEnu  = bridge->cfState.attitude.yaw * DEG_TO_RAD;

      yawErrorMeasurement_t yawErr = {
        .timestamp = bridge->tick,
        .yawError = wrapPi(yawEstEnu - yawMeasEnu),
        .stdDev = bridge->cfg.magYawStdRad
      };
      kalmanCoreUpdateWithYawError(&bridge->core, &yawErr);
      bridge->out.magUpdateCount++;
      didUpdate = true;
    }
  }

  // GPS6MV2 (NEO-6M) Position and Velocity updates
  if (sensors->gpsOut.dataReady && sensors->gpsOut.fixType >= 3) {
    if (bridge->cfg.enableGpsPosFusion) {
      positionMeasurement_t posMeas = {
        .x = sensors->gpsOut.posNed[1],   // ENU X = East
        .y = sensors->gpsOut.posNed[0],   // ENU Y = North
        .z = -sensors->gpsOut.posNed[2],  // ENU Z = Up
        .stdDev = bridge->cfg.gpsPosStdHorizM
      };
      // Update X, Y with horizontal stdDev and Z with vertical stdDev
      kalmanCoreUpdateWithPosition(&bridge->core, &posMeas);
      heightMeasurement_t hMeas = {
        .timestamp = bridge->tick,
        .height = -sensors->gpsOut.posNed[2],
        .stdDev = bridge->cfg.gpsPosStdVertM
      };
      kalmanCoreUpdateWithAbsoluteHeight(&bridge->core, &hMeas);
      didUpdate = true;
    }

    if (bridge->cfg.enableGpsVelFusion) {
      velocity_t velMeas = {
        .timestamp = bridge->tick,
        .x = sensors->gpsOut.velNed[1],   // ENU vX = vE
        .y = sensors->gpsOut.velNed[0],   // ENU vY = vN
        .z = -sensors->gpsOut.velNed[2]   // ENU vZ = -vD
      };
      kalmanCoreUpdateWithVelocity(&bridge->core, &velMeas,
                                   bridge->cfg.gpsVelStdHorizMps,
                                   bridge->cfg.gpsVelStdVertMps);
      didUpdate = true;
    }

    bridge->out.gpsUpdateCount++;
    bridge->gpsFirstFixReceived = true;
  }

  if (didUpdate) {
    kalmanCoreFinalize(&bridge->core, bridge->tick);
    if (!kalmanSupervisorIsStateWithinBounds(&bridge->core)) {
      kalmanCoreInitWithConfig(&bridge->core, &bridge->cfg.coreCfg);
      bridge->out.supervisorResetCount++;
    }
    kalmanCoreExternalizeState(&bridge->core, &bridge->cfState, &latestAccG, bridge->tick);
    extractAerospaceOutputs(bridge);
  }

  bridge->tick++;
}

#include "sil_loop.h"

#include <math.h>
#include <string.h>
#include "physicalConstants.h"

#define SIL_RAD_TO_DEG (180.0f / M_PI_F)

static float wrapDeg180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void silGetDefaultConfig(silConfig_t *cfg) {
  if (!cfg) return;
  memset(cfg, 0, sizeof(*cfg));
  cfg->simDtSec = 0.001f; // 1000 Hz closed-loop plant & sensor cadence
  cfg->feedbackSource = SIL_FEEDBACK_KALMAN;
  cfg->runSensfusion6Compare = true;

  fw6dofGetDefaultParams(&cfg->plantParams);
  sensorsSimGetDefaultConfig(&cfg->sensorCfg);
  fwKalmanGetDefaultConfig(&cfg->kalmanCfg);
  fwStabilizerGetDefaultConfig(&cfg->stabCfg);
  fwWaypointNavGetDefaultConfig(&cfg->navCfg);
}

static void captureTelemetry(silContext_t *ctx) {
  silTelemetry_t *t = &ctx->telemetry;
  const fw6dofState_t *p = &ctx->plant.state;
  const sensorsSimSuite_t *s = &ctx->sensors;
  const fwKalmanOutput_t *k = &ctx->kalman.out;
  const fwWaypointNavStatus_t *n = &ctx->nav.status;

  t->timeSec = p->simTimeSec;
  t->stepCount = ctx->stepCount;

  t->truePn = p->pn;
  t->truePe = p->pe;
  t->truePd = p->pd;
  t->trueVn = p->vn;
  t->trueVe = p->ve;
  t->trueVd = p->vd;
  t->trueRollDeg = p->roll * SIL_RAD_TO_DEG;
  t->truePitchDeg = p->pitch * SIL_RAD_TO_DEG;
  t->trueYawDeg = wrapDeg180(p->yaw * SIL_RAD_TO_DEG);
  t->trueP = p->p;
  t->trueQ = p->q_rate;
  t->trueR = p->r;
  t->trueAirspeedMps = p->airspeed;
  t->trueAlphaDeg = p->alpha * SIL_RAD_TO_DEG;
  t->trueBetaDeg = p->beta * SIL_RAD_TO_DEG;

  memcpy(t->mpuRawAcc, s->mpuOut.rawAcc, sizeof(t->mpuRawAcc));
  memcpy(t->mpuRawGyro, s->mpuOut.rawGyro, sizeof(t->mpuRawGyro));
  memcpy(t->mpuAccG, s->mpuOut.accG, sizeof(t->mpuAccG));
  memcpy(t->mpuGyroDeg, s->mpuOut.gyroDeg, sizeof(t->mpuGyroDeg));
  memcpy(t->qmcRawMag, s->qmcOut.rawMag, sizeof(t->qmcRawMag));
  memcpy(t->qmcMagGauss, s->qmcOut.magGauss, sizeof(t->qmcMagGauss));
  t->qmcDataReady = s->qmcOut.dataReady;

  t->gpsLatDeg = s->gpsOut.latDeg;
  t->gpsLonDeg = s->gpsOut.lonDeg;
  t->gpsAltM = s->gpsOut.altMslM;
  memcpy(t->gpsPosNed, s->gpsOut.posNed, sizeof(t->gpsPosNed));
  memcpy(t->gpsVelNed, s->gpsOut.velNed, sizeof(t->gpsVelNed));
  t->gpsFixType = s->gpsOut.fixType;
  t->gpsDataReady = s->gpsOut.dataReady;

  t->estPn = k->pn;
  t->estPe = k->pe;
  t->estPd = k->pd;
  t->estVn = k->vn;
  t->estVe = k->ve;
  t->estVd = k->vd;
  t->estRollDeg = k->rollRad * SIL_RAD_TO_DEG;
  t->estPitchDeg = k->pitchRad * SIL_RAD_TO_DEG;
  t->estYawDeg = wrapDeg180(k->yawRad * SIL_RAD_TO_DEG);
  t->kalmanPredictCount = k->predictCount;
  t->kalmanGpsCount = k->gpsUpdateCount;
  t->kalmanMagCount = k->magUpdateCount;
  memcpy(t->kalmanPosStd, k->posStdDiag, sizeof(t->kalmanPosStd));
  memcpy(t->kalmanAttStd, k->attStdDiag, sizeof(t->kalmanAttStd));

  t->cmdRollDeg = ctx->setpoint.rollDeg;
  t->cmdPitchDeg = ctx->setpoint.pitchDeg;
  t->cmdAirspeedMps = ctx->setpoint.airspeedMps;
  t->actAileron = ctx->actuators.aileron;
  t->actElevator = ctx->actuators.elevator;
  t->actRudder = ctx->actuators.rudder;
  t->actThrottle = ctx->actuators.throttle;

  t->navActiveWp = n->activeIndex;
  t->navWpReached = n->waypointsReached;
  t->navDistToTargetM = n->distToTargetM;
  t->navCrossTrackErrM = n->crossTrackErrM;
  t->navAltErrM = n->altErrorM;
  t->navMissionComplete = n->missionComplete;
  t->navLoitering = n->loitering;
}

void silInit(silContext_t *ctx, const silConfig_t *cfg) {
  if (!ctx) return;
  memset(ctx, 0, sizeof(*ctx));
  if (cfg) {
    ctx->cfg = *cfg;
  } else {
    silGetDefaultConfig(&ctx->cfg);
  }

  fw6dofInit(&ctx->plant, &ctx->cfg.plantParams);
  sensorsSimInit(&ctx->sensors, &ctx->cfg.sensorCfg);
  fwKalmanInit(&ctx->kalman, &ctx->cfg.kalmanCfg);
  fwStabilizerInit(&ctx->stabilizer, &ctx->cfg.stabCfg);
  fwWaypointNavInit(&ctx->nav, &ctx->cfg.navCfg);
  if (ctx->cfg.runSensfusion6Compare) {
    sensfusion6Init();
    ctx->sf6Initialized = true;
  }
  captureTelemetry(ctx);
}

void silTrimAndSyncEstimator(silContext_t *ctx, float targetAirspeed, float altitudeM, float headingDeg) {
  silInitFlightPath(ctx, targetAirspeed > 5.0f ? targetAirspeed : 16.0f, altitudeM, headingDeg, 0.0f);
}

void silInitFlightPath(silContext_t *ctx, float targetAirspeed, float altitudeM, float headingDeg, float pathDeg) {
  if (!ctx) return;
  const float headingRad = headingDeg * DEG_TO_RAD;
  fwActuators_t trimAct = {0};
  if (targetAirspeed == 0.0f) {
    fw6dofInit(&ctx->plant, &ctx->cfg.plantParams);
    ctx->plant.runwayMode = FW_RUNWAY_ROLL;
    fw6dofSetPoseEuler(&ctx->plant, 0, 0, 0, 0, 0, headingRad, 0, 0, 0, 0, 0, 0);
  } else {
    ctx->plant.runwayMode = FW_RUNWAY_OFF;
    fw6dofComputePathTrim(&ctx->plant, targetAirspeed, altitudeM, headingRad, pathDeg * DEG_TO_RAD, &trimAct, true);
  }

  // Sync stabilizer feed-forward to exact trim
  ctx->stabilizer.cfg.trimElevator = trimAct.elevator;
  ctx->stabilizer.cfg.trimThrottle = trimAct.throttle;
  ctx->stabilizer.lastActuators = trimAct;
  ctx->actuators = trimAct;

  ctx->nav.cfg.trimPitchDeg = ctx->plant.state.pitch * SIL_RAD_TO_DEG;
  fwWaypointNavSetOrigin(&ctx->nav, ctx->plant.state.pn, ctx->plant.state.pe);

  ctx->setpoint.rollDeg = 0.0f;
  ctx->setpoint.pitchDeg = ctx->plant.state.pitch * SIL_RAD_TO_DEG;
  ctx->setpoint.airspeedMps = targetAirspeed;
  ctx->setpoint.holdAirspeed = true;
  ctx->setpoint.throttle = trimAct.throttle;

  fwKalmanConfig_t kcfg = ctx->kalman.cfg;
  kcfg.coreCfg.initialX = ctx->plant.state.pe;
  kcfg.coreCfg.initialY = ctx->plant.state.pn;
  kcfg.coreCfg.initialZ = -ctx->plant.state.pd;
  kcfg.coreCfg.initialRoll = ctx->plant.state.roll;
  kcfg.coreCfg.initialPitch = -ctx->plant.state.pitch; // FLU pitch is -FRD pitch
  kcfg.coreCfg.initialYaw = M_PI_2_F - ctx->plant.state.yaw;
  kcfg.coreCfg.initialVx = ctx->plant.state.ve;
  kcfg.coreCfg.initialVy = ctx->plant.state.vn;
  kcfg.coreCfg.initialVz = -ctx->plant.state.vd;

  fwKalmanInit(&ctx->kalman, &kcfg);
  ctx->kalman.out.pn = ctx->plant.state.pn;
  ctx->kalman.out.pe = ctx->plant.state.pe;
  ctx->kalman.out.pd = ctx->plant.state.pd;
  ctx->kalman.out.vn = ctx->plant.state.vn;
  ctx->kalman.out.ve = ctx->plant.state.ve;
  ctx->kalman.out.vd = ctx->plant.state.vd;
  ctx->kalman.out.rollRad = ctx->plant.state.roll;
  ctx->kalman.out.pitchRad = ctx->plant.state.pitch;
  ctx->kalman.out.yawRad = ctx->plant.state.yaw;

  captureTelemetry(ctx);
}

void silStep(silContext_t *ctx) {
  if (!ctx) return;
  const float dt = (ctx->cfg.simDtSec > 0.0f) ? ctx->cfg.simDtSec : 0.001f;

  // 1. Pre-plant hook & 6-DOF integration
  if (ctx->prePlantHook) {
    ctx->prePlantHook(ctx, ctx->hookUserData);
  }
  fw6dofStep(&ctx->plant, &ctx->actuators, dt);

  // 2. Sensor models (MPU6050, QMC5883P, GPS6MV2 NEO-6M)
  sensorsSimStep(&ctx->sensors, &ctx->plant.state, dt);
  if (ctx->postSensorHook) {
    ctx->postSensorHook(ctx, ctx->hookUserData);
  }

  // 3. State estimation (esp-drone Kalman filter + optional sensfusion6)
  fwKalmanStep(&ctx->kalman, &ctx->sensors, dt);
  if (ctx->cfg.runSensfusion6Compare) {
    sensfusion6UpdateQ(ctx->sensors.crazyflieSensorData.gyro.x,
                       ctx->sensors.crazyflieSensorData.gyro.y,
                       ctx->sensors.crazyflieSensorData.gyro.z,
                       ctx->sensors.crazyflieSensorData.acc.x,
                       ctx->sensors.crazyflieSensorData.acc.y,
                       ctx->sensors.crazyflieSensorData.acc.z,
                       dt);
    sensfusion6GetEulerRPY(&ctx->telemetry.sf6RollDeg,
                           &ctx->telemetry.sf6PitchDeg,
                           &ctx->telemetry.sf6YawDeg);
  }
  if (ctx->postEstimatorHook) {
    ctx->postEstimatorHook(ctx, ctx->hookUserData);
  }

  // 4. Select feedback source (Kalman estimate vs 6-DOF ground truth)
  fwFeedbackState_t fb;
  fwNavInput_t navIn;

  // Body rates always come from gyro (or truth when SIL_FEEDBACK_TRUTH)
  if (ctx->cfg.feedbackSource == SIL_FEEDBACK_TRUTH) {
    fb.rollRad = ctx->plant.state.roll;
    fb.pitchRad = ctx->plant.state.pitch;
    fb.yawRad = ctx->plant.state.yaw;
    fb.pRad = ctx->plant.state.p;
    fb.qRad = ctx->plant.state.q_rate;
    fb.rRad = ctx->plant.state.r;
    fb.airspeedMps = ctx->plant.state.airspeed;

    navIn.pn = ctx->plant.state.pn;
    navIn.pe = ctx->plant.state.pe;
    navIn.pd = ctx->plant.state.pd;
    navIn.vn = ctx->plant.state.vn;
    navIn.ve = ctx->plant.state.ve;
    navIn.vd = ctx->plant.state.vd;
    navIn.yawRad = ctx->plant.state.yaw;
    navIn.airspeedMps = ctx->plant.state.airspeed;
  } else {
    fb.rollRad = ctx->kalman.out.rollRad;
    fb.pitchRad = ctx->kalman.out.pitchRad;
    fb.yawRad = ctx->kalman.out.yawRad;
    // MPU6050 gyro in FRD rad/s
    fb.pRad = ctx->sensors.mpuOut.gyroDeg[0] * DEG_TO_RAD;
    fb.qRad = ctx->sensors.mpuOut.gyroDeg[1] * DEG_TO_RAD;
    fb.rRad = ctx->sensors.mpuOut.gyroDeg[2] * DEG_TO_RAD;
    // Estimate airspeed from Kalman groundspeed + wind (or groundspeed when no pitot)
    const float v3 = sqrtf(ctx->kalman.out.vn * ctx->kalman.out.vn +
                           ctx->kalman.out.ve * ctx->kalman.out.ve +
                           ctx->kalman.out.vd * ctx->kalman.out.vd);
    fb.airspeedMps = fmaxf(v3, 1.0f);

    navIn.pn = ctx->kalman.out.pn;
    navIn.pe = ctx->kalman.out.pe;
    navIn.pd = ctx->kalman.out.pd;
    navIn.vn = ctx->kalman.out.vn;
    navIn.ve = ctx->kalman.out.ve;
    navIn.vd = ctx->kalman.out.vd;
    navIn.yawRad = ctx->kalman.out.yawRad;
    navIn.airspeedMps = fb.airspeedMps;
  }

  // 5. Outer Waypoint Navigation (when in FW_MODE_WAYPOINT)
  if (ctx->stabilizer.mode == FW_MODE_WAYPOINT) {
    fwWaypointNavStep(&ctx->nav, &navIn, dt, &ctx->setpoint);
  }

  // 6. Body Stabilizer (cascaded attitude + rate PIDs)
  fwStabilizerStep(&ctx->stabilizer, &fb, &ctx->setpoint, dt, &ctx->actuators);
  if (ctx->postControlHook) {
    ctx->postControlHook(ctx, ctx->hookUserData);
  }

  ctx->stepCount++;
  captureTelemetry(ctx);
}

#include "fw_stabilizer.h"

#include <math.h>
#include <string.h>
#include "num.h"
#include "cf_math.h"
#include "physicalConstants.h"

#define FW_RAD_TO_DEG (180.0f / M_PI_F)

void fwStabilizerGetDefaultConfig(fwStabilizerConfig_t *cfg) {
  if (!cfg) return;
  memset(cfg, 0, sizeof(*cfg));

  // Inner body-rate PIDs (deg/s -> normalized surface [-1, 1])
  cfg->rollRateKp = 0.0045f;
  cfg->rollRateKi = 0.0030f;
  cfg->rollRateKd = 0.00008f;
  cfg->rollRateILimit = 40.0f;

  cfg->pitchRateKp = 0.0065f;
  cfg->pitchRateKi = 0.0055f;
  cfg->pitchRateKd = 0.00012f;
  cfg->pitchRateILimit = 35.0f;

  cfg->yawRateKp = 0.0060f;
  cfg->yawRateKi = 0.0030f;
  cfg->yawRateKd = 0.0f;
  cfg->yawRateILimit = 25.0f;

  // Outer attitude PIDs (deg -> deg/s)
  cfg->rollKp = 3.5f;
  cfg->rollKi = 0.35f;
  cfg->rollKd = 0.04f;
  cfg->rollILimit = 15.0f;
  cfg->maxRollRateDeg = 140.0f;

  cfg->pitchKp = 3.2f;
  cfg->pitchKi = 0.40f;
  cfg->pitchKd = 0.04f;
  cfg->pitchILimit = 15.0f;
  cfg->maxPitchRateDeg = 100.0f;

  // Airspeed PID (m/s -> throttle delta)
  cfg->speedKp = 0.08f;
  cfg->speedKi = 0.03f;
  cfg->speedKd = 0.0f;
  cfg->speedILimit = 8.0f;

  cfg->trimElevator = -0.029f;
  cfg->trimThrottle = 0.47f;
  cfg->maxBankDeg = 40.0f;
  cfg->maxPitchUpDeg = 22.0f;
  cfg->maxPitchDownDeg = 18.0f;
  cfg->enableTurnCoordination = true;
  cfg->attitudeRateHz = 250.0f;
  cfg->rateLoopHz = 500.0f;
  cfg->dFilterCutoffHz = 30.0f;
  cfg->enableDFilter = true;
}

void fwStabilizerInit(fwStabilizer_t *stab, const fwStabilizerConfig_t *cfg) {
  if (!stab) return;
  memset(stab, 0, sizeof(*stab));
  if (cfg) {
    stab->cfg = *cfg;
  } else {
    fwStabilizerGetDefaultConfig(&stab->cfg);
  }
  stab->mode = FW_MODE_STABILIZE;

  const float attDt = 1.0f / fmaxf(stab->cfg.attitudeRateHz, 1.0f);
  const float rateDt = 1.0f / fmaxf(stab->cfg.rateLoopHz, 1.0f);

  pidInit(&stab->pidRoll, 0.0f,
          stab->cfg.rollKp, stab->cfg.rollKi, stab->cfg.rollKd,
          attDt, stab->cfg.attitudeRateHz, stab->cfg.dFilterCutoffHz, stab->cfg.enableDFilter);
  pidSetIntegralLimit(&stab->pidRoll, stab->cfg.rollILimit);
  stab->pidRoll.outputLimit = stab->cfg.maxRollRateDeg;

  pidInit(&stab->pidPitch, 0.0f,
          stab->cfg.pitchKp, stab->cfg.pitchKi, stab->cfg.pitchKd,
          attDt, stab->cfg.attitudeRateHz, stab->cfg.dFilterCutoffHz, stab->cfg.enableDFilter);
  pidSetIntegralLimit(&stab->pidPitch, stab->cfg.pitchILimit);
  stab->pidPitch.outputLimit = stab->cfg.maxPitchRateDeg;

  pidInit(&stab->pidRollRate, 0.0f,
          stab->cfg.rollRateKp, stab->cfg.rollRateKi, stab->cfg.rollRateKd,
          rateDt, stab->cfg.rateLoopHz, stab->cfg.dFilterCutoffHz, stab->cfg.enableDFilter);
  pidSetIntegralLimit(&stab->pidRollRate, stab->cfg.rollRateILimit);
  stab->pidRollRate.outputLimit = 1.0f;

  pidInit(&stab->pidPitchRate, 0.0f,
          stab->cfg.pitchRateKp, stab->cfg.pitchRateKi, stab->cfg.pitchRateKd,
          rateDt, stab->cfg.rateLoopHz, stab->cfg.dFilterCutoffHz, stab->cfg.enableDFilter);
  pidSetIntegralLimit(&stab->pidPitchRate, stab->cfg.pitchRateILimit);
  stab->pidPitchRate.outputLimit = 1.0f;

  pidInit(&stab->pidYawRate, 0.0f,
          stab->cfg.yawRateKp, stab->cfg.yawRateKi, stab->cfg.yawRateKd,
          rateDt, stab->cfg.rateLoopHz, stab->cfg.dFilterCutoffHz, stab->cfg.enableDFilter);
  pidSetIntegralLimit(&stab->pidYawRate, stab->cfg.yawRateILimit);
  stab->pidYawRate.outputLimit = 1.0f;

  pidInit(&stab->pidAirspeed, 0.0f,
          stab->cfg.speedKp, stab->cfg.speedKi, stab->cfg.speedKd,
          attDt, stab->cfg.attitudeRateHz, stab->cfg.dFilterCutoffHz, false);
  pidSetIntegralLimit(&stab->pidAirspeed, stab->cfg.speedILimit);
  stab->pidAirspeed.outputLimit = 0.6f;

  stab->lastActuators.elevator = stab->cfg.trimElevator;
  stab->lastActuators.throttle = stab->cfg.trimThrottle;
}

void fwStabilizerReset(fwStabilizer_t *stab) {
  if (!stab) return;
  pidReset(&stab->pidRoll);
  pidReset(&stab->pidPitch);
  pidReset(&stab->pidRollRate);
  pidReset(&stab->pidPitchRate);
  pidReset(&stab->pidYawRate);
  pidReset(&stab->pidAirspeed);
  memset(stab->rateDesiredDeg, 0, sizeof(stab->rateDesiredDeg));
}

void fwStabilizerSetMode(fwStabilizer_t *stab, fwFlightMode_t mode) {
  if (!stab) return;
  if (stab->mode != mode) {
    stab->mode = mode;
    fwStabilizerReset(stab);
  }
}

void fwStabilizerSetHooks(fwStabilizer_t *stab,
                          fwStabilizerHookFn preHook,
                          fwStabilizerHookFn postHook,
                          void *userData) {
  if (!stab) return;
  stab->preControlHook = preHook;
  stab->postControlHook = postHook;
  stab->hookUserData = userData;
}

void fwStabilizerStep(fwStabilizer_t *stab,
                      const fwFeedbackState_t *fb,
                      fwStabilizerSetpoint_t *sp,
                      float dt,
                      fwActuators_t *actOut) {
  if (!stab || !fb || !sp || dt <= 0.0f) return;

  if (stab->preControlHook) {
    stab->preControlHook(fb, sp, &stab->lastActuators, stab->hookUserData);
  }

  if (stab->mode == FW_MODE_MANUAL) {
    stab->lastActuators.aileron  = constrain(sp->manualActuators.aileron, -1.0f, 1.0f);
    stab->lastActuators.elevator = constrain(sp->manualActuators.elevator, -1.0f, 1.0f);
    stab->lastActuators.rudder   = constrain(sp->manualActuators.rudder, -1.0f, 1.0f);
    stab->lastActuators.throttle = constrain(sp->manualActuators.throttle, 0.0f, 1.0f);
    if (stab->postControlHook) {
      stab->postControlHook(fb, sp, &stab->lastActuators, stab->hookUserData);
    }
    if (actOut) *actOut = stab->lastActuators;
    return;
  }

  const float attPeriod  = 1.0f / fmaxf(stab->cfg.attitudeRateHz, 1.0f);
  const float ratePeriod = 1.0f / fmaxf(stab->cfg.rateLoopHz, 1.0f);

  stab->accumAttSec += (double)dt;
  stab->accumRateSec += (double)dt;

  const float rollDeg  = fb->rollRad * FW_RAD_TO_DEG;
  const float pitchDeg = fb->pitchRad * FW_RAD_TO_DEG;
  const float pDeg     = fb->pRad * FW_RAD_TO_DEG;
  const float qDeg     = fb->qRad * FW_RAD_TO_DEG;
  const float rDeg     = fb->rRad * FW_RAD_TO_DEG;

  if (stab->accumAttSec + 1e-9 >= (double)attPeriod) {
    while (stab->accumAttSec + 1e-9 >= (double)attPeriod) {
      stab->accumAttSec -= (double)attPeriod;
    }

    if (stab->mode == FW_MODE_STABILIZE || stab->mode == FW_MODE_WAYPOINT) {
      const float cmdRollDeg  = constrain(sp->rollDeg, -stab->cfg.maxBankDeg, stab->cfg.maxBankDeg);
      const float cmdPitchDeg = constrain(sp->pitchDeg, -stab->cfg.maxPitchDownDeg, stab->cfg.maxPitchUpDeg);

      pidSetDesired(&stab->pidRoll, cmdRollDeg);
      stab->rateDesiredDeg[0] = pidUpdate(&stab->pidRoll, rollDeg, true);

      pidSetDesired(&stab->pidPitch, cmdPitchDeg);
      stab->rateDesiredDeg[1] = pidUpdate(&stab->pidPitch, pitchDeg, true);

      // Turn coordination: steady-turn yaw rate r = (g / Va) * sin(phi) * cos(theta)
      float yawRateCoord = 0.0f;
      if (stab->cfg.enableTurnCoordination) {
        const float vaSafe = fmaxf(fb->airspeedMps, 8.0f);
        yawRateCoord = (GRAVITY_MAGNITUDE / vaSafe) * sinf(fb->rollRad) * cosf(fb->pitchRad) * FW_RAD_TO_DEG;
      }
      stab->rateDesiredDeg[2] = sp->yawRateDeg + yawRateCoord;
    } else {
      // FW_MODE_RATE
      stab->rateDesiredDeg[0] = sp->rollRateDeg;
      stab->rateDesiredDeg[1] = sp->pitchRateDeg;
      stab->rateDesiredDeg[2] = sp->yawRateDeg;
    }

    if (sp->holdAirspeed) {
      pidSetDesired(&stab->pidAirspeed, sp->airspeedMps);
      float dThr = pidUpdate(&stab->pidAirspeed, fb->airspeedMps, true);
      // Pitch-to-throttle feed-forward for climb/descent energy compensation
      float pitchFF = 0.45f * sinf(constrain(sp->pitchDeg, -25.0f, 25.0f) * DEG_TO_RAD);
      stab->lastActuators.throttle = constrain(stab->cfg.trimThrottle + dThr + pitchFF, 0.05f, 1.0f);
    } else {
      stab->lastActuators.throttle = constrain(sp->throttle, 0.0f, 1.0f);
    }
  }

  if (stab->accumRateSec + 1e-9 >= (double)ratePeriod) {
    while (stab->accumRateSec + 1e-9 >= (double)ratePeriod) {
      stab->accumRateSec -= (double)ratePeriod;
    }

    pidSetDesired(&stab->pidRollRate, stab->rateDesiredDeg[0]);
    stab->lastActuators.aileron = constrain(pidUpdate(&stab->pidRollRate, pDeg, true), -1.0f, 1.0f);

    pidSetDesired(&stab->pidPitchRate, stab->rateDesiredDeg[1]);
    stab->lastActuators.elevator = constrain(stab->cfg.trimElevator + pidUpdate(&stab->pidPitchRate, qDeg, true), -1.0f, 1.0f);

    pidSetDesired(&stab->pidYawRate, stab->rateDesiredDeg[2]);
    stab->lastActuators.rudder = constrain(pidUpdate(&stab->pidYawRate, rDeg, true), -1.0f, 1.0f);
  }

  if (stab->postControlHook) {
    stab->postControlHook(fb, sp, &stab->lastActuators, stab->hookUserData);
  }

  if (actOut) {
    *actOut = stab->lastActuators;
  }
}

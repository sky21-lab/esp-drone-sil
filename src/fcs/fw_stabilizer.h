#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "fw_6dof.h"
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  FW_MODE_MANUAL = 0,     // Direct actuator passthrough
  FW_MODE_RATE = 1,       // Inner body-rate stabilization (p, q, r)
  FW_MODE_STABILIZE = 2,  // Cascaded attitude (roll, pitch) + turn coordination + airspeed hold
  FW_MODE_WAYPOINT = 3    // Outer waypoint navigation -> attitude stabilizer
} fwFlightMode_t;

typedef struct {
  float rollDeg;
  float pitchDeg;
  float yawDeg;           // optional heading reference
  float rollRateDeg;      // used in FW_MODE_RATE
  float pitchRateDeg;     // used in FW_MODE_RATE
  float yawRateDeg;       // used in FW_MODE_RATE / feed-forward
  float airspeedMps;      // target airspeed when holdAirspeed == true
  float throttle;         // manual/base throttle [0, 1]
  bool holdAirspeed;
  fwActuators_t manualActuators;
} fwStabilizerSetpoint_t;

typedef struct {
  // Inner rate loop gains (deg/s -> normalized [-1, 1])
  float rollRateKp, rollRateKi, rollRateKd, rollRateILimit;
  float pitchRateKp, pitchRateKi, pitchRateKd, pitchRateILimit;
  float yawRateKp, yawRateKi, yawRateKd, yawRateILimit;

  // Outer attitude loop gains (deg -> deg/s)
  float rollKp, rollKi, rollKd, rollILimit, maxRollRateDeg;
  float pitchKp, pitchKi, pitchKd, pitchILimit, maxPitchRateDeg;

  // Airspeed hold loop (m/s -> throttle delta)
  float speedKp, speedKi, speedKd, speedILimit;

  // Feed-forward & coordination
  float trimElevator;
  float trimThrottle;
  float maxBankDeg;
  float maxPitchUpDeg;
  float maxPitchDownDeg;
  bool enableTurnCoordination;
  float attitudeRateHz;
  float rateLoopHz;
  float dFilterCutoffHz;
  bool enableDFilter;
} fwStabilizerConfig_t;

typedef struct {
  float rollRad;
  float pitchRad;
  float yawRad;
  float pRad;
  float qRad;
  float rRad;
  float airspeedMps;
} fwFeedbackState_t;

typedef void (*fwStabilizerHookFn)(const fwFeedbackState_t *fb,
                                   fwStabilizerSetpoint_t *setpoint,
                                   fwActuators_t *actuators,
                                   void *userData);

typedef struct {
  fwStabilizerConfig_t cfg;
  fwFlightMode_t mode;

  PidObject pidRoll;
  PidObject pidPitch;
  PidObject pidRollRate;
  PidObject pidPitchRate;
  PidObject pidYawRate;
  PidObject pidAirspeed;

  float rateDesiredDeg[3];
  fwActuators_t lastActuators;

  double accumAttSec;
  double accumRateSec;

  // Optional external control hooks
  fwStabilizerHookFn preControlHook;
  fwStabilizerHookFn postControlHook;
  void *hookUserData;
} fwStabilizer_t;

void fwStabilizerGetDefaultConfig(fwStabilizerConfig_t *cfg);
void fwStabilizerInit(fwStabilizer_t *stab, const fwStabilizerConfig_t *cfg);
void fwStabilizerReset(fwStabilizer_t *stab);
void fwStabilizerSetMode(fwStabilizer_t *stab, fwFlightMode_t mode);
void fwStabilizerSetHooks(fwStabilizer_t *stab,
                          fwStabilizerHookFn preHook,
                          fwStabilizerHookFn postHook,
                          void *userData);

void fwStabilizerStep(fwStabilizer_t *stab,
                      const fwFeedbackState_t *fb,
                      fwStabilizerSetpoint_t *sp,
                      float dt,
                      fwActuators_t *actOut);

#ifdef __cplusplus
}
#endif

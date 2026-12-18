#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "fw_stabilizer.h"
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FW_MAX_WAYPOINTS 64

typedef struct {
  float northM;
  float eastM;
  float altM;
  float speedMps;
  float acceptanceRadiusM;
  float loiterRadiusM;     // Used when loitering at final waypoint (> 0)
} fwWaypoint_t;

typedef struct {
  float navRateHz;         // Guidance update rate (e.g. 50 Hz)
  float l1DistanceM;       // Lookahead distance (e.g. 35 m)
  float l1Gain;            // Lateral accel gain factor (default 2.0)
  float maxBankDeg;        // Max bank angle commanded by guidance
  float altKp;             // Altitude -> pitch (deg / m)
  float altKi;             // Altitude integral
  float altKd;             // Altitude derivative
  float altILimit;
  float maxPitchUpDeg;
  float maxPitchDownDeg;
  float trimPitchDeg;      // Trim AoA pitch feedforward (deg)
  float kOrbit;            // Loiter radial convergence gain
  bool loopMission;        // Wrap back to waypoint 0 after last waypoint
} fwWaypointNavConfig_t;

typedef struct {
  float pn;
  float pe;
  float pd;
  float vn;
  float ve;
  float vd;
  float yawRad;
  float airspeedMps;
} fwNavInput_t;

typedef struct {
  uint32_t activeIndex;
  uint32_t waypointCount;
  float distToTargetM;
  float crossTrackErrM;
  float altErrorM;
  float desiredCourseRad;
  bool loitering;
  bool missionComplete;
  uint32_t waypointsReached;
} fwWaypointNavStatus_t;

typedef struct {
  fwWaypointNavConfig_t cfg;
  fwWaypoint_t waypoints[FW_MAX_WAYPOINTS];
  uint32_t waypointCount;
  uint32_t activeIndex;
  bool hasPrevOrigin;
  float prevNorthM;
  float prevEastM;
  bool loitering;
  bool missionComplete;
  uint32_t waypointsReached;

  PidObject pidAlt;
  double accumTimeSec;
  fwStabilizerSetpoint_t lastSetpoint;
  fwWaypointNavStatus_t status;
} fwWaypointNav_t;

void fwWaypointNavGetDefaultConfig(fwWaypointNavConfig_t *cfg);
void fwWaypointNavInit(fwWaypointNav_t *nav, const fwWaypointNavConfig_t *cfg);
void fwWaypointNavClear(fwWaypointNav_t *nav);
bool fwWaypointNavAdd(fwWaypointNav_t *nav, const fwWaypoint_t *wp);
void fwWaypointNavSetOrigin(fwWaypointNav_t *nav, float northM, float eastM);

void fwWaypointNavStep(fwWaypointNav_t *nav,
                       const fwNavInput_t *in,
                       float dt,
                       fwStabilizerSetpoint_t *spOut);

#ifdef __cplusplus
}
#endif

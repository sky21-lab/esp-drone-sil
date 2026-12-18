#include "fw_waypoint_nav.h"

#include <math.h>
#include <string.h>
#include "math3d.h"
#include "num.h"
#include "physicalConstants.h"

#define NAV_RAD_TO_DEG (180.0f / M_PI_F)

static float wrapPiNav(float a) {
  while (a > M_PI_F)  a -= 2.0f * M_PI_F;
  while (a < -M_PI_F) a += 2.0f * M_PI_F;
  return a;
}

void fwWaypointNavGetDefaultConfig(fwWaypointNavConfig_t *cfg) {
  if (!cfg) return;
  memset(cfg, 0, sizeof(*cfg));
  cfg->navRateHz = 50.0f;
  cfg->l1DistanceM = 35.0f;
  cfg->l1Gain = 2.0f;
  cfg->maxBankDeg = 35.0f;

  cfg->altKp = 1.2f;       // 10 m error -> 12 deg pitch
  cfg->altKi = 0.08f;
  cfg->altKd = 0.35f;
  cfg->altILimit = 50.0f;
  cfg->maxPitchUpDeg = 18.0f;
  cfg->maxPitchDownDeg = 15.0f;
  cfg->trimPitchDeg = 2.1f;
  cfg->kOrbit = 1.8f;
  cfg->loopMission = false;
}

void fwWaypointNavInit(fwWaypointNav_t *nav, const fwWaypointNavConfig_t *cfg) {
  if (!nav) return;
  memset(nav, 0, sizeof(*nav));
  if (cfg) {
    nav->cfg = *cfg;
  } else {
    fwWaypointNavGetDefaultConfig(&nav->cfg);
  }
  const float navDt = 1.0f / fmaxf(nav->cfg.navRateHz, 1.0f);
  pidInit(&nav->pidAlt, 0.0f,
          nav->cfg.altKp, nav->cfg.altKi, nav->cfg.altKd,
          navDt, nav->cfg.navRateHz, 5.0f, true);
  pidSetIntegralLimit(&nav->pidAlt, nav->cfg.altILimit);
  nav->pidAlt.outputLimit = 20.0f;
  nav->accumTimeSec = (double)navDt;
}

void fwWaypointNavClear(fwWaypointNav_t *nav) {
  if (!nav) return;
  nav->waypointCount = 0;
  nav->activeIndex = 0;
  nav->hasPrevOrigin = false;
  nav->loitering = false;
  nav->missionComplete = false;
  nav->waypointsReached = 0;
  pidReset(&nav->pidAlt);
  memset(&nav->status, 0, sizeof(nav->status));
}

bool fwWaypointNavAdd(fwWaypointNav_t *nav, const fwWaypoint_t *wp) {
  if (!nav || !wp || nav->waypointCount >= FW_MAX_WAYPOINTS) return false;
  nav->waypoints[nav->waypointCount++] = *wp;
  return true;
}

void fwWaypointNavSetOrigin(fwWaypointNav_t *nav, float northM, float eastM) {
  if (!nav) return;
  nav->prevNorthM = northM;
  nav->prevEastM = eastM;
  nav->hasPrevOrigin = true;
}

void fwWaypointNavStep(fwWaypointNav_t *nav,
                       const fwNavInput_t *in,
                       float dt,
                       fwStabilizerSetpoint_t *spOut) {
  if (!nav || !in || dt <= 0.0f) return;

  if (nav->waypointCount == 0) {
    if (spOut) {
      memset(spOut, 0, sizeof(*spOut));
      spOut->holdAirspeed = true;
      spOut->airspeedMps = 16.0f;
      spOut->pitchDeg = nav->cfg.trimPitchDeg;
    }
    return;
  }

  if (!nav->hasPrevOrigin) {
    nav->prevNorthM = in->pn;
    nav->prevEastM = in->pe;
    nav->hasPrevOrigin = true;
  }

  const float period = 1.0f / fmaxf(nav->cfg.navRateHz, 1.0f);
  nav->accumTimeSec += (double)dt;

  if (nav->accumTimeSec + 1e-9 >= (double)period) {
    while (nav->accumTimeSec + 1e-9 >= (double)period) {
      nav->accumTimeSec -= (double)period;
    }

    const fwWaypoint_t *wp = &nav->waypoints[nav->activeIndex];
    const float accRad = (wp->acceptanceRadiusM > 1.0f) ? wp->acceptanceRadiusM : 15.0f;

    const float dn = wp->northM - in->pn;
    const float de = wp->eastM - in->pe;
    const float dist = sqrtf(dn * dn + de * de);

    // Segment vector prev -> curr
    float sn = wp->northM - nav->prevNorthM;
    float se = wp->eastM - nav->prevEastM;
    float segLen = sqrtf(sn * sn + se * se);
    float qn = 1.0f, qe = 0.0f;
    if (segLen > 1.0f) {
      qn = sn / segLen;
      qe = se / segLen;
    } else if (dist > 1.0f) {
      qn = dn / dist;
      qe = de / dist;
      segLen = dist;
    }

    // Check waypoint arrival (radius OR half-plane crossing)
    const float alongFromCurr = (in->pn - wp->northM) * qn + (in->pe - wp->eastM) * qe;
    if (!nav->loitering && (dist <= accRad || (segLen > 10.0f && alongFromCurr >= 0.0f && dist < accRad * 2.5f))) {
      nav->waypointsReached++;
      if (nav->activeIndex + 1 < nav->waypointCount) {
        nav->prevNorthM = wp->northM;
        nav->prevEastM = wp->eastM;
        nav->activeIndex++;
        wp = &nav->waypoints[nav->activeIndex];
      } else if (nav->cfg.loopMission && nav->waypointCount > 1) {
        nav->prevNorthM = wp->northM;
        nav->prevEastM = wp->eastM;
        nav->activeIndex = 0;
        wp = &nav->waypoints[0];
      } else {
        nav->missionComplete = true;
        if (wp->loiterRadiusM > 5.0f) {
          nav->loitering = true;
        }
      }
    }

    // Recompute geometry for active waypoint
    const float dN = wp->northM - in->pn;
    const float dE = wp->eastM - in->pe;
    const float dTarget = sqrtf(dN * dN + dE * dE);

    sn = wp->northM - nav->prevNorthM;
    se = wp->eastM - nav->prevEastM;
    segLen = sqrtf(sn * sn + se * se);
    if (segLen > 1.0f) {
      qn = sn / segLen;
      qe = se / segLen;
    } else if (dTarget > 1.0f) {
      qn = dN / dTarget;
      qe = dE / dTarget;
      segLen = dTarget;
    }

    // Cross-track error (+ right of path)
    const float relN = in->pn - nav->prevNorthM;
    const float relE = in->pe - nav->prevEastM;
    const float crossTrack = -qe * relN + qn * relE;
    const float alongTrack = qn * relN + qe * relE;

    // Ground speed & course
    const float vg = sqrtf(in->vn * in->vn + in->ve * in->ve);
    const float vgSafe = fmaxf(vg, 5.0f);
    const float chi = (vg > 2.0f) ? atan2f(in->ve, in->vn) : in->yawRad;

    float aLatCmd = 0.0f;
    float desiredCourse = chi;

    if (nav->loitering && wp->loiterRadiusM > 5.0f) {
      // Clockwise orbit guidance around active waypoint
      const float R = wp->loiterRadiusM;
      const float gamma = atan2f(in->pe - wp->eastM, in->pn - wp->northM);
      desiredCourse = wrapPiNav(gamma + M_PI_2_F + atanf(nav->cfg.kOrbit * (dTarget - R) / R));
      const float chiErr = wrapPiNav(desiredCourse - chi);
      // Feedforward centripetal acceleration + course-error feedback
      const float aCentrip = (vgSafe * vgSafe) / R;
      aLatCmd = aCentrip + (2.0f * vgSafe * vgSafe / fmaxf(nav->cfg.l1DistanceM, 15.0f)) * sinf(clamp(chiErr, -M_PI_2_F, M_PI_2_F));
    } else {
      // L1 nonlinear path guidance along segment
      const float L1 = fmaxf(nav->cfg.l1DistanceM, 15.0f);
      const float inside = fmaxf(L1 * L1 - crossTrack * crossTrack, 0.0f);
      float sLook = alongTrack + sqrtf(inside);
      if (sLook > segLen) sLook = segLen;
      if (sLook < 0.0f) sLook = 0.0f;

      const float l1N = nav->prevNorthM + sLook * qn;
      const float l1E = nav->prevEastM + sLook * qe;
      const float vecN = l1N - in->pn;
      const float vecE = l1E - in->pe;
      const float l1DistActual = fmaxf(sqrtf(vecN * vecN + vecE * vecE), 10.0f);

      desiredCourse = atan2f(vecE, vecN);
      const float eta = clamp(wrapPiNav(desiredCourse - chi), -M_PI_2_F, M_PI_2_F);
      aLatCmd = nav->cfg.l1Gain * (vgSafe * vgSafe / l1DistActual) * sinf(eta);
    }

    const float phiCmdRad = atanf(aLatCmd / GRAVITY_MAGNITUDE);
    const float rollCmdDeg = constrain(phiCmdRad * NAV_RAD_TO_DEG,
                                       -nav->cfg.maxBankDeg,
                                       nav->cfg.maxBankDeg);

    // Longitudinal altitude -> pitch
    const float altEst = -in->pd;
    pidSetDesired(&nav->pidAlt, wp->altM);
    const float pitchDelta = pidUpdate(&nav->pidAlt, altEst, true);
    const float pitchCmdDeg = constrain(nav->cfg.trimPitchDeg + pitchDelta,
                                        -nav->cfg.maxPitchDownDeg,
                                        nav->cfg.maxPitchUpDeg);

    nav->lastSetpoint.rollDeg = rollCmdDeg;
    nav->lastSetpoint.pitchDeg = pitchCmdDeg;
    nav->lastSetpoint.yawDeg = desiredCourse * NAV_RAD_TO_DEG;
    nav->lastSetpoint.yawRateDeg = 0.0f;
    nav->lastSetpoint.holdAirspeed = true;
    nav->lastSetpoint.airspeedMps = (wp->speedMps > 5.0f) ? wp->speedMps : 16.0f;

    nav->status.activeIndex = nav->activeIndex;
    nav->status.waypointCount = nav->waypointCount;
    nav->status.distToTargetM = dTarget;
    nav->status.crossTrackErrM = crossTrack;
    nav->status.altErrorM = wp->altM - altEst;
    nav->status.desiredCourseRad = desiredCourse;
    nav->status.loitering = nav->loitering;
    nav->status.missionComplete = nav->missionComplete;
    nav->status.waypointsReached = nav->waypointsReached;
  }

  if (spOut) {
    *spOut = nav->lastSetpoint;
  }
}

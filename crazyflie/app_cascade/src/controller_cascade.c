/*
 * controller_cascade.c - Branche le contrôleur de cascade.c dans le firmware du Crazyflie
 * (contrôleur « out of tree », sélectionné avec le paramètre stabilizer.controller = 6).
 *
 * Le firmware appelle controllerOutOfTree() à 1 kHz ; on calcule à 500 Hz et on sort
 * poussée + couples (controlModeForceTorque). Le firmware fait le mixage vers les 4 moteurs.
 *
 * Consignes acceptées (setpoint_t) :
 *   - position absolue (+ vitesse et accélération en anticipation) : commandeur haut niveau,
 *     send_full_state_setpoint, send_position_setpoint ;
 *   - vitesse en x/y (repère monde ou corps) + hauteur absolue : mode « hover » du Flow deck ;
 *   - z désactivé -> moteurs coupés.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "app.h"
#include "controller.h"
#include "log.h"
#include "param.h"
#include "platform_defaults.h"
#include "task.h"

#define DEBUG_MODULE "CASCADE"
#include "debug.h"

#include "cascade.h"

#define DT (1.0f / RATE_500_HZ)
#define DEG2RAD 0.017453292519943295f

static cascade_params_t P;
static cascade_state_t S;
static cascade_output_t out;
static cascade_ref_t ref;
static float yaw_sp = 0.0f;
static bool was_active = false;

void appMain(void) {
  DEBUG_PRINT("Controleur cascade pret (stabilizer.controller = 6 pour l'activer)\n");
  while (1) {
    vTaskDelay(M2T(2000));
  }
}

void controllerOutOfTreeInit(void) {
  const float J[3] = {16.6e-6f, 16.6e-6f, 29.3e-6f};
  cascade_default_params(&P, CF_MASS, J, 4.0f * THRUST_MAX);
  /* limites prudentes pour un drone de 30 g (poussée/poids ~ 1,6) */
  P.v_max_xy = 1.0f;
  P.v_max_z = 0.5f;
  P.tilt_max = 25.0f * DEG2RAD;
  cascade_reset(&S);
}

bool controllerOutOfTreeTest(void) { return true; }

static void motors_off(control_t *control) {
  control->thrustSi = 0.0f;
  control->torqueX = control->torqueY = control->torqueZ = 0.0f;
  cascade_reset(&S);
  was_active = false;
}

void controllerOutOfTree(control_t *control, const setpoint_t *setpoint, const sensorData_t *sensors,
                         const state_t *state, const stabilizerStep_t stabilizerStep) {
  control->controlMode = controlModeForceTorque;
  if (!RATE_DO_EXECUTE(RATE_500_HZ, stabilizerStep)) {
    return;  /* le firmware garde la dernière commande */
  }
  if (setpoint->mode.z == modeDisable) {
    motors_off(control);
    return;
  }

  /* --- état estimé par le firmware (filtre de Kalman du Crazyflie) --- */
  cascade_input_t in = {
    .p = {state->position.x, state->position.y, state->position.z},
    .v = {state->velocity.x, state->velocity.y, state->velocity.z},
    .q = {state->attitudeQuaternion.w, state->attitudeQuaternion.x,
          state->attitudeQuaternion.y, state->attitudeQuaternion.z},
    .w = {sensors->gyro.x * DEG2RAD, sensors->gyro.y * DEG2RAD, sensors->gyro.z * DEG2RAD},
  };
  const float yaw_now = atan2f(2.0f * (in.q[0] * in.q[3] + in.q[1] * in.q[2]),
                               1.0f - 2.0f * (in.q[2] * in.q[2] + in.q[3] * in.q[3]));
  if (!was_active) {
    yaw_sp = yaw_now;  /* pas de saut de cap à l'activation */
    was_active = true;
  }

  /* --- consigne --- */
  if (setpoint->mode.yaw == modeVelocity) {
    yaw_sp += setpoint->attitudeRate.yaw * DEG2RAD * DT;
  } else if (setpoint->mode.yaw == modeAbs) {
    yaw_sp = setpoint->attitude.yaw * DEG2RAD;
  } else if (setpoint->mode.quat == modeAbs) {  /* consigne « état complet » : cap tiré du quaternion */
    const quaternion_t *qs = &setpoint->attitudeQuaternion;
    yaw_sp = atan2f(2.0f * (qs->w * qs->z + qs->x * qs->y), 1.0f - 2.0f * (qs->y * qs->y + qs->z * qs->z));
  }
  ref.yaw = yaw_sp;

  for (int i = 0; i < 3; i++) {
    ref.v[i] = 0.0f;
    ref.a[i] = 0.0f;
  }
  if (setpoint->mode.x == modeVelocity || setpoint->mode.y == modeVelocity) {
    /* vitesse horizontale voulue : position voulue = position actuelle */
    float vx = setpoint->velocity.x, vy = setpoint->velocity.y;
    if (setpoint->velocity_body) {
      const float c = cosf(yaw_now), s = sinf(yaw_now);
      const float bx = vx, by = vy;
      vx = c * bx - s * by;
      vy = s * bx + c * by;
    }
    ref.p[0] = in.p[0];
    ref.p[1] = in.p[1];
    ref.v[0] = vx;
    ref.v[1] = vy;
  } else {
    ref.p[0] = setpoint->position.x;
    ref.p[1] = setpoint->position.y;
    ref.v[0] = setpoint->velocity.x;
    ref.v[1] = setpoint->velocity.y;
    ref.a[0] = setpoint->acceleration.x;
    ref.a[1] = setpoint->acceleration.y;
  }
  if (setpoint->mode.z == modeVelocity) {
    ref.p[2] = in.p[2];
    ref.v[2] = setpoint->velocity.z;
  } else {
    ref.p[2] = setpoint->position.z;
    ref.v[2] = setpoint->velocity.z;
    ref.a[2] = setpoint->acceleration.z;
  }

  cascade_update(&P, &S, &in, &ref, DT, &out);
  control->thrustSi = out.thrust;
  control->torqueX = out.torque[0];
  control->torqueY = out.torque[1];
  control->torqueZ = out.torque[2];
}

/* Gains réglables en vol depuis le PC (cfclient ou cflib), groupe « cascade » */
PARAM_GROUP_START(cascade)
PARAM_ADD(PARAM_FLOAT, kp_pos_xy, &P.kp_pos[0])
PARAM_ADD(PARAM_FLOAT, kp_pos_z, &P.kp_pos[2])
PARAM_ADD(PARAM_FLOAT, kp_vel_xy, &P.kp_vel[0])
PARAM_ADD(PARAM_FLOAT, kp_vel_z, &P.kp_vel[2])
PARAM_ADD(PARAM_FLOAT, ki_vel_xy, &P.ki_vel[0])
PARAM_ADD(PARAM_FLOAT, ki_vel_z, &P.ki_vel[2])
PARAM_ADD(PARAM_FLOAT, kp_att_rp, &P.kp_att[0])
PARAM_ADD(PARAM_FLOAT, kp_att_y, &P.kp_att[2])
PARAM_ADD(PARAM_FLOAT, kp_rate_rp, &P.kp_rate[0])
PARAM_ADD(PARAM_FLOAT, kp_rate_y, &P.kp_rate[2])
PARAM_ADD(PARAM_FLOAT, ki_rate_rp, &P.ki_rate[0])
PARAM_ADD(PARAM_FLOAT, kd_rate_rp, &P.kd_rate[0])
PARAM_ADD(PARAM_FLOAT, mass, &P.mass)
PARAM_ADD(PARAM_FLOAT, tilt_max, &P.tilt_max)
PARAM_GROUP_STOP(cascade)

/* Variables à tracer (cfclient, onglet Plotter, ou cflib) */
LOG_GROUP_START(cascade)
LOG_ADD(LOG_FLOAT, thrust, &out.thrust)
LOG_ADD(LOG_FLOAT, tauX, &out.torque[0])
LOG_ADD(LOG_FLOAT, tauY, &out.torque[1])
LOG_ADD(LOG_FLOAT, tauZ, &out.torque[2])
LOG_ADD(LOG_FLOAT, rateSpX, &out.rate_sp[0])
LOG_ADD(LOG_FLOAT, rateSpY, &out.rate_sp[1])
LOG_ADD(LOG_FLOAT, rateSpZ, &out.rate_sp[2])
LOG_ADD(LOG_FLOAT, iVelX, &S.i_vel[0])
LOG_ADD(LOG_FLOAT, iVelY, &S.i_vel[1])
LOG_ADD(LOG_FLOAT, iVelZ, &S.i_vel[2])
LOG_GROUP_STOP(cascade)

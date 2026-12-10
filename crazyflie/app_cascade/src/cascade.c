/*
 * cascade.c - voir cascade.h. Même architecture que PX4 / ArduPilot :
 *   position --P--> vitesse --PI--> accélération -> (poussée, attitude voulue)
 *   attitude --P--> vitesse angulaire --PID--> couples
 */
#include "cascade.h"

#include <math.h>
#include <string.h>

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void cross(const float a[3], const float b[3], float c[3]) {
  c[0] = a[1] * b[2] - a[2] * b[1];
  c[1] = a[2] * b[0] - a[0] * b[2];
  c[2] = a[0] * b[1] - a[1] * b[0];
}

static float norm3(const float a[3]) { return sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

static void quat_mul(const float a[4], const float b[4], float c[4]) {
  c[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  c[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  c[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  c[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

/* 3e colonne de R(q) : axe z du corps exprimé dans le monde */
static void body_z(const float q[4], float z[3]) {
  const float w = q[0], x = q[1], y = q[2], k = q[3];
  z[0] = 2.0f * (x * k + w * y);
  z[1] = 2.0f * (y * k - w * x);
  z[2] = 1.0f - 2.0f * (x * x + y * y);
}

/* Matrice de rotation (colonnes x, y, z) -> quaternion, méthode de Shepperd */
static void rot_to_quat(const float cx[3], const float cy[3], const float cz[3], float q[4]) {
  const float R00 = cx[0], R10 = cx[1], R20 = cx[2];
  const float R01 = cy[0], R11 = cy[1], R21 = cy[2];
  const float R02 = cz[0], R12 = cz[1], R22 = cz[2];
  const float tr = R00 + R11 + R22;
  float s;
  if (tr > 0.0f) {
    s = 2.0f * sqrtf(tr + 1.0f);
    q[0] = 0.25f * s; q[1] = (R21 - R12) / s; q[2] = (R02 - R20) / s; q[3] = (R10 - R01) / s;
  } else if (R00 > R11 && R00 > R22) {
    s = 2.0f * sqrtf(1.0f + R00 - R11 - R22);
    q[0] = (R21 - R12) / s; q[1] = 0.25f * s; q[2] = (R01 + R10) / s; q[3] = (R02 + R20) / s;
  } else if (R11 > R22) {
    s = 2.0f * sqrtf(1.0f + R11 - R00 - R22);
    q[0] = (R02 - R20) / s; q[1] = (R01 + R10) / s; q[2] = 0.25f * s; q[3] = (R12 + R21) / s;
  } else {
    s = 2.0f * sqrtf(1.0f + R22 - R00 - R11);
    q[0] = (R10 - R01) / s; q[1] = (R02 + R20) / s; q[2] = (R12 + R21) / s; q[3] = 0.25f * s;
  }
  if (q[0] < 0.0f) { q[0] = -q[0]; q[1] = -q[1]; q[2] = -q[2]; q[3] = -q[3]; }
}

void cascade_default_params(cascade_params_t *P, float mass, const float J[3], float thrust_max) {
  const cascade_params_t d = {
    .kp_pos = {1.0f, 1.0f, 1.5f},
    .kp_vel = {4.0f, 4.0f, 4.0f}, .ki_vel = {3.0f, 3.0f, 2.0f}, .i_vel_max = {5.0f, 5.0f, 5.0f},
    .kp_att = {10.0f, 10.0f, 3.0f},
    .kp_rate = {30.0f, 30.0f, 10.0f}, .ki_rate = {10.0f, 10.0f, 5.0f}, .kd_rate = {0.0f, 0.0f, 0.0f},
    .i_rate_max = {20.0f, 20.0f, 10.0f},
    .v_max_xy = 5.0f, .v_max_z = 3.0f, .tilt_max = 0.6108652f /* 35° */,
    .rate_max = {3.5f, 3.5f, 2.0f},
    .g = 9.81f, .drag = 0.0f,
  };
  *P = d;
  P->mass = mass;
  P->J[0] = J[0]; P->J[1] = J[1]; P->J[2] = J[2];
  P->thrust_max = thrust_max;
}

void cascade_reset(cascade_state_t *S) { memset(S, 0, sizeof(*S)); }

void cascade_update(const cascade_params_t *P, cascade_state_t *S, const cascade_input_t *in,
                    const cascade_ref_t *ref, float dt, cascade_output_t *out) {
  int i;
  /* ---- position -> vitesse voulue ---- */
  float v_sp[3];
  for (i = 0; i < 3; i++) v_sp[i] = P->kp_pos[i] * (ref->p[i] - in->p[i]) + ref->v[i];
  float n_xy = sqrtf(v_sp[0] * v_sp[0] + v_sp[1] * v_sp[1]);
  if (n_xy > P->v_max_xy) { v_sp[0] *= P->v_max_xy / n_xy; v_sp[1] *= P->v_max_xy / n_xy; }
  v_sp[2] = clampf(v_sp[2], -P->v_max_z, P->v_max_z);

  /* ---- vitesse -> accélération voulue (PI + anticipation) ---- */
  float F[3];
  for (i = 0; i < 3; i++) {
    const float e = v_sp[i] - in->v[i];
    S->i_vel[i] = clampf(S->i_vel[i] + P->ki_vel[i] * e * dt, -P->i_vel_max[i], P->i_vel_max[i]);
    const float a_sp = P->kp_vel[i] * e + S->i_vel[i] + ref->a[i];
    F[i] = P->mass * a_sp + P->drag * in->v[i];
  }
  F[2] += P->mass * P->g;
  if (F[2] < 0.1f * P->mass * P->g) F[2] = 0.1f * P->mass * P->g;
  n_xy = sqrtf(F[0] * F[0] + F[1] * F[1]);
  const float lim = F[2] * tanf(P->tilt_max);
  if (n_xy > lim) { F[0] *= lim / n_xy; F[1] *= lim / n_xy; }

  /* ---- poussée = projection sur l'axe z actuel du corps ---- */
  float zb[3];
  body_z(in->q, zb);
  out->thrust = clampf(F[0] * zb[0] + F[1] * zb[1] + F[2] * zb[2], 0.0f, 0.95f * P->thrust_max);

  /* ---- attitude voulue : z_corps selon F, cap selon le lacet voulu ---- */
  const float nF = norm3(F);
  const float z_d[3] = {F[0] / nF, F[1] / nF, F[2] / nF};
  const float x_c[3] = {cosf(ref->yaw), sinf(ref->yaw), 0.0f};
  float y_d[3], x_d[3];
  cross(z_d, x_c, y_d);
  const float ny = norm3(y_d);
  y_d[0] /= ny; y_d[1] /= ny; y_d[2] /= ny;
  cross(y_d, z_d, x_d);
  rot_to_quat(x_d, y_d, z_d, out->q_sp);

  /* ---- attitude -> vitesse angulaire voulue ---- */
  const float q_conj[4] = {in->q[0], -in->q[1], -in->q[2], -in->q[3]};
  float q_err[4];
  quat_mul(q_conj, out->q_sp, q_err);
  const float sgn = q_err[0] < 0.0f ? -1.0f : 1.0f;   /* chemin le plus court */
  for (i = 0; i < 3; i++)
    out->rate_sp[i] = clampf(2.0f * P->kp_att[i] * sgn * q_err[i + 1], -P->rate_max[i], P->rate_max[i]);

  /* ---- vitesse angulaire -> couples (PID, D sur la mesure) ---- */
  float alpha[3];
  for (i = 0; i < 3; i++) {
    const float e = out->rate_sp[i] - in->w[i];
    S->i_rate[i] = clampf(S->i_rate[i] + P->ki_rate[i] * e * dt, -P->i_rate_max[i], P->i_rate_max[i]);
    const float d = S->has_prev ? -(in->w[i] - S->w_prev[i]) / dt : 0.0f;
    S->w_prev[i] = in->w[i];
    alpha[i] = P->kp_rate[i] * e + S->i_rate[i] + P->kd_rate[i] * d;
  }
  S->has_prev = 1;
  /* τ = J α + ω × J ω */
  const float Jw[3] = {P->J[0] * in->w[0], P->J[1] * in->w[1], P->J[2] * in->w[2]};
  float wxJw[3];
  cross(in->w, Jw, wxJw);
  for (i = 0; i < 3; i++) out->torque[i] = P->J[i] * alpha[i] + wxJw[i];
}

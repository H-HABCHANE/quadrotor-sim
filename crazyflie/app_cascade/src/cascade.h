/*
 * cascade.h - Commande en cascade d'un quadricoptère, en C pur (aucune dépendance).
 *
 * Traduction de drone/controller.py du projet quadrotor-sim. Ce même fichier est :
 *   - compilé en bibliothèque partagée pour être testé dans le simulateur Python (crazyflie/sil.py),
 *   - compilé dans le firmware du Crazyflie (controller_cascade.c).
 *
 * Repères : monde (x, y, z haut), corps (x avant, y gauche, z haut). Quaternion [w, x, y, z].
 * Sortie : poussée totale [N] et couples [N m] dans le repère corps, avant le mixeur.
 */
#ifndef CASCADE_H
#define CASCADE_H

typedef struct {
  float kp_pos[3];
  float kp_vel[3], ki_vel[3], i_vel_max[3];  /* i_vel_max : limite du terme intégral [m/s²] */
  float kp_att[3];
  float kp_rate[3], ki_rate[3], kd_rate[3], i_rate_max[3];
  float v_max_xy, v_max_z;                    /* [m/s] */
  float tilt_max;                             /* [rad] */
  float rate_max[3];                          /* [rad/s] */
  float mass, g, drag;                        /* [kg], [m/s²], [N/(m/s)] */
  float J[3];                                 /* inertie principale [kg m²] */
  float thrust_max;                           /* poussée totale maximale autorisée [N] */
} cascade_params_t;

typedef struct {
  float i_vel[3], i_rate[3], w_prev[3];
  int has_prev;
} cascade_state_t;

typedef struct {
  float p[3], v[3];  /* position, vitesse (monde) */
  float q[4];        /* attitude, quaternion corps -> monde [w, x, y, z] */
  float w[3];        /* vitesse angulaire (corps) [rad/s] */
} cascade_input_t;

typedef struct {
  float p[3], v[3], a[3];  /* consigne et anticipation (monde) */
  float yaw;               /* [rad] */
} cascade_ref_t;

typedef struct {
  float thrust;     /* [N] */
  float torque[3];  /* [N m] */
  float rate_sp[3]; /* consigne de vitesse angulaire, pour le journal [rad/s] */
  float q_sp[4];    /* attitude voulue, pour le journal */
} cascade_output_t;

/* Gains par défaut (ceux du simulateur, normalisés par la masse et l'inertie). */
void cascade_default_params(cascade_params_t *P, float mass, const float J[3], float thrust_max);
void cascade_reset(cascade_state_t *S);
void cascade_update(const cascade_params_t *P, cascade_state_t *S, const cascade_input_t *in,
                    const cascade_ref_t *ref, float dt, cascade_output_t *out);

#endif

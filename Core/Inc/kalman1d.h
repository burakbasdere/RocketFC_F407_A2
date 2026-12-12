#ifndef KALMAN1D_H
#define KALMAN1D_H

#include <stdbool.h>

typedef struct {
  float x[3];
  float p[3][3];
  float q_alt;
  float q_vel;
  float q_acc;
  float r_alt;
  float r_acc;
  bool initialized;
} kalman1d_t;

void kalman1d_init(kalman1d_t *kf, float altitude_m, float velocity_mps, float acceleration_mps2);
void kalman1d_predict(kalman1d_t *kf, float dt_s);
void kalman1d_update_altitude(kalman1d_t *kf, float altitude_m);
void kalman1d_update_acceleration(kalman1d_t *kf, float acceleration_mps2);
float kalman1d_altitude(const kalman1d_t *kf);
float kalman1d_velocity(const kalman1d_t *kf);
float kalman1d_acceleration(const kalman1d_t *kf);

#endif

#include "kalman1d.h"

#include <string.h>

static void update_scalar(kalman1d_t *kf, const float h[3], float z, float r)
{
  float ph[3] = { 0.0f, 0.0f, 0.0f };
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      ph[i] += kf->p[i][j] * h[j];
    }
  }

  float s = r;
  for (int i = 0; i < 3; i++) {
    s += h[i] * ph[i];
  }
  if (s <= 0.000001f) {
    return;
  }

  float k[3];
  for (int i = 0; i < 3; i++) {
    k[i] = ph[i] / s;
  }

  float hx = 0.0f;
  for (int i = 0; i < 3; i++) {
    hx += h[i] * kf->x[i];
  }
  const float y = z - hx;
  for (int i = 0; i < 3; i++) {
    kf->x[i] += k[i] * y;
  }

  float kh[3][3];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      kh[i][j] = k[i] * h[j];
    }
  }

  float i_minus_kh[3][3];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      i_minus_kh[i][j] = ((i == j) ? 1.0f : 0.0f) - kh[i][j];
    }
  }

  float p_new[3][3] = { 0 };
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int n = 0; n < 3; n++) {
        p_new[i][j] += i_minus_kh[i][n] * kf->p[n][j];
      }
    }
  }
  memcpy(kf->p, p_new, sizeof(kf->p));
}

void kalman1d_init(kalman1d_t *kf, float altitude_m, float velocity_mps, float acceleration_mps2)
{
  memset(kf, 0, sizeof(*kf));
  kf->x[0] = altitude_m;
  kf->x[1] = velocity_mps;
  kf->x[2] = acceleration_mps2;
  kf->p[0][0] = 25.0f;
  kf->p[1][1] = 25.0f;
  kf->p[2][2] = 10.0f;
  kf->q_alt = 0.05f;
  kf->q_vel = 0.5f;
  kf->q_acc = 2.0f;
  kf->r_alt = 4.0f;
  kf->r_acc = 16.0f;
  kf->initialized = true;
}

void kalman1d_predict(kalman1d_t *kf, float dt_s)
{
  if (!kf->initialized || (dt_s <= 0.0f)) {
    return;
  }

  const float dt2 = dt_s * dt_s;
  const float f[3][3] = {
    { 1.0f, dt_s, 0.5f * dt2 },
    { 0.0f, 1.0f, dt_s },
    { 0.0f, 0.0f, 1.0f }
  };

  float x_new[3] = { 0.0f, 0.0f, 0.0f };
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      x_new[i] += f[i][j] * kf->x[j];
    }
  }
  memcpy(kf->x, x_new, sizeof(kf->x));

  float fp[3][3] = { 0 };
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int n = 0; n < 3; n++) {
        fp[i][j] += f[i][n] * kf->p[n][j];
      }
    }
  }

  float p_new[3][3] = { 0 };
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int n = 0; n < 3; n++) {
        p_new[i][j] += fp[i][n] * f[j][n];
      }
    }
  }
  p_new[0][0] += kf->q_alt * dt_s;
  p_new[1][1] += kf->q_vel * dt_s;
  p_new[2][2] += kf->q_acc * dt_s;
  memcpy(kf->p, p_new, sizeof(kf->p));
}

void kalman1d_update_altitude(kalman1d_t *kf, float altitude_m)
{
  const float h[3] = { 1.0f, 0.0f, 0.0f };
  update_scalar(kf, h, altitude_m, kf->r_alt);
}

void kalman1d_update_acceleration(kalman1d_t *kf, float acceleration_mps2)
{
  const float h[3] = { 0.0f, 0.0f, 1.0f };
  update_scalar(kf, h, acceleration_mps2, kf->r_acc);
}

float kalman1d_altitude(const kalman1d_t *kf)
{
  return kf->x[0];
}

float kalman1d_velocity(const kalman1d_t *kf)
{
  return kf->x[1];
}

float kalman1d_acceleration(const kalman1d_t *kf)
{
  return kf->x[2];
}

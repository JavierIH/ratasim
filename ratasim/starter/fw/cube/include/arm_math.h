// CMSIS-DSP's most used, in plain C: its own is ARM assembly in a library.
#ifndef RATASIM_ARM_MATH_H
#define RATASIM_ARM_MATH_H
#include <math.h>
#include <stdint.h>
#include <string.h>

typedef float float32_t;
typedef double float64_t;
typedef int8_t q7_t;
typedef int16_t q15_t;
typedef int32_t q31_t;
typedef int64_t q63_t;
typedef enum {
  ARM_MATH_SUCCESS = 0, ARM_MATH_ARGUMENT_ERROR = -1, ARM_MATH_SIZE_MISMATCH = -3, ARM_MATH_SINGULAR = -5
} arm_status;
#ifndef PI
#define PI 3.14159265358979f
#endif

static inline float32_t arm_sin_f32(float32_t x) { return sinf(x); }
static inline float32_t arm_cos_f32(float32_t x) { return cosf(x); }
static inline void arm_sin_cos_f32(float32_t deg, float32_t *s, float32_t *c) {
  *s = sinf(deg * PI / 180), *c = cosf(deg * PI / 180);
}
static inline arm_status arm_atan2_f32(float32_t y, float32_t x, float32_t *a) {
  return *a = atan2f(y, x), ARM_MATH_SUCCESS;
}
static inline arm_status arm_sqrt_f32(float32_t x, float32_t *r) {
  *r = x < 0 ? 0 : sqrtf(x);
  return x < 0 ? ARM_MATH_ARGUMENT_ERROR : ARM_MATH_SUCCESS;
}

typedef struct { float32_t A0, A1, A2, state[3], Kp, Ki, Kd; } arm_pid_instance_f32;
static inline void arm_pid_init_f32(arm_pid_instance_f32 *s, int32_t reset) {
  s->A0 = s->Kp + s->Ki + s->Kd, s->A1 = -s->Kp - 2 * s->Kd, s->A2 = s->Kd;
  if (reset) memset(s->state, 0, sizeof s->state);
}
static inline void arm_pid_reset_f32(arm_pid_instance_f32 *s) { memset(s->state, 0, sizeof s->state); }
static inline float32_t arm_pid_f32(arm_pid_instance_f32 *s, float32_t in) {
  const float32_t out = s->A0 * in + s->A1 * s->state[0] + s->A2 * s->state[1] + s->state[2];
  s->state[1] = s->state[0], s->state[0] = in, s->state[2] = out;
  return out;
}

#define RATASIM_ARM_EACH(name, value) \
  static inline void name(const float32_t *a, const float32_t *b, float32_t *to, uint32_t n) { \
    for (uint32_t i = 0; i < n; i++) to[i] = value; \
  }
RATASIM_ARM_EACH(arm_add_f32, a[i] + b[i])
RATASIM_ARM_EACH(arm_sub_f32, a[i] - b[i])
RATASIM_ARM_EACH(arm_mult_f32, a[i] * b[i])
static inline void arm_scale_f32(const float32_t *a, float32_t by, float32_t *to, uint32_t n) {
  for (uint32_t i = 0; i < n; i++) to[i] = a[i] * by;
}
static inline void arm_dot_prod_f32(const float32_t *a, const float32_t *b, uint32_t n, float32_t *r) {
  float32_t sum = 0;
  for (uint32_t i = 0; i < n; i++) sum += a[i] * b[i];
  *r = sum;
}
static inline void arm_mean_f32(const float32_t *a, uint32_t n, float32_t *r) {
  float32_t sum = 0;
  for (uint32_t i = 0; i < n; i++) sum += a[i];
  *r = sum / (float32_t)n;
}
static inline void arm_max_f32(const float32_t *a, uint32_t n, float32_t *r, uint32_t *at) {
  *at = 0;
  for (uint32_t i = 1; i < n; i++)
    if (a[i] > a[*at]) *at = i;
  *r = a[*at];
}
static inline void arm_min_f32(const float32_t *a, uint32_t n, float32_t *r, uint32_t *at) {
  *at = 0;
  for (uint32_t i = 1; i < n; i++)
    if (a[i] < a[*at]) *at = i;
  *r = a[*at];
}
#undef RATASIM_ARM_EACH
#endif

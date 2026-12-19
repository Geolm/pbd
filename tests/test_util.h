#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include "pbd.h"
#include <math.h>

#define TEST_PI            (3.14159265f)
#define TEST_PI_2          (1.57079632f)

//-----------------------------------------------------------------------------
static inline pbd_vec2 vset(float x, float y) {return (pbd_vec2) {x, y};}
static inline pbd_vec2 vadd(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2) {a.x + b.x, a.y + b.y};}
static inline pbd_vec2 vsub(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2) {a.x - b.x, a.y - b.y};}
static inline pbd_vec2 vscale(pbd_vec2 a, float f) {return (pbd_vec2) {a.x * f, a.y * f};}
static inline float vdot(pbd_vec2 a, pbd_vec2 b) {return a.x * b.x + a.y * b.y;}
static inline float vcross(pbd_vec2 a, pbd_vec2 b) {return a.x * b.y - a.y * b.x;}
static inline float vlen(pbd_vec2 v) {return sqrtf(v.x * v.x + v.y * v.y);}
static inline float vdist(pbd_vec2 a, pbd_vec2 b) {return vlen(vsub(b, a));}
static inline pbd_vec2 vnormalized(pbd_vec2 v) {float n = vlen(v); return (n > 0.f) ? vscale(v, 1.f / n) : (pbd_vec2) {0.f, 0.f};}
static inline bool vequal(pbd_vec2 a, pbd_vec2 b) {return a.x == b.x && a.y == b.y;}
static inline bool vsimilar(pbd_vec2 a, pbd_vec2 b, float eps) {return fabsf(a.x - b.x) < eps && fabsf(a.y - b.y) < eps;}
static inline bool fsimilar(float a, float b, float eps) {return fabsf(a - b) < eps;}

#endif // TEST_UTIL_H
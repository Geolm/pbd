#ifndef PBD_H
#define PBD_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

//-----------------------------------------------------------------------------
#define PBD_VERSION "1.0.0"

//-----------------------------------------------------------------------------
#define PBD_VEC2_PI            (3.14159265f)
#define PBD_VEC2_PI_2          (1.57079632f)
#define PBD_VEC2_PI_4          (0.78539816f)
#define PBD_VEC2_TAU           (6.28318530f)
#define PBD_VEC2_SQR2          (1.41421356237f)
#define PBD_VEC2_EPSILON       (1.19209290e-7f)
#define PBD_VEC2_EASY_EPSILON  (0.001f)

//-----------------------------------------------------------------------------
static inline float float_sign(float f) {if (f>0.f) return 1.f; if (f<0.f) return -1.f; return 0.f;}
static inline float float_clamp(float f, float a, float b) {if (f<a) return a; if (f>b) return b; return f;}
static inline float float_square(float f) {return f*f;}
static inline float float_min(float a, float b) {return (a<b) ? a : b;}
static inline float float_max(float a, float b) {return (a>b) ? a : b;}
static inline float float_lerp(float a, float b, float t) {return fmaf(a , (1.f - t), (b * t));}
static inline bool float_similar(float a, float b, float epsilon) {return fabsf(a-b) < epsilon;}

typedef struct {float x, y;} pbd_vec2;

//-----------------------------------------------------------------------------
static inline pbd_vec2 pbd_vec2_splat(float value) {return (pbd_vec2) {value, value};}
static inline pbd_vec2 pbd_vec2_set(float x, float y) {return (pbd_vec2) {x, y};}
static inline pbd_vec2 pbd_vec2_zero(void) {return (pbd_vec2) {0.f, 0.f};}
static inline pbd_vec2 pbd_vec2_one(void) {return (pbd_vec2) {1.f, 1.f};}
static inline pbd_vec2 pbd_vec2_direction(float angle) {return (pbd_vec2) {cosf(angle), sinf(angle)};}
static inline pbd_vec2 pbd_vec2_add(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2) {a.x + b.x, a.y + b.y};}
static inline pbd_vec2 pbd_vec2_sub(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2) {a.x - b.x, a.y - b.y};}
static inline pbd_vec2 pbd_vec2_scale(pbd_vec2 a, float f) {return (pbd_vec2) {a.x * f, a.y * f};}
static inline pbd_vec2 pbd_vec2_skew(pbd_vec2 v) {return (pbd_vec2) {-v.y, v.x};}
static inline pbd_vec2 pbd_vec2_mul(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2){a.x * b.x, a.y * b.y};}
static inline pbd_vec2 pbd_vec2_div(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2){a.x / b.x, a.y / b.y};}
static inline float pbd_vec2_dot(pbd_vec2 a, pbd_vec2 b) {return fmaf(a.x, b.x, a.y * b.y);}
static inline float pbd_vec2_sq_length(pbd_vec2 v) {return pbd_vec2_dot(v, v);}
static inline float pbd_vec2_length(pbd_vec2 v) {return sqrtf(pbd_vec2_sq_length(v));}
static inline float pbd_vec2_sq_distance(pbd_vec2 a, pbd_vec2 b) {return pbd_vec2_sq_length(pbd_vec2_sub(b, a));}
static inline float pbd_vec2_distance(pbd_vec2 a, pbd_vec2 b) {return pbd_vec2_length(pbd_vec2_sub(b, a));}
static inline pbd_vec2 pbd_vec2_reflect(pbd_vec2 v, pbd_vec2 normal) {return pbd_vec2_sub(v, pbd_vec2_scale(normal, pbd_vec2_dot(v, normal) * 2.f));}
static inline pbd_vec2 pbd_vec2_min(pbd_vec2 v, pbd_vec2 op) {return (pbd_vec2) {.x = (v.x < op.x) ? v.x : op.x, .y = (v.y < op.y) ? v.y : op.y};}
static inline pbd_vec2 pbd_vec2_min3(pbd_vec2 a, pbd_vec2 b, pbd_vec2 c) {return pbd_vec2_min(a, pbd_vec2_min(b, c));}
static inline pbd_vec2 pbd_vec2_min4(pbd_vec2 a, pbd_vec2 b, pbd_vec2 c, pbd_vec2 d) {return pbd_vec2_min(a, pbd_vec2_min3(b, c, d));}
static inline pbd_vec2 pbd_vec2_max(pbd_vec2 v, pbd_vec2 op) {return (pbd_vec2) {.x = (v.x > op.x) ? v.x : op.x, .y = (v.y > op.y) ? v.y : op.y};}
static inline pbd_vec2 pbd_vec2_max3(pbd_vec2 a, pbd_vec2 b, pbd_vec2 c) {return pbd_vec2_max(a, pbd_vec2_max(b, c));}
static inline pbd_vec2 pbd_vec2_max4(pbd_vec2 a, pbd_vec2 b, pbd_vec2 c, pbd_vec2 d) {return pbd_vec2_max(a, pbd_vec2_max3(b, c, d));}
static inline pbd_vec2 pbd_vec2_clamp(pbd_vec2 v, pbd_vec2 lower_bound, pbd_vec2 higher_bound) {return pbd_vec2_min(pbd_vec2_max(v, lower_bound), higher_bound);}
static inline pbd_vec2 pbd_vec2_saturate(pbd_vec2 v) {return pbd_vec2_clamp(v, pbd_vec2_splat(0.f), pbd_vec2_splat(1.f));}
static inline bool pbd_vec2_equal(pbd_vec2 a, pbd_vec2 b) {return (a.x == b.x && a.y == b.y);}
static inline bool pbd_vec2_similar(pbd_vec2 a, pbd_vec2 b, float epsilon) {return (fabsf(a.x - b.x) < epsilon) && (fabsf(a.y - b.y) < epsilon);}
static inline pbd_vec2 pbd_vec2_neg(pbd_vec2 a) {return  (pbd_vec2){-a.x, -a.y};}
static inline pbd_vec2 pbd_vec2_abs(pbd_vec2 a) {return (pbd_vec2) {.x = fabsf(a.x), .y = fabsf(a.y)};}
static inline bool pbd_vec2_all_less(pbd_vec2 a, pbd_vec2 b) {return (a.x < b.x && a.y < b.y);}
static inline bool pbd_vec2_any_less(pbd_vec2 a, pbd_vec2 b) {return (a.x < b.x || a.y < b.y);}
static inline bool pbd_vec2_all_greater(pbd_vec2 a, pbd_vec2 b) {return (a.x > b.x && a.y > b.y);}
static inline bool pbd_vec2_any_greater(pbd_vec2 a, pbd_vec2 b) {return (a.x > b.x || a.y > b.y);}
static inline float pbd_vec2_cross(pbd_vec2 a, pbd_vec2 b) {return fmaf(a.x, b.y, - a.y * b.x);}
static inline pbd_vec2 pbd_vec2_sign(pbd_vec2 a) {return (pbd_vec2) {float_sign(a.x), float_sign(a.y)};}
static inline pbd_vec2 pbd_vec2_pow(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2) {powf(a.x, b.x), powf(a.y, b.y)};}
static inline float pbd_vec2_atan2(pbd_vec2 v) {return atan2f(v.y, v.x);}
static inline void pbd_vec2_swap(pbd_vec2* a, pbd_vec2* b) {pbd_vec2 tmp = *a; *a = *b; *b = tmp;}
static inline pbd_vec2 pbd_vec2_rotate(pbd_vec2 point, pbd_vec2 rotation) {return (pbd_vec2) {fmaf(point.x, rotation.x, -point.y * rotation.y), fmaf(point.y, rotation.x, point.x * rotation.y)};}
static inline pbd_vec2 pbd_vec2_floor(pbd_vec2 a) {return (pbd_vec2) {floorf(a.x), floorf(a.y)};}
static inline pbd_vec2 pbd_vec2_lerp(pbd_vec2 a, pbd_vec2 b, float t)
{
    float one_minus_t = 1.f - t;
    return (pbd_vec2) {.x = fmaf(a.x , one_minus_t, b.x * t), .y = fmaf(a.y , one_minus_t, b.y * t)};
}
static inline pbd_vec2 pbd_vec2_quadratic_bezier(pbd_vec2 p0, pbd_vec2 p1, pbd_vec2 p2, float t)
{
    float omt = 1.f-t;
    float c0 = omt * omt;
    float c1 = 2.f * omt * t;
    float c2 = t * t;
    return (pbd_vec2)
    {
        .x = fmaf(p0.x, c0, fmaf(p1.x, c1, p2.x * c2)),
        .y = fmaf(p0.y, c0, fmaf(p1.y, c1, p2.y * c2))
    };
}

static inline pbd_vec2 pbd_vec2_quadratic_bezier_tangent(pbd_vec2 p0, pbd_vec2 p1, pbd_vec2 p2, float t)
{
    float omt = 1.f-t;
    return pbd_vec2_add(pbd_vec2_scale(pbd_vec2_sub(p1, p0), omt * 2.f), pbd_vec2_scale(pbd_vec2_sub(p2, p1), 2.f * t));
}

static inline float pbd_vec2_normalize(pbd_vec2* v)
{
    float norm = pbd_vec2_length(*v);
    if (norm <= PBD_VEC2_EPSILON)
        return 0.f;

    *v = pbd_vec2_scale(*v, 1.f / norm);
    return norm;
}

static inline pbd_vec2 pbd_vec2_normalized(pbd_vec2 v)
{
    float norm = pbd_vec2_length(v);
    if (norm <= PBD_VEC2_EPSILON)
        return pbd_vec2_zero();

    return pbd_vec2_scale(v, 1.f / pbd_vec2_length(v));
}

static inline float pbd_vec2_relative_epsilon(pbd_vec2 a, float epsilon)
{
    a = pbd_vec2_abs(a);
    return float_max(a.x, a.y) * epsilon;
}

static inline float pbd_vec2_signed_area(pbd_vec2 a, pbd_vec2 b, pbd_vec2 c)
{
    return pbd_vec2_cross(pbd_vec2_sub(b, a), pbd_vec2_sub(c, b));
}

static inline bool pbd_vec2_colinear(pbd_vec2 a, pbd_vec2 b, pbd_vec2 c, float epsilon)
{
    return fabsf(pbd_vec2_signed_area(a, b, c)) < pbd_vec2_relative_epsilon(pbd_vec2_max3(a, b, c), epsilon);
}

static inline float pbd_vec2_angle_between(pbd_vec2 a, pbd_vec2 b)
{
    return atan2f(pbd_vec2_cross(a, b), pbd_vec2_dot(a, b));
}

//-----------------------------------------------------------------------------------------------------------------------------
// Position-based dynamics
//
// * instant constraint enforcement
//-----------------------------------------------------------------------------------------------------------------------------

typedef struct angle_constraint
{
    uint16_t p0, p1, p2;
    float min_angle;
    float max_angle;
    float stiffness;
    bool signed_angle;
    // signed only; when out of range, pick min_angle if the angle is >= 0, otherwise
    // max_angle. Intended for joint limits where one bound is +-pi ([m, pi] or [-pi, -m]):
    // a joint bent the wrong way is straightened instead of folded.
    bool unfold;
} angle_constraint;

typedef struct distance_constraint
{
    uint16_t p0, p1;
    float min_distance, max_distance;
    float stiffness;
} distance_constraint;

typedef struct ik_constraint
{
    uint16_t p0, p1, p2;
    float radius0;  // between h0 and h1
    float radius1;  // between h1 and h2
    float direction; // -1.f or 1.f, the solver gives two solutions, you have to choose
} ik_constraint;

typedef struct pbd_particle
{
    pbd_vec2 position;
    pbd_vec2 previous_position;   // set equal to position at init (zero velocity)
    pbd_vec2 force;               // accumulated by the caller, applied and cleared by pbd_integrate
    float inv_mass;               // 0 = pinned
} pbd_particle;

// A shared, read-only set of constraints, solved on any particle array that matches
// its layout. The caller owns every array and fills the rig with a designated
// initializer; the rig keeps the pointers, so the arrays must outlive it. Nothing is
// allocated or copied.
typedef struct pbd_rig
{
    const distance_constraint* distances; uint32_t num_distances;
    const angle_constraint* angles;       uint32_t num_angles;
    const ik_constraint* iks;             uint32_t num_iks;
    uint32_t num_particles;               // layout every instance must match
} pbd_rig;

// Advance every particle one fixed step of position Verlet:
//     x += (x - x_prev) * (1 - damping) + (acceleration + force * inv_mass) * dt * dt
//
// A fixed dt gives deterministic results on the same binary and platform. damping, in
// [0, 1], scales the velocity per step, so it depends on dt. acceleration is uniform
// and does not depend on mass (e.g. gravity); each particle's accumulated force does.
//
// force is cleared on every particle after the call, pinned ones included, so forces
// must be added again before each call (a pinned particle can't build up a force that
// kicks it when it is later unpinned). Pinned particles (inv_mass == 0) are not moved:
// neither position nor previous_position is touched. If you unpin a particle, set
// previous_position = position first, otherwise any kinematic move made while pinned
// becomes a velocity kick.
void pbd_integrate(pbd_particle* particles, uint32_t num_particles, pbd_vec2 acceleration, float dt, float damping);

void solve_distance_constraint(const distance_constraint* c, pbd_particle* particles, uint32_t num_particles);
void solve_angle_constraint(const angle_constraint* c, pbd_particle* particles, uint32_t num_particles);
void solve_ik_constraint(const ik_constraint* c, pbd_particle* particles, uint32_t num_particles);

// Solve the rig's constraints on one instance. num_particles must equal
// rig->num_particles (asserted). Each iteration solves distances, then angles, then IK:
// IK is a hard constraint that places p1 directly, so it goes last. Within each array
// the constraints are solved in array order, so sort them root to tip: Gauss-Seidel
// converges faster on hierarchies that way.
void pbd_rig_solve(const pbd_rig* rig, pbd_particle* particles, uint32_t num_particles, uint32_t iterations);

#endif

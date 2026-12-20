// pbd - point based dynamics
//
// Do this:
//    #define PBD_IMPLEMENTATION
// before you include this file in *one* C or C++ file to create the
// implementation.
//
//    // i.e. it should look like this:
//    #include ...
//    #include ...
//    #define PBD_IMPLEMENTATION
//    #include "pbd.h"
//
// All other files just #include "pbd.h" to get the API.
// Link with -lm. See LICENSE for rights and warranty disclaimer.

#ifndef PBD_H
#define PBD_H

#include <stdbool.h>
#include <stdint.h>

#define PBD_VERSION "0.2.0"

//-----------------------------------------------------------------------------
typedef struct {float x, y;} pbd_vec2;

//-----------------------------------------------------------------------------
typedef struct {pbd_vec2 min, max;} pbd_aabb;

//-----------------------------------------------------------------------------
typedef struct pbd_angle_constraint
{
    uint16_t p0, p1, p2;
    float min_angle;    // signed variant only: the unsigned variant never enforces it
    float max_angle;    // bounds the turn; the unsigned variant relaxes toward it, not onto it
    float stiffness;    // in [0, 1]: fraction of the correction to apply
    bool signed_angle;
    // signed only; when out of range, pick min_angle if the angle is >= 0, otherwise
    // max_angle. Intended for joint limits where one bound is +-pi ([m, pi] or [-pi, -m]):
    // a joint bent the wrong way is straightened instead of folded.
    bool unfold;
} pbd_angle_constraint;

typedef struct pbd_distance_constraint
{
    uint16_t p0, p1;
    float min_distance, max_distance;   // min_distance <= max_distance
    float stiffness;                    // in [0, 1]: fraction of the correction to apply
} pbd_distance_constraint;

// Hard constraint: the solver places p1 directly and ignores inv_mass, so a pinned p1 still
// moves. p0 and p2 are expected to be the pinned ends, p1 the free elbow.
typedef struct pbd_ik_constraint
{
    uint16_t p0, p1, p2;
    float radius0;  // rest length |p0 -> p1|
    float radius1;  // rest length |p1 -> p2|
    float direction; // -1.f or 1.f, the solver gives two solutions, you have to choose
} pbd_ik_constraint;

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
    const pbd_distance_constraint* distances; uint32_t num_distances;
    const pbd_angle_constraint* angles;       uint32_t num_angles;
    const pbd_ik_constraint* iks;             uint32_t num_iks;
    uint32_t num_particles;               // layout every instance must match
} pbd_rig;

// One keyframe of an animation clip: particle is at offset from the clip's
// root particle at time.
typedef struct
{
    uint32_t particle;
    float time;       // keys must be sorted by particle, then by time
    pbd_vec2 offset;  // added to the root particle's position
} pbd_key;

// An animation clip: keyframes for particles of a rig instance, expressed
// relative to the instance's root particle, so the same clip drives every
// instance of a rig regardless of placement. The caller owns the keys array;
// nothing is copied. The root is the reference frame: position it yourself
// (kinematically or by physics) and do not key it.
typedef struct
{
    uint32_t root;            // reference particle, must not be keyed
    const pbd_key* keys;      // sorted by particle, then by time
    uint32_t num_keys;
} pbd_clip;

//-----------------------------------------------------------------------------
typedef struct {pbd_vec2 center; float radius;} pbd_disc;

// Uneven capsule: radius0 at p0, radius1 at p1, lerped linearly along the axis.
// The solid is the union of discs swept along the segment, so it is convex.
// radius0 == radius1 is a uniform capsule; p0 == p1 degenerates to a disc.
typedef struct {pbd_vec2 p0, p1; float radius0, radius1;} pbd_capsule;

// Push-out of the first shape out of the second. Translate the first shape by
// normal * depth and the two shapes are separated. When depth == 0 the shapes are
// separated (touching counts as 0) and normal/point are zero.
// Preconditions: box non-degenerate (min < max componentwise), radii >= 0.
typedef struct
{
    float depth;    // > 0 = penetrating
    pbd_vec2 normal;    // unit push-out direction, valid when depth > 0
    pbd_vec2 point;     // midpoint of the closest-approach pair, or an approximation where noted
} pbd_penetration;

#ifdef __cplusplus
extern "C" {
#endif

//-----------------------------------------------------------------------------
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

// Solve one constraint in place on an instance. Every index must be < num_particles
// (asserted, so a bad index is undefined behaviour in a Release build). Corrections write
// position only: previous_position is left alone, so a correction shows up as velocity
// on the next pbd_integrate step, which is what makes consecutive solves settle.
void pbd_solve_distance_constraint(const pbd_distance_constraint* c, pbd_particle* particles, uint32_t num_particles);
void pbd_solve_angle_constraint(const pbd_angle_constraint* c, pbd_particle* particles, uint32_t num_particles);
void pbd_solve_ik_constraint(const pbd_ik_constraint* c, pbd_particle* particles, uint32_t num_particles);

// Solve the rig's constraints on one instance. num_particles must equal
// rig->num_particles (asserted). Each iteration solves distances, then angles, then IK:
// IK is a hard constraint that places p1 directly, so it goes last. Within each array
// the constraints are solved in array order, so sort them root to tip: Gauss-Seidel
// converges faster on hierarchies that way.
void pbd_rig_solve(const pbd_rig* rig, pbd_particle* particles, uint32_t num_particles, uint32_t iterations);

// Drive the clip's keyed particles at time t, relative to the root particle's
// current position: position = root + offset(t), previous_position = root +
// offset(t - dt), so keyed particles carry the clip's velocity relative to the
// root (the root's own motion is not included; add it yourself on release).
// dt <= 0 places them at rest. Times outside a particle's keys hold its end
// key; loop by wrapping t yourself. Keyed particles are moved regardless of
// inv_mass; particles without keys are untouched. Index and sort order are
// preconditions (out-of-range indices and a keyed root are asserted).
void pbd_clip_apply(const pbd_clip* clip, pbd_particle* particles, uint32_t num_particles, float t, float dt);

//-----------------------------------------------------------------------------
// Push-out of the first shape out of the second. Translate the first shape by
// normal * depth and the two shapes are separated.
pbd_penetration pbd_disc_vs_aabb(pbd_disc d, pbd_aabb box);

// Exact minimum translation against the box's face normals: the solid's extent along
// such an axis is reached at an axis endpoint, so projecting the endpoint discs gives
// the interval to clear. Unlike pbd_disc_vs_aabb, a corner contact is resolved along
// a face normal rather than the corner diagonal: the diagonal push only clears the
// contacting disc, not the rest of the swept axis. point is approximate here: the
// capsule's axis midpoint and its clamp onto the box.
pbd_penetration pbd_capsule_vs_aabb(pbd_capsule c, pbd_aabb box);

// Approximate, and exact for uniform capsules: the closest pair on the two axes fixes
// both contact points, but the swept radius at that pair is used as if it were the
// radius of the whole solid, so an uneven capsule's true deepest pair can be deeper.
// When the axes cross the push-out walks one axis off the other's end, so it clears
// the overlap over repeated solves (which is what the position solver does per pass).
pbd_penetration pbd_capsule_vs_capsule(pbd_capsule a, pbd_capsule b);

#ifdef __cplusplus
}
#endif

#endif // PBD_H

#ifdef PBD_IMPLEMENTATION
#undef PBD_IMPLEMENTATION

#include <assert.h>
#include <float.h>
#include <math.h>

#define PBD_EPSILON (1e-6f)

#define PBD_VEC2_PI            (3.14159265f)
#define PBD_VEC2_PI_2          (1.57079632f)
#define PBD_VEC2_EPSILON       (1.19209290e-7f)

//-----------------------------------------------------------------------------
static inline float pbd_float_sign(float f) {if (f>0.f) return 1.f; if (f<0.f) return -1.f; return 0.f;}
static inline float pbd_float_clamp(float f, float a, float b) {if (f<a) return a; if (f>b) return b; return f;}
static inline float pbd_float_square(float f) {return f*f;}
static inline float pbd_float_min(float a, float b) {return (a<b) ? a : b;}
static inline float pbd_float_max(float a, float b) {return (a>b) ? a : b;}
static inline float pbd_float_lerp(float a, float b, float t) {return fmaf(a , (1.f - t), (b * t));}

//-----------------------------------------------------------------------------
static inline pbd_vec2 pbd_vec2_set(float x, float y) {return (pbd_vec2) {x, y};}
static inline pbd_vec2 pbd_vec2_add(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2) {a.x + b.x, a.y + b.y};}
static inline pbd_vec2 pbd_vec2_sub(pbd_vec2 a, pbd_vec2 b) {return (pbd_vec2) {a.x - b.x, a.y - b.y};}
static inline pbd_vec2 pbd_vec2_scale(pbd_vec2 a, float f) {return (pbd_vec2) {a.x * f, a.y * f};}
static inline pbd_vec2 pbd_vec2_skew(pbd_vec2 v) {return (pbd_vec2) {-v.y, v.x};}
static inline pbd_vec2 pbd_vec2_neg(pbd_vec2 a) {return (pbd_vec2) {-a.x, -a.y};}
static inline float pbd_vec2_dot(pbd_vec2 a, pbd_vec2 b) {return fmaf(a.x, b.x, a.y * b.y);}
static inline float pbd_vec2_cross(pbd_vec2 a, pbd_vec2 b) {return fmaf(a.x, b.y, - a.y * b.x);}
static inline float pbd_vec2_sq_length(pbd_vec2 v) {return pbd_vec2_dot(v, v);}
static inline float pbd_vec2_length(pbd_vec2 v) {return sqrtf(pbd_vec2_sq_length(v));}
static inline pbd_vec2 pbd_vec2_direction(float angle) {return (pbd_vec2) {cosf(angle), sinf(angle)};}
static inline pbd_vec2 pbd_vec2_min(pbd_vec2 v, pbd_vec2 op) {return (pbd_vec2) {.x = (v.x < op.x) ? v.x : op.x, .y = (v.y < op.y) ? v.y : op.y};}
static inline pbd_vec2 pbd_vec2_max(pbd_vec2 v, pbd_vec2 op) {return (pbd_vec2) {.x = (v.x > op.x) ? v.x : op.x, .y = (v.y > op.y) ? v.y : op.y};}
static inline pbd_vec2 pbd_vec2_clamp(pbd_vec2 v, pbd_vec2 lower_bound, pbd_vec2 higher_bound)
{
    return pbd_vec2_min(pbd_vec2_max(v, lower_bound), higher_bound);
}
static inline bool pbd_vec2_all_greater(pbd_vec2 a, pbd_vec2 b) {return (a.x > b.x && a.y > b.y);}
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
        return (pbd_vec2) {0.f, 0.f};

    return pbd_vec2_scale(v, 1.f / norm);
}
static inline pbd_vec2 pbd_vec2_rotate(pbd_vec2 point, pbd_vec2 rotation)
{
    return (pbd_vec2) {fmaf(point.x, rotation.x, -point.y * rotation.y), fmaf(point.y, rotation.x, point.x * rotation.y)};
}
static inline pbd_vec2 pbd_vec2_lerp(pbd_vec2 a, pbd_vec2 b, float t)
{
    float one_minus_t = 1.f - t;
    return (pbd_vec2) {.x = fmaf(a.x , one_minus_t, b.x * t), .y = fmaf(a.y , one_minus_t, b.y * t)};
}

//-----------------------------------------------------------------------------
static inline bool pbd_aabb_is_valid(pbd_aabb box)
{
    return pbd_vec2_all_greater(box.max, box.min);
}

//-----------------------------------------------------------------------------
static inline bool pbd_aabb_test_point(const pbd_aabb* box, pbd_vec2 point)
{
    return !(point.x < box->min.x || point.y < box->min.y || point.x > box->max.x || point.y > box->max.y);
}

//-----------------------------------------------------------------------------
void pbd_integrate(pbd_particle* particles, uint32_t num_particles, pbd_vec2 acceleration, float dt, float damping)
{
    float dt_squared = dt * dt;
    for (uint32_t i = 0; i < num_particles; ++i)
    {
        pbd_particle* p = &particles[i];
        if (p->inv_mass > 0.f)
        {
            pbd_vec2 total_acceleration = pbd_vec2_add(acceleration, pbd_vec2_scale(p->force, p->inv_mass));
            pbd_vec2 velocity_step = pbd_vec2_scale(pbd_vec2_sub(p->position, p->previous_position), 1.f - damping);
            p->previous_position = p->position;
            p->position = pbd_vec2_add(p->position, pbd_vec2_add(velocity_step, pbd_vec2_scale(total_acceleration, dt_squared)));
        }
        p->force = (pbd_vec2) {0.f, 0.f};
    }
}

//-----------------------------------------------------------------------------
void pbd_solve_distance_constraint(const pbd_distance_constraint* c, pbd_particle* particles, uint32_t num_particles)
{
    assert(c->p0 < num_particles && c->p1 < num_particles);

    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];

    if ((p0->inv_mass + p1->inv_mass) > PBD_EPSILON)
    {
        pbd_vec2 delta = pbd_vec2_sub(p0->position, p1->position);
        float delta_length = pbd_vec2_length(delta);

        float diff = 0.f;
        if (delta_length > c->max_distance)
            diff = delta_length - c->max_distance;
        else if (delta_length < c->min_distance)
            diff = delta_length - c->min_distance;

        // delta_length > PBD_EPSILON: if both particles are at the exact same position there is
        // no direction to push along, so we skip the correction (no way to resolve the overlap).
        if (diff != 0.f && delta_length > PBD_EPSILON)
        {
            diff /= (p0->inv_mass + p1->inv_mass);

            delta = pbd_vec2_scale(delta, 1.f / delta_length);

            p0->position = pbd_vec2_add(p0->position, pbd_vec2_scale(delta, -diff * p0->inv_mass * c->stiffness));
            p1->position = pbd_vec2_add(p1->position, pbd_vec2_scale(delta, diff * p1->inv_mass * c->stiffness));
        }
    }
}

//-----------------------------------------------------------------------------
void pbd_solve_angle_constraint(const pbd_angle_constraint* c, pbd_particle* particles, uint32_t num_particles)
{
    assert(c->p0 < num_particles && c->p1 < num_particles && c->p2 < num_particles);

    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    float weight_sum = p0->inv_mass + p2->inv_mass;
    if (weight_sum < PBD_EPSILON)
        return;

    if (c->signed_angle)
    {
        pbd_vec2 v0 = pbd_vec2_sub(p0->position, p1->position);
        pbd_vec2 v2 = pbd_vec2_sub(p2->position, p1->position);

        float len0 = pbd_vec2_normalize(&v0);
        float len2 = pbd_vec2_normalize(&v2);
        if (len0 < PBD_EPSILON || len2 < PBD_EPSILON)
            return;

        float angle = atan2f(pbd_vec2_cross(v0, v2), pbd_vec2_dot(v0, v2));
        float target_angle = angle;
        if (angle < c->min_angle || angle > c->max_angle)
        {
            if (c->unfold)
                target_angle = (angle >= 0.f) ? c->min_angle : c->max_angle;
            else
            {
                // out of range: pick the bound reached by the shortest rotation, so a
                // range straddling the +-pi seam (e.g. [-3, 3]) doesn't swing the long way
                float ccw_to_min = c->min_angle - angle;
                if (ccw_to_min < 0.f)
                    ccw_to_min += 2.f * PBD_VEC2_PI;
                float cw_to_max = angle - c->max_angle;
                if (cw_to_max < 0.f)
                    cw_to_max += 2.f * PBD_VEC2_PI;
                target_angle = (ccw_to_min <= cw_to_max) ? c->min_angle : c->max_angle;
            }
        }
        float delta_angle = target_angle - angle;
        if (delta_angle > PBD_VEC2_PI)
            delta_angle -= 2.f * PBD_VEC2_PI;
        else if (delta_angle < -PBD_VEC2_PI)
            delta_angle += 2.f * PBD_VEC2_PI;
        if (fabsf(delta_angle) < PBD_EPSILON)
            return;

        delta_angle *= c->stiffness;

        // rotating v0 by +a DECREASES the angle from v0 to v2, and rotating v2 by +b increases
        // it, so v0 must be rotated in the opposite direction for the split to add up.
        pbd_vec2 v0r = pbd_vec2_rotate(v0, pbd_vec2_direction(-delta_angle * (p0->inv_mass / weight_sum)));
        pbd_vec2 v2r = pbd_vec2_rotate(v2, pbd_vec2_direction( delta_angle * (p2->inv_mass / weight_sum)));

        p0->position = pbd_vec2_add(p1->position, pbd_vec2_scale(v0r, len0));
        p2->position = pbd_vec2_add(p1->position, pbd_vec2_scale(v2r, len2));
    }
    else    // unsigned angle constraint = dot
    {
        pbd_vec2 ref = pbd_vec2_sub(p1->position, p0->position);
        float len_ref = pbd_vec2_normalize(&ref);
        if (len_ref < PBD_EPSILON)
            return;

        pbd_vec2 cur = pbd_vec2_sub(p2->position, p1->position);
        float len_cur = pbd_vec2_normalize(&cur);
        if (len_cur < PBD_EPSILON)
            return;

        float cos_theta = pbd_float_clamp(pbd_vec2_dot(ref, cur), -1.f, 1.f);
        float angle = acosf(cos_theta);
        float sign  = (pbd_vec2_cross(ref, cur) < 0.f) ? -1.f : 1.f;

        if (angle <= c->max_angle)
            return;

        // the target must be the relaxed angle (lerp toward max_angle), not max_angle *
        // stiffness: with stiffness < 1 that snaps past the max and leaves the joint over-bent
        float target_angle = sign * pbd_float_lerp(angle, c->max_angle, c->stiffness);

        pbd_vec2 to_p2 = pbd_vec2_rotate(ref, pbd_vec2_direction(target_angle * (p2->inv_mass / weight_sum)));
        pbd_vec2 to_p0 = pbd_vec2_rotate(ref, pbd_vec2_direction(-target_angle * (p0->inv_mass / weight_sum)));

        p2->position  = pbd_vec2_add(p1->position, pbd_vec2_scale(to_p2, len_cur));
        p0->position  = pbd_vec2_sub(p1->position, pbd_vec2_scale(to_p0, len_ref));
    }
}

//-----------------------------------------------------------------------------
// stolen from https://iquilezles.org/articles/simpleik/
void pbd_solve_ik_constraint(const pbd_ik_constraint* c, pbd_particle* particles, uint32_t num_particles)
{
    assert(c->p0 < num_particles && c->p1 < num_particles && c->p2 < num_particles);

    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    pbd_vec2 p = pbd_vec2_sub(p2->position, p0->position);

    float h = pbd_vec2_dot(p, p);
    float sq_r0 = pbd_float_square(c->radius0);
    float w = h + sq_r0 - pbd_float_square(c->radius1);
    float s = 4.f * sq_r0 * h - w*w;

    // h (|p0 -> p2|^2) must be > 0: with p0 == p2 and equal radii s is exactly 0, and
    // .5f / h would be NaN
    if (h > PBD_EPSILON && s >= 0.f)
    {
        p1->position = pbd_vec2_add(pbd_vec2_scale(p, w), pbd_vec2_scale(pbd_vec2_skew(p), pbd_float_sign(c->direction) * sqrtf(s)));
        p1->position = pbd_vec2_scale(p1->position, .5f / h);
        p1->position = pbd_vec2_add(p0->position, p1->position);
    }
    else if (h > PBD_EPSILON)
    {
        // unreachable (p2 too far or too close): straighten the limb toward the target,
        // p1 at radius0 from p0 along p0 -> p2
        p1->position = pbd_vec2_add(p0->position, pbd_vec2_scale(p, c->radius0 / sqrtf(h)));
    }
}

//-----------------------------------------------------------------------------
void pbd_rig_solve(const pbd_rig* rig, pbd_particle* particles, uint32_t num_particles, uint32_t iterations)
{
    assert(num_particles == rig->num_particles);

    for (uint32_t i = 0; i < iterations; ++i)
    {
        for (uint32_t d = 0; d < rig->num_distances; ++d)
            pbd_solve_distance_constraint(&rig->distances[d], particles, num_particles);
        for (uint32_t a = 0; a < rig->num_angles; ++a)
            pbd_solve_angle_constraint(&rig->angles[a], particles, num_particles);
        for (uint32_t k = 0; k < rig->num_iks; ++k)
            pbd_solve_ik_constraint(&rig->iks[k], particles, num_particles);
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
// keys[start, end) hold one particle's keys, sorted by time
static pbd_vec2 pbd_clip_sample(const pbd_key* keys, uint32_t start, uint32_t end, float t)
{
    if (t < keys[start].time)
        return keys[start].offset;
    if (t >= keys[end - 1].time)
        return keys[end - 1].offset;

    uint32_t lo = start, hi = end - 1;
    while (hi - lo > 1)
    {
        uint32_t mid = (lo + hi) / 2;
        if (keys[mid].time <= t)
            lo = mid;
        else
            hi = mid;
    }

    float span = keys[hi].time - keys[lo].time;
    // duplicate times: the later key wins
    float alpha = (span > 0.f) ? (t - keys[lo].time) / span : 1.f;
    return pbd_vec2_lerp(keys[lo].offset, keys[hi].offset, alpha);
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_clip_apply(const pbd_clip* clip, pbd_particle* particles, uint32_t num_particles, float t, float dt)
{
    assert(clip->root < num_particles);

    pbd_vec2 root_position = particles[clip->root].position;

    uint32_t i = 0;
    while (i < clip->num_keys)
    {
        uint32_t start = i;
        uint32_t particle = clip->keys[i].particle;
        assert(particle < num_particles && particle != clip->root);
        while (i < clip->num_keys && clip->keys[i].particle == particle)
            ++i;

        pbd_particle* p = &particles[particle];
        p->position = pbd_vec2_add(root_position, pbd_clip_sample(clip->keys, start, i, t));
        p->previous_position = (dt > 0.f)
            ? pbd_vec2_add(root_position, pbd_clip_sample(clip->keys, start, i, t - dt))
            : p->position;
    }
}

//-----------------------------------------------------------------------------
static pbd_penetration pbd_disc_in_box(pbd_vec2 center, float radius, pbd_aabb box)
{
    float depth = center.x - box.min.x + radius;
    pbd_vec2 normal = pbd_vec2_set(-1.f, 0.f);
    pbd_vec2 proj = pbd_vec2_set(box.min.x, center.y);

    float d = box.max.x - center.x + radius;
    if (d < depth)
    {
        depth = d;
        normal = pbd_vec2_set(1.f, 0.f);
        proj = pbd_vec2_set(box.max.x, center.y);
    }

    d = center.y - box.min.y + radius;
    if (d < depth)
    {
        depth = d;
        normal = pbd_vec2_set(0.f, -1.f);
        proj = pbd_vec2_set(center.x, box.min.y);
    }

    d = box.max.y - center.y + radius;
    if (d < depth)
    {
        depth = d;
        normal = pbd_vec2_set(0.f, 1.f);
        proj = pbd_vec2_set(center.x, box.max.y);
    }

    return (pbd_penetration) {.depth = depth, .normal = normal, .point = pbd_vec2_scale(pbd_vec2_add(center, proj), .5f)};
}

//-----------------------------------------------------------------------------
pbd_penetration pbd_disc_vs_aabb(pbd_disc d, pbd_aabb box)
{
    assert(pbd_aabb_is_valid(box) && d.radius >= 0.f);

    pbd_vec2 center = d.center;
    if (pbd_aabb_test_point(&box, center))
        return pbd_disc_in_box(center, d.radius, box);

    pbd_vec2 closest = pbd_vec2_clamp(center, box.min, box.max);
    pbd_vec2 diff = pbd_vec2_sub(center, closest);
    float distance = pbd_vec2_length(diff);
    float depth = d.radius - distance;
    if (depth <= 0.f)
        return (pbd_penetration) {.depth = 0.f};

    return (pbd_penetration) {.depth = depth, .normal = pbd_vec2_scale(diff, 1.f / distance), .point = pbd_vec2_scale(pbd_vec2_add(center, closest), .5f)};
}

//-----------------------------------------------------------------------------
pbd_penetration pbd_capsule_vs_aabb(pbd_capsule c, pbd_aabb box)
{
    assert(pbd_aabb_is_valid(box) && c.radius0 >= 0.f && c.radius1 >= 0.f);

    float solid_min[2] = {pbd_float_min(c.p0.x - c.radius0, c.p1.x - c.radius1),
                          pbd_float_min(c.p0.y - c.radius0, c.p1.y - c.radius1)};
    float solid_max[2] = {pbd_float_max(c.p0.x + c.radius0, c.p1.x + c.radius1),
                          pbd_float_max(c.p0.y + c.radius0, c.p1.y + c.radius1)};
    float box_min[2] = {box.min.x, box.min.y};
    float box_max[2] = {box.max.x, box.max.y};
    const pbd_vec2 axis_normal[2] = {pbd_vec2_set(1.f, 0.f), pbd_vec2_set(0.f, 1.f)};

    pbd_penetration best = (pbd_penetration) {.depth = FLT_MAX};
    for (uint32_t i = 0; i < 2; ++i)
    {
        float to_min_face = solid_max[i] - box_min[i];
        float to_max_face = box_max[i] - solid_min[i];
        // one face is already clear, so there is nothing to push out of
        if (to_min_face <= 0.f || to_max_face <= 0.f)
            return (pbd_penetration) {.depth = 0.f};

        float depth = to_min_face;
        pbd_vec2 normal = pbd_vec2_neg(axis_normal[i]);
        if (to_max_face < depth)
        {
            depth = to_max_face;
            normal = axis_normal[i];
        }
        if (depth < best.depth)
        {
            best.depth = depth;
            best.normal = normal;
        }
    }

    pbd_vec2 middle = pbd_vec2_scale(pbd_vec2_add(c.p0, c.p1), .5f);
    best.point = pbd_vec2_scale(pbd_vec2_add(middle, pbd_vec2_clamp(middle, box.min, box.max)), .5f);
    return best;
}

//-----------------------------------------------------------------------------
static void pbd_closest_segment_segment(pbd_vec2 a0, pbd_vec2 a1, pbd_vec2 b0, pbd_vec2 b1, float* out_t, float* out_s)
{
    pbd_vec2 u = pbd_vec2_sub(a1, a0);
    pbd_vec2 v = pbd_vec2_sub(b1, b0);
    pbd_vec2 w = pbd_vec2_sub(a0, b0);

    float a = pbd_vec2_dot(u, u);
    float b = pbd_vec2_dot(u, v);
    float c = pbd_vec2_dot(u, w);
    float d = pbd_vec2_dot(v, v);
    float e = pbd_vec2_dot(v, w);

    float t = 0.f;
    float s = 0.f;
    if (a > PBD_EPSILON)
    {
        if (d > PBD_EPSILON)
        {
            float denom = a * d - b * b;
            if (denom > PBD_EPSILON)
            {
                t = pbd_float_clamp((b * e - c * d) / denom, 0.f, 1.f);
                s = pbd_float_clamp((b * t + e) / d, 0.f, 1.f);
                if (s == 0.f || s == 1.f)
                    t = pbd_float_clamp((b * s - c) / a, 0.f, 1.f);
            }
            else
            {
                // parallel axes have no interior stationary point
                t = pbd_float_clamp(-c / a, 0.f, 1.f);
                s = pbd_float_clamp((b * t + e) / d, 0.f, 1.f);
            }
        }
        else
        {
            t = pbd_float_clamp(-c / a, 0.f, 1.f);
        }
    }
    else if (d > PBD_EPSILON)
    {
        s = pbd_float_clamp(e / d, 0.f, 1.f);
    }

    *out_t = t;
    *out_s = s;
}

//-----------------------------------------------------------------------------
static pbd_vec2 pbd_degenerate_contact_normal(pbd_capsule a, pbd_capsule b)
{
    // the axes meet at the closest pair, so only walking one axis off the other's end
    // can clear the overlap
    pbd_vec2 normal = pbd_vec2_normalized(pbd_vec2_sub(a.p1, a.p0));
    if (pbd_vec2_sq_length(normal) <= PBD_EPSILON)
        normal = pbd_vec2_normalized(pbd_vec2_sub(b.p1, b.p0));
    if (pbd_vec2_sq_length(normal) <= PBD_EPSILON)
        return pbd_vec2_set(1.f, 0.f);

    // take a's midpoint away from b's midpoint, arbitrary when the midpoints coincide
    pbd_vec2 centres = pbd_vec2_scale(pbd_vec2_sub(pbd_vec2_add(a.p0, a.p1), pbd_vec2_add(b.p0, b.p1)), .5f);
    return (pbd_vec2_dot(normal, centres) < 0.f) ? pbd_vec2_neg(normal) : normal;
}

//-----------------------------------------------------------------------------
pbd_penetration pbd_capsule_vs_capsule(pbd_capsule a, pbd_capsule b)
{
    assert(a.radius0 >= 0.f && a.radius1 >= 0.f && b.radius0 >= 0.f && b.radius1 >= 0.f);

    float t, s;
    pbd_closest_segment_segment(a.p0, a.p1, b.p0, b.p1, &t, &s);

    pbd_vec2 pa = pbd_vec2_lerp(a.p0, a.p1, t);
    pbd_vec2 pb = pbd_vec2_lerp(b.p0, b.p1, s);
    pbd_vec2 diff = pbd_vec2_sub(pa, pb);
    float distance = pbd_vec2_length(diff);

    float depth = pbd_float_lerp(a.radius0, a.radius1, t) + pbd_float_lerp(b.radius0, b.radius1, s) - distance;
    if (depth <= 0.f)
        return (pbd_penetration) {.depth = 0.f};

    pbd_vec2 normal = (distance > PBD_EPSILON) ? pbd_vec2_scale(diff, 1.f / distance) : pbd_degenerate_contact_normal(a, b);
    return (pbd_penetration) {.depth = depth, .normal = normal, .point = pbd_vec2_scale(pbd_vec2_add(pa, pb), .5f)};
}

#endif // PBD_IMPLEMENTATION

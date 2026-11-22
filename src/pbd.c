#include "pbd.h"
#include <assert.h>


#define PBD_EPSILON (1e-6f)

//-----------------------------------------------------------------------------------------------------------------------------
void solve_distance_constraint(const distance_constraint* c, pbd_particle* particles, uint32_t num_particles)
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

//-----------------------------------------------------------------------------------------------------------------------------
void solve_angle_constraint(const angle_constraint* c, pbd_particle* particles, uint32_t num_particles)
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

        float cos_theta = float_clamp(pbd_vec2_dot(ref, cur), -1.f, 1.f);
        float angle = acosf(cos_theta);
        float sign  = (pbd_vec2_cross(ref, cur) < 0.f) ? -1.f : 1.f;

        // note: c->min_angle is intentionally not enforced in the unsigned variant.
        if (angle <= c->max_angle)
            return;

        // the new turn angle is |target_angle|, independent of the current one, so the target
        // must be the relaxed angle (lerp toward max_angle), not max_angle * stiffness,
        // otherwise stiffness < 1 would snap past the max and the joint would stay over-bent.
        float target_angle = sign * float_lerp(angle, c->max_angle, c->stiffness);

        pbd_vec2 to_p2 = pbd_vec2_rotate(ref, pbd_vec2_direction(target_angle * (p2->inv_mass / weight_sum)));
        pbd_vec2 to_p0 = pbd_vec2_rotate(ref, pbd_vec2_direction(-target_angle * (p0->inv_mass / weight_sum)));

        p2->position  = pbd_vec2_add(p1->position, pbd_vec2_scale(to_p2, len_cur));
        p0->position  = pbd_vec2_sub(p1->position, pbd_vec2_scale(to_p0, len_ref));
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
// stolen from https://iquilezles.org/articles/simpleik/
void solve_ik_constraint(const ik_constraint* c, pbd_particle* particles, uint32_t num_particles)
{
    assert(c->p0 < num_particles && c->p1 < num_particles && c->p2 < num_particles);

    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    pbd_vec2 p = pbd_vec2_sub(p2->position, p0->position);

    float h = pbd_vec2_dot(p, p);
    float sq_r0 = float_square(c->radius0);
    float w = h + sq_r0 - float_square(c->radius1);
    float s = 4.f * sq_r0 * h - w*w;

    // hard constraint: p1 is placed directly, inv_mass is ignored (the limb relies on this,
    // p0/p2 being the only pinned particles and p1 the only free one).
    // h must be > 0: with p0 == p2 and equal radii s is exactly 0, and .5f / h would be NaN.
    if (h > PBD_EPSILON && s >= 0.f)
    {
        p1->position = pbd_vec2_add(pbd_vec2_scale(p, w), pbd_vec2_scale(pbd_vec2_skew(p), float_sign(c->direction) * sqrtf(s)));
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

//-----------------------------------------------------------------------------------------------------------------------------
void solve_elbow_constraint(const elbow_constraint* c, pbd_particle* particles, uint32_t num_particles)
{
    assert(c->p0 < num_particles && c->p1 < num_particles && c->p2 < num_particles);

    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    float weight_sum = p0->inv_mass + p2->inv_mass;
    if (weight_sum < PBD_EPSILON)
        return;

    pbd_vec2 a = pbd_vec2_sub(p0->position, p1->position);
    pbd_vec2 b = pbd_vec2_sub(p2->position, p1->position);

    float la = pbd_vec2_normalize(&a);
    float lb = pbd_vec2_normalize(&b);
    if (la < PBD_EPSILON || lb < PBD_EPSILON)
        return;

    float dot = float_clamp(pbd_vec2_dot(a, b), -1.f, 1.f);
    float cross = pbd_vec2_cross(a, b);

    float corr = 0.f;

    // hard constraint of elbow
    if (cross * c->rest_winding < 0.f)
    {
        // folded to the wrong side: straighten (arms anti-parallel) instead of
        // collapsing them onto the same ray (theta = 0)
        float theta = atan2f(cross, dot);   // (-pi, pi)
        corr = -c->rest_winding * PBD_VEC2_PI - theta;
    }
    else
    {
        // min angle
        float cos_min = cosf(c->min_angle);
        if (dot > cos_min)
        {
            float theta = atan2f(cross, dot);   // signed
            float target = c->rest_winding * c->min_angle;
            corr = target - theta;
        }
        else
            return; // no correction needed
    }

    corr *= c->stiffness;

    // rotating a by +a DECREASES the angle from a to b, and rotating b by +b increases it,
    // so a must be rotated in the opposite direction of b for the split to add up.
    float a0 = -corr * (p0->inv_mass / weight_sum);
    float a2 =  corr * (p2->inv_mass / weight_sum);

    pbd_vec2 to_p0 = pbd_vec2_rotate(a, pbd_vec2_direction(a0));
    pbd_vec2 to_p2 = pbd_vec2_rotate(b, pbd_vec2_direction(a2));

    p0->position = pbd_vec2_add(p1->position, pbd_vec2_scale(to_p0, la));
    p2->position = pbd_vec2_add(p1->position, pbd_vec2_scale(to_p2, lb));
}

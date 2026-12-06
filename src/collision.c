#include "collision.h"
#include <assert.h>
#include <float.h>


#define COLLISION_EPSILON (1e-6f)

//-----------------------------------------------------------------------------------------------------------------------------
static pbd_penetration pbd_disc_in_box(vec2 center, float radius, aabb box)
{
    float depth = center.x - box.min.x + radius;
    vec2 normal = vec2_set(-1.f, 0.f);
    vec2 proj = vec2_set(box.min.x, center.y);

    float d = box.max.x - center.x + radius;
    if (d < depth)
    {
        depth = d;
        normal = vec2_set(1.f, 0.f);
        proj = vec2_set(box.max.x, center.y);
    }

    d = center.y - box.min.y + radius;
    if (d < depth)
    {
        depth = d;
        normal = vec2_set(0.f, -1.f);
        proj = vec2_set(center.x, box.min.y);
    }

    d = box.max.y - center.y + radius;
    if (d < depth)
    {
        depth = d;
        normal = vec2_set(0.f, 1.f);
        proj = vec2_set(center.x, box.max.y);
    }

    return (pbd_penetration) {.depth = depth, .normal = normal, .point = vec2_scale(vec2_add(center, proj), .5f)};
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_penetration pbd_disc_vs_aabb(pbd_disc d, aabb box)
{
    assert(aabb_is_valid(box) && d.radius >= 0.f);

    vec2 center = d.center;
    if (aabb_test_point(&box, center))
        return pbd_disc_in_box(center, d.radius, box);

    vec2 closest = vec2_clamp(center, box.min, box.max);
    vec2 diff = vec2_sub(center, closest);
    float distance = vec2_length(diff);
    float depth = d.radius - distance;
    if (depth <= 0.f)
        return (pbd_penetration) {.depth = 0.f};

    return (pbd_penetration) {.depth = depth, .normal = vec2_scale(diff, 1.f / distance), .point = vec2_scale(vec2_add(center, closest), .5f)};
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_penetration pbd_capsule_vs_aabb(pbd_capsule c, aabb box)
{
    assert(aabb_is_valid(box) && c.radius0 >= 0.f && c.radius1 >= 0.f);

    float solid_min[2] = {float_min(c.p0.x - c.radius0, c.p1.x - c.radius1),
                          float_min(c.p0.y - c.radius0, c.p1.y - c.radius1)};
    float solid_max[2] = {float_max(c.p0.x + c.radius0, c.p1.x + c.radius1),
                          float_max(c.p0.y + c.radius0, c.p1.y + c.radius1)};
    float box_min[2] = {box.min.x, box.min.y};
    float box_max[2] = {box.max.x, box.max.y};
    const vec2 axis_normal[2] = {vec2_set(1.f, 0.f), vec2_set(0.f, 1.f)};

    pbd_penetration best = (pbd_penetration) {.depth = FLT_MAX};
    for (uint32_t i = 0; i < 2; ++i)
    {
        float to_min_face = solid_max[i] - box_min[i];
        float to_max_face = box_max[i] - solid_min[i];
        // one face is already clear, so there is nothing to push out of
        if (to_min_face <= 0.f || to_max_face <= 0.f)
            return (pbd_penetration) {.depth = 0.f};

        float depth = to_min_face;
        vec2 normal = vec2_neg(axis_normal[i]);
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

    vec2 middle = vec2_scale(vec2_add(c.p0, c.p1), .5f);
    best.point = vec2_scale(vec2_add(middle, vec2_clamp(middle, box.min, box.max)), .5f);
    return best;
}

//-----------------------------------------------------------------------------------------------------------------------------
static void pbd_closest_segment_segment(vec2 a0, vec2 a1, vec2 b0, vec2 b1, float* out_t, float* out_s)
{
    vec2 u = vec2_sub(a1, a0);
    vec2 v = vec2_sub(b1, b0);
    vec2 w = vec2_sub(a0, b0);

    float a = vec2_dot(u, u);
    float b = vec2_dot(u, v);
    float c = vec2_dot(u, w);
    float d = vec2_dot(v, v);
    float e = vec2_dot(v, w);

    float t = 0.f;
    float s = 0.f;
    if (a > COLLISION_EPSILON)
    {
        if (d > COLLISION_EPSILON)
        {
            float denom = a * d - b * b;
            if (denom > COLLISION_EPSILON)
            {
                t = float_clamp((b * e - c * d) / denom, 0.f, 1.f);
                s = float_clamp((b * t + e) / d, 0.f, 1.f);
                if (s == 0.f || s == 1.f)
                    t = float_clamp((b * s - c) / a, 0.f, 1.f);
            }
            else
            {
                // parallel axes have no interior stationary point
                t = float_clamp(-c / a, 0.f, 1.f);
                s = float_clamp((b * t + e) / d, 0.f, 1.f);
            }
        }
        else
        {
            t = float_clamp(-c / a, 0.f, 1.f);
        }
    }
    else if (d > COLLISION_EPSILON)
    {
        s = float_clamp(e / d, 0.f, 1.f);
    }

    *out_t = t;
    *out_s = s;
}

//-----------------------------------------------------------------------------------------------------------------------------
static vec2 pbd_degenerate_contact_normal(pbd_capsule a, pbd_capsule b)
{
    // the axes meet at the closest pair, so only walking one axis off the other's end
    // can clear the overlap
    vec2 normal = vec2_normalized(vec2_sub(a.p1, a.p0));
    if (vec2_sq_length(normal) <= COLLISION_EPSILON)
        normal = vec2_normalized(vec2_sub(b.p1, b.p0));
    if (vec2_sq_length(normal) <= COLLISION_EPSILON)
        return vec2_set(1.f, 0.f);

    // take a's midpoint away from b's midpoint, arbitrary when the midpoints coincide
    vec2 centres = vec2_scale(vec2_sub(vec2_add(a.p0, a.p1), vec2_add(b.p0, b.p1)), .5f);
    return (vec2_dot(normal, centres) < 0.f) ? vec2_neg(normal) : normal;
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_penetration pbd_capsule_vs_capsule(pbd_capsule a, pbd_capsule b)
{
    assert(a.radius0 >= 0.f && a.radius1 >= 0.f && b.radius0 >= 0.f && b.radius1 >= 0.f);

    float t, s;
    pbd_closest_segment_segment(a.p0, a.p1, b.p0, b.p1, &t, &s);

    vec2 pa = vec2_lerp(a.p0, a.p1, t);
    vec2 pb = vec2_lerp(b.p0, b.p1, s);
    vec2 diff = vec2_sub(pa, pb);
    float distance = vec2_length(diff);

    float depth = float_lerp(a.radius0, a.radius1, t) + float_lerp(b.radius0, b.radius1, s) - distance;
    if (depth <= 0.f)
        return (pbd_penetration) {.depth = 0.f};

    vec2 normal = (distance > COLLISION_EPSILON) ? vec2_scale(diff, 1.f / distance) : pbd_degenerate_contact_normal(a, b);
    return (pbd_penetration) {.depth = depth, .normal = normal, .point = vec2_scale(vec2_add(pa, pb), .5f)};
}

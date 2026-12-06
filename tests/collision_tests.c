#include "greatest.h"
#include "collision.h"
#include <math.h>

static pbd_disc disc_at(float x, float y, float radius)
{
    return (pbd_disc) {.center = vec2_set(x, y), .radius = radius};
}

static pbd_capsule capsule_from(float x0, float y0, float radius0, float x1, float y1, float radius1)
{
    return (pbd_capsule) {.p0 = vec2_set(x0, y0), .radius0 = radius0, .p1 = vec2_set(x1, y1), .radius1 = radius1};
}

static aabb box_range(float x0, float y0, float x1, float y1)
{
    return (aabb) {.min = vec2_set(x0, y0), .max = vec2_set(x1, y1)};
}

// applying normal * depth once must leave the capsule clear of the box
static float capsule_residual_against_box(pbd_capsule c, aabb box)
{
    pbd_penetration hit = pbd_capsule_vs_aabb(c, box);
    c.p0 = vec2_add(c.p0, vec2_scale(hit.normal, hit.depth));
    c.p1 = vec2_add(c.p1, vec2_scale(hit.normal, hit.depth));
    return pbd_capsule_vs_aabb(c, box).depth;
}

// the position solver re-queries every pass, so crossing axes only have to clear over passes
static float capsule_residual_against_capsule(pbd_capsule a, pbd_capsule b, uint32_t max_passes)
{
    for (uint32_t pass = 0; pass < max_passes; ++pass)
    {
        pbd_penetration hit = pbd_capsule_vs_capsule(a, b);
        if (hit.depth <= 0.f)
            return 0.f;
        vec2 push = vec2_scale(hit.normal, hit.depth);
        a.p0 = vec2_add(a.p0, push);
        a.p1 = vec2_add(a.p1, push);
    }
    return pbd_capsule_vs_capsule(a, b).depth;
}

//-----------------------------------------------------------------------------
// disc vs aabb

TEST disc_separated_reports_zero_depth(void)
{
    pbd_penetration p = pbd_disc_vs_aabb(disc_at(10.f, 10.f, 1.f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERT(p.depth == 0.f);
    PASS();
}

TEST disc_hit_on_face_reports_depth_and_normal(void)
{
    pbd_penetration p = pbd_disc_vs_aabb(disc_at(4.5f, 1.f, 1.f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERTm("depth is the face overlap", float_similar(p.depth, 0.5f, 1e-6f));
    ASSERTm("normal points out of the face", vec2_similar(p.normal, vec2_set(1.f, 0.f), 1e-6f));
    PASS();
}

TEST disc_hit_on_corner_pushes_along_diagonal(void)
{
    pbd_penetration p = pbd_disc_vs_aabb(disc_at(5.f, 3.f, 2.f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERTm("depth = radius - distance to corner", float_similar(p.depth, 2.f - sqrtf(2.f), 1e-6f));
    ASSERTm("normal along the corner diagonal", vec2_similar(p.normal, vec2_set(0.70710678f, 0.70710678f), 1e-6f));
    PASS();
}

TEST disc_center_inside_pushes_through_nearest_face(void)
{
    pbd_penetration p = pbd_disc_vs_aabb(disc_at(5.f, 1.f, 1.f), box_range(0.f, 0.f, 10.f, 4.f));
    ASSERTm("depth = face distance + radius", float_similar(p.depth, 2.f, 1e-6f));
    ASSERTm("normal along the nearest face", vec2_similar(p.normal, vec2_set(0.f, -1.f), 1e-6f));
    PASS();
}

TEST disc_center_on_face_pushes_out_through_it(void)
{
    pbd_penetration p = pbd_disc_vs_aabb(disc_at(0.f, 1.f, 1.f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERTm("depth = radius", float_similar(p.depth, 1.f, 1e-6f));
    ASSERTm("normal out of the face", vec2_similar(p.normal, vec2_set(-1.f, 0.f), 1e-6f));
    PASS();
}

//-----------------------------------------------------------------------------
// capsule vs aabb: minimum translation along a box face normal, always separating

TEST capsule_separated_reports_zero_depth(void)
{
    pbd_penetration p = pbd_capsule_vs_aabb(capsule_from(8.f, 0.f, 1.f, 12.f, 0.f, 1.f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERT(p.depth == 0.f);
    PASS();
}

TEST capsule_crossing_the_floor_resolves_to_the_cheapest_face(void)
{
    // limb from 0.25 below the floor to 3 above it: the cheapest way clear is up over the
    // 2-unit floor, not back down through it
    pbd_penetration p = pbd_capsule_vs_aabb(capsule_from(2.f, 0.25f, 0.5f, 2.f, 5.f, 0.5f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERTm("depth is the push over the floor", float_similar(p.depth, 2.25f, 1e-6f));
    ASSERTm("normal out of the top face", vec2_similar(p.normal, vec2_set(0.f, 1.f), 1e-6f));
    ASSERTm("one push separates them", capsule_residual_against_box(
        capsule_from(2.f, 0.25f, 0.5f, 2.f, 5.f, 0.5f), box_range(0.f, 0.f, 4.f, 2.f)) < 1e-5f);
    PASS();
}

TEST uneven_capsule_buried_fat_end_reports_the_cheap_face(void)
{
    // fat end (r=2) on the bottom face, thin end (r=0.5) 6 up: pushing down would have to
    // drag the whole limb through the box, so the cheap face wins
    pbd_penetration p = pbd_capsule_vs_aabb(capsule_from(2.f, 0.f, 2.f, 2.f, 6.f, 0.5f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERTm("depth is the least push clear of the box", float_similar(p.depth, 4.f, 1e-6f));
    ASSERTm("one push separates them", capsule_residual_against_box(
        capsule_from(2.f, 0.f, 2.f, 2.f, 6.f, 0.5f), box_range(0.f, 0.f, 4.f, 2.f)) < 1e-5f);
    PASS();
}

TEST capsule_at_box_corner_resolves_along_a_face(void)
{
    pbd_penetration p = pbd_capsule_vs_aabb(capsule_from(5.f, 2.5f, 1.f, 4.5f, 2.5f, 1.f), box_range(0.f, 0.f, 4.f, 2.f));
    ASSERTm("depth is the least face push", float_similar(p.depth, 0.5f, 1e-6f));
    ASSERTm("normal along a face, not the corner diagonal", vec2_similar(p.normal, vec2_set(1.f, 0.f), 1e-6f));
    ASSERTm("point is the axis midpoint against the box", vec2_similar(p.point, vec2_set(4.375f, 2.25f), 1e-6f));
    ASSERTm("one push separates them", capsule_residual_against_box(
        capsule_from(5.f, 2.5f, 1.f, 4.5f, 2.5f, 1.f), box_range(0.f, 0.f, 4.f, 2.f)) < 1e-5f);
    PASS();
}

TEST capsule_across_the_room_pushes_out_the_short_axis(void)
{
    // the axis runs right through the 10x10 box: the old deepest-disc sample saw only the
    // boundary crossing (depth 2); the box centre is 7 deep, which is what clears the limb
    pbd_penetration p = pbd_capsule_vs_aabb(capsule_from(-5.f, 5.f, 2.f, 15.f, 5.f, 2.f), box_range(0.f, 0.f, 10.f, 10.f));
    ASSERTm("depth is the push out of the short axis", float_similar(p.depth, 7.f, 1e-6f));
    ASSERTm("normal along y", vec2_similar(p.normal, vec2_set(0.f, -1.f), 1e-6f));
    ASSERTm("one push separates them", capsule_residual_against_box(
        capsule_from(-5.f, 5.f, 2.f, 15.f, 5.f, 2.f), box_range(0.f, 0.f, 10.f, 10.f)) < 1e-5f);
    PASS();
}

TEST capsule_crossing_a_thin_wall_clears_the_wall(void)
{
    // a near-segment limb shot through a 2-wide wall: depth used to be the limb's own
    // radius, so the solver never pushed it out at all
    pbd_capsule limb = capsule_from(-5.f, 5.f, 0.01f, 15.f, 5.f, 0.01f);
    pbd_penetration p = pbd_capsule_vs_aabb(limb, box_range(4.f, 0.f, 6.f, 10.f));
    ASSERTm("depth is the push out of the wall", float_similar(p.depth, 5.01f, 1e-5f));
    ASSERTm("normal along y", vec2_similar(p.normal, vec2_set(0.f, -1.f), 1e-5f));
    ASSERTm("one push separates them", capsule_residual_against_box(limb, box_range(4.f, 0.f, 6.f, 10.f)) < 1e-5f);
    PASS();
}

//-----------------------------------------------------------------------------
// capsule vs capsule

TEST capsules_separated_report_zero_depth(void)
{
    pbd_penetration p = pbd_capsule_vs_capsule(capsule_from(0.f, 0.f, 1.f, 2.f, 0.f, 1.f),
                                              capsule_from(10.f, 0.f, 1.f, 12.f, 0.f, 1.f));
    ASSERT(p.depth == 0.f);
    PASS();
}

TEST capsules_head_on_push_apart(void)
{
    pbd_penetration p = pbd_capsule_vs_capsule(capsule_from(0.f, 0.f, 1.f, 4.f, 0.f, 1.f),
                                              capsule_from(9.f, 0.f, 1.f, 5.f, 0.f, 1.f));
    ASSERTm("depth = r0 + r1 - gap", float_similar(p.depth, 1.f, 1e-6f));
    ASSERTm("normal pushes a out of b", vec2_similar(p.normal, vec2_set(-1.f, 0.f), 1e-6f));
    ASSERTm("contact point between the endpoints", vec2_similar(p.point, vec2_set(4.5f, 0.f), 1e-6f));
    PASS();
}

TEST crossing_capsules_report_full_overlap(void)
{
    // the axes cross, so the closest pair coincides: the push walks a along its own axis
    pbd_penetration p = pbd_capsule_vs_capsule(capsule_from(-5.f, 0.f, 1.f, 5.f, 0.f, 1.f),
                                              capsule_from(0.f, -5.f, 1.f, 0.f, 5.f, 1.f));
    ASSERTm("depth = sum of radii", float_similar(p.depth, 2.f, 1e-6f));
    ASSERTm("push along a's axis, away from b", vec2_similar(p.normal, vec2_set(1.f, 0.f), 1e-6f));
    ASSERTm("a few solver passes clear the crossing",
            capsule_residual_against_capsule(capsule_from(-5.f, 0.f, 1.f, 5.f, 0.f, 1.f),
                                             capsule_from(0.f, -5.f, 1.f, 0.f, 5.f, 1.f), 8) == 0.f);
    PASS();
}

TEST uneven_capsules_use_local_radii_at_closest_pair(void)
{
    pbd_penetration p = pbd_capsule_vs_capsule(capsule_from(0.f, 0.f, 1.f, 4.f, 0.f, 3.f),
                                              capsule_from(8.f, 0.f, 2.f, 12.f, 0.f, 2.f));
    ASSERTm("depth = r_a(t) + r_b(s) - gap", float_similar(p.depth, 1.f, 1e-6f));
    ASSERTm("normal pushes a out of b", vec2_similar(p.normal, vec2_set(-1.f, 0.f), 1e-6f));
    PASS();
}

TEST capsule_closest_pair_at_endpoint_and_interior(void)
{
    // b's endpoint (2, 1.5) is closest to a's interior point (2, 0)
    pbd_penetration p = pbd_capsule_vs_capsule(capsule_from(0.f, 0.f, 1.f, 10.f, 0.f, 1.f),
                                              capsule_from(2.f, 10.f, 1.f, 2.f, 1.5f, 1.f));
    ASSERTm("depth from the true closest pair", float_similar(p.depth, 0.5f, 1e-6f));
    ASSERTm("normal vertical", vec2_similar(p.normal, vec2_set(0.f, -1.f), 1e-6f));
    PASS();
}

TEST point_capsule_behaves_like_disc(void)
{
    pbd_penetration p = pbd_capsule_vs_capsule(capsule_from(0.f, 0.f, 1.f, 0.f, 0.f, 1.f),
                                              capsule_from(1.5f, 0.f, 1.f, 1.5f, 0.f, 1.f));
    ASSERTm("disc vs disc depth", float_similar(p.depth, 0.5f, 1e-6f));
    ASSERTm("normal along the line of centers", vec2_similar(p.normal, vec2_set(-1.f, 0.f), 1e-6f));
    PASS();
}

//-----------------------------------------------------------------------------
// aabb builders around swept shapes (the bounds the collision queries work in)

TEST aabb_from_capsule_wraps_both_endpoint_discs(void)
{
    // vertical axis (3,3) -> (3,-4), radius 2: the ends are extended by the radius, so
    // the box runs from y = -4 - 2 to y = 3 + 2
    aabb b = aabb_from_capsule(vec2_set(3.f, 3.f), vec2_set(3.f, -4.f), 2.f);
    ASSERTm("min = p0 + radius past the far end", vec2_similar(b.min, vec2_set(1.f, -6.f), 1e-6f));
    ASSERTm("max covers both discs", vec2_similar(b.max, vec2_set(5.f, 5.f), 1e-6f));
    PASS();
}

TEST aabb_from_obb_stops_at_the_ends(void)
{
    // no border: half the width above and below, the ends are not extended
    aabb b = aabb_from_obb(vec2_set(0.f, 0.f), vec2_set(10.f, 0.f), 4.f);
    ASSERTm("min", vec2_similar(b.min, vec2_set(0.f, -2.f), 1e-6f));
    ASSERTm("max", vec2_similar(b.max, vec2_set(10.f, 2.f), 1e-6f));
    PASS();
}

TEST aabb_from_rounded_obb_extends_the_ends_by_the_border(void)
{
    aabb b = aabb_from_rounded_obb(vec2_set(0.f, 0.f), vec2_set(10.f, 0.f), 4.f, 1.5f);
    ASSERTm("half width + border, ends pushed out by border", vec2_similar(b.min, vec2_set(-1.5f, -3.5f), 1e-6f));
    ASSERTm("far end likewise", vec2_similar(b.max, vec2_set(11.5f, 3.5f), 1e-6f));
    PASS();
}

SUITE(collision_suite)
{
    RUN_TEST(disc_separated_reports_zero_depth);
    RUN_TEST(disc_hit_on_face_reports_depth_and_normal);
    RUN_TEST(disc_hit_on_corner_pushes_along_diagonal);
    RUN_TEST(disc_center_inside_pushes_through_nearest_face);
    RUN_TEST(disc_center_on_face_pushes_out_through_it);
    RUN_TEST(capsule_separated_reports_zero_depth);
    RUN_TEST(capsule_crossing_the_floor_resolves_to_the_cheapest_face);
    RUN_TEST(uneven_capsule_buried_fat_end_reports_the_cheap_face);
    RUN_TEST(capsule_at_box_corner_resolves_along_a_face);
    RUN_TEST(capsule_across_the_room_pushes_out_the_short_axis);
    RUN_TEST(capsule_crossing_a_thin_wall_clears_the_wall);
    RUN_TEST(capsules_separated_report_zero_depth);
    RUN_TEST(capsules_head_on_push_apart);
    RUN_TEST(crossing_capsules_report_full_overlap);
    RUN_TEST(uneven_capsules_use_local_radii_at_closest_pair);
    RUN_TEST(capsule_closest_pair_at_endpoint_and_interior);
    RUN_TEST(point_capsule_behaves_like_disc);
    RUN_TEST(aabb_from_capsule_wraps_both_endpoint_discs);
    RUN_TEST(aabb_from_obb_stops_at_the_ends);
    RUN_TEST(aabb_from_rounded_obb_extends_the_ends_by_the_border);
}

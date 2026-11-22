#include "greatest.h"
#include "pbd.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static pbd_vec2 vset(float x, float y) { return (pbd_vec2){x, y}; }
static float vdist(pbd_vec2 a, pbd_vec2 b) { return hypotf(b.x - a.x, b.y - a.y); }
static bool vsimilar(pbd_vec2 a, pbd_vec2 b, float eps) { return fabsf(a.x - b.x) < eps && fabsf(a.y - b.y) < eps; }

static pbd_particle part(pbd_vec2 pos, float inv_mass) { return (pbd_particle){.position = pos, .inv_mass = inv_mass}; }

// signed angle from (p1 -> p0) to (p1 -> p2), in (-pi, pi)
static float pivot_angle(pbd_vec2 p0, pbd_vec2 p1, pbd_vec2 p2)
{
    pbd_vec2 v0 = pbd_vec2_sub(p0, p1);
    pbd_vec2 v2 = pbd_vec2_sub(p2, p1);
    return atan2f(pbd_vec2_cross(v0, v2), pbd_vec2_dot(v0, v2));
}

// unsigned turn angle of the chain p0 - p1 - p2, in [0, pi]
static float chain_turn_angle(pbd_vec2 p0, pbd_vec2 p1, pbd_vec2 p2)
{
    pbd_vec2 ref = pbd_vec2_normalized(pbd_vec2_sub(p1, p0));
    pbd_vec2 cur = pbd_vec2_normalized(pbd_vec2_sub(p2, p1));
    return acosf(float_clamp(pbd_vec2_dot(ref, cur), -1.f, 1.f));
}

//-----------------------------------------------------------------------------
// distance

TEST distance_pulls_stretched_pair_together(void)
{
    pbd_particle parts[2] = {part(vset(0.f, 0.f), 1.f), part(vset(20.f, 0.f), 1.f)};
    distance_constraint c = {.p0 = 0, .p1 = 1, .min_distance = 10.f, .max_distance = 10.f, .stiffness = 1.f};

    solve_distance_constraint(&c, parts, 2);

    ASSERTm("each particle moved halfway", vsimilar(parts[0].position, vset(5.f, 0.f), 1e-6f) &&
                                           vsimilar(parts[1].position, vset(15.f, 0.f), 1e-6f));
    PASS();
}

TEST distance_pushes_compressed_pair_apart(void)
{
    pbd_particle parts[2] = {part(vset(0.f, 0.f), 1.f), part(vset(5.f, 0.f), 1.f)};
    distance_constraint c = {.p0 = 0, .p1 = 1, .min_distance = 10.f, .max_distance = 10.f, .stiffness = 1.f};

    solve_distance_constraint(&c, parts, 2);

    ASSERTm("pushed apart to the min distance", vsimilar(parts[0].position, vset(-2.5f, 0.f), 1e-6f) &&
                                                vsimilar(parts[1].position, vset(7.5f, 0.f), 1e-6f));
    PASS();
}

TEST distance_ignores_pinned_particle(void)
{
    pbd_particle parts[2] = {part(vset(0.f, 0.f), 0.f), part(vset(20.f, 0.f), 1.f)};
    distance_constraint c = {.p0 = 0, .p1 = 1, .min_distance = 10.f, .max_distance = 10.f, .stiffness = 1.f};

    solve_distance_constraint(&c, parts, 2);

    ASSERTm("pinned particle stays put", vsimilar(parts[0].position, vset(0.f, 0.f), 1e-6f));
    ASSERTm("free particle takes the full correction", vsimilar(parts[1].position, vset(10.f, 0.f), 1e-6f));
    PASS();
}

TEST distance_noop_within_range(void)
{
    pbd_particle parts[2] = {part(vset(0.f, 0.f), 1.f), part(vset(8.f, 0.f), 1.f)};
    distance_constraint c = {.p0 = 0, .p1 = 1, .min_distance = 5.f, .max_distance = 10.f, .stiffness = 1.f};

    solve_distance_constraint(&c, parts, 2);

    ASSERTm("position unchanged", vsimilar(parts[0].position, vset(0.f, 0.f), 1e-6f) &&
                                  vsimilar(parts[1].position, vset(8.f, 0.f), 1e-6f));
    PASS();
}

TEST distance_soft_stiffness_partial_correction(void)
{
    pbd_particle parts[2] = {part(vset(0.f, 0.f), 1.f), part(vset(20.f, 0.f), 1.f)};
    distance_constraint c = {.p0 = 0, .p1 = 1, .min_distance = 10.f, .max_distance = 10.f, .stiffness = 0.5f};

    solve_distance_constraint(&c, parts, 2);

    ASSERTm("half of the full correction applied", vsimilar(parts[0].position, vset(2.5f, 0.f), 1e-6f) &&
                                                   vsimilar(parts[1].position, vset(17.5f, 0.f), 1e-6f));
    PASS();
}

//-----------------------------------------------------------------------------
// angle

TEST angle_signed_clamps_to_range(void)
{
    // pivot at origin; v0 along +x (0 rad), v2 at +90 deg, so the angle from v0 to v2 is +pi/2
    pbd_particle parts[3] = {part(vset(1.f, 0.f), 1.f), part(vset(0.f, 0.f), 1.f), part(vset(0.f, 1.f), 1.f)};
    angle_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .min_angle = 0.f, .max_angle = PBD_VEC2_PI_2 / 2.f,
                          .stiffness = 1.f, .signed_angle = true};

    solve_angle_constraint(&c, parts, 3);

    float final_angle = pivot_angle(parts[0].position, parts[1].position, parts[2].position);
    ASSERTm("angle relaxed to the max bound", fabsf(final_angle - PBD_VEC2_PI_2 / 2.f) < 1e-6f);
    PASS();
}

TEST angle_signed_range_straddling_pi_seam_takes_short_way(void)
{
    // v0 along +x, v2 at +3.0 rad (just below +pi). The range [-3, -2.9] sits just below
    // -pi, the same physical sector as +3 rad: the correction must cross the +-pi seam the
    // short way (~0.28 rad), not swing the long way through 0
    pbd_particle parts[3] = {part(vset(1.f, 0.f), 1.f),
                             part(vset(0.f, 0.f), 1.f),
                             part(vset(cosf(3.f), sinf(3.f)), 1.f)};
    angle_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .min_angle = -3.f, .max_angle = -2.9f,
                          .stiffness = 1.f, .signed_angle = true};

    solve_angle_constraint(&c, parts, 3);

    float final_angle = pivot_angle(parts[0].position, parts[1].position, parts[2].position);
    ASSERTm("lands on the min bound across the seam", fabsf(final_angle + 3.f) < 1e-4f);
    PASS();
}

TEST angle_unsigned_relaxes_to_max(void)
{
    // chain p0 - p1 - p2 bent to a 2.0 rad turn at p1; the unsigned variant relaxes
    // it toward max_angle (min_angle is not enforced in this variant)
    pbd_particle parts[3] = {part(vset(2.f, 0.f), 1.f),
                             part(vset(0.f, 0.f), 1.f),
                             part(vset(cosf(PBD_VEC2_PI - 2.f), sinf(PBD_VEC2_PI - 2.f)), 1.f)};
    angle_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .min_angle = 0.f, .max_angle = 0.5f,
                          .stiffness = 1.f, .signed_angle = false};

    solve_angle_constraint(&c, parts, 3);

    ASSERTm("turn angle relaxed to max_angle",
            fabsf(chain_turn_angle(parts[0].position, parts[1].position, parts[2].position) - 0.5f) < 1e-4f);
    PASS();
}

//-----------------------------------------------------------------------------
// elbow

TEST elbow_straightens_wrong_winding(void)
{
    // pivot p1 at origin; arms nearly on the same ray but folded to the side opposite to
    // rest_winding (+1 wants a counter-clockwise fold): the constraint must straighten the
    // arms (anti-parallel), not collapse them onto one ray
    pbd_particle parts[3] = {part(vset(1.f, 0.f), 1.f), part(vset(0.f, 0.f), 1.f), part(vset(1.f, -0.1f), 1.f)};
    elbow_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .rest_winding = 1.f, .min_angle = 0.5f, .stiffness = 1.f};

    solve_elbow_constraint(&c, parts, 3);

    pbd_vec2 a = pbd_vec2_sub(parts[0].position, parts[1].position);
    pbd_vec2 b = pbd_vec2_sub(parts[2].position, parts[1].position);
    ASSERTm("arms anti-parallel after straightening", pbd_vec2_dot(a, b) < -0.9f);
    PASS();
}

TEST elbow_corrects_min_angle_on_right_side(void)
{
    // folded on the correct side but tighter than min_angle
    pbd_particle parts[3] = {part(vset(1.f, 0.f), 1.f), part(vset(0.f, 0.f), 1.f),
                             part(vset(cosf(0.1f), sinf(0.1f)), 1.f)};
    elbow_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .rest_winding = 1.f, .min_angle = 0.5f, .stiffness = 1.f};

    solve_elbow_constraint(&c, parts, 3);

    float final_angle = pivot_angle(parts[0].position, parts[1].position, parts[2].position);
    ASSERTm("angle opened to min_angle", fabsf(final_angle - 0.5f) < 1e-4f);
    PASS();
}

//-----------------------------------------------------------------------------
// ik

TEST ik_reaches_target_and_holds_radii(void)
{
    pbd_particle parts[3] = {part(vset(0.f, 0.f), 0.f), part(vset(0.f, 0.f), 1.f), part(vset(8.f, 0.f), 0.f)};
    ik_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .radius0 = 5.f, .radius1 = 5.f, .direction = 1.f};

    solve_ik_constraint(&c, parts, 3);

    ASSERTm("p1 at the elbow solution", vsimilar(parts[1].position, vset(4.f, 3.f), 1e-6f));
    ASSERTm("both radii held", fabsf(vdist(parts[0].position, parts[1].position) - 5.f) < 1e-6f &&
                               fabsf(vdist(parts[1].position, parts[2].position) - 5.f) < 1e-6f);
    PASS();
}

TEST ik_unreachable_straightens_toward_target(void)
{
    // max reach (r0 + r1 = 10) is shorter than the 20-unit span: the limb straightens
    // toward the target, p1 at radius0 from p0 along p0 -> p2
    pbd_particle parts[3] = {part(vset(0.f, 0.f), 0.f), part(vset(1.f, 1.f), 1.f), part(vset(20.f, 0.f), 0.f)};
    ik_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .radius0 = 5.f, .radius1 = 5.f, .direction = 1.f};

    solve_ik_constraint(&c, parts, 3);

    ASSERTm("p1 straightened onto the p0 -> p2 line at radius0", vsimilar(parts[1].position, vset(5.f, 0.f), 1e-6f));
    PASS();
}

TEST ik_coincident_endpoints_do_nothing(void)
{
    // p0 == p2: no direction, no solution, no NaN
    pbd_particle parts[3] = {part(vset(5.f, 5.f), 0.f), part(vset(5.f, 5.f), 1.f), part(vset(5.f, 5.f), 0.f)};
    ik_constraint c = {.p0 = 0, .p1 = 1, .p2 = 2, .radius0 = 5.f, .radius1 = 5.f, .direction = 1.f};

    solve_ik_constraint(&c, parts, 3);

    ASSERTm("p1 unchanged", vsimilar(parts[1].position, vset(5.f, 5.f), 1e-6f));
    PASS();
}

SUITE(pbd_suite)
{
    RUN_TEST(distance_pulls_stretched_pair_together);
    RUN_TEST(distance_pushes_compressed_pair_apart);
    RUN_TEST(distance_ignores_pinned_particle);
    RUN_TEST(distance_noop_within_range);
    RUN_TEST(distance_soft_stiffness_partial_correction);
    RUN_TEST(angle_signed_clamps_to_range);
    RUN_TEST(angle_signed_range_straddling_pi_seam_takes_short_way);
    RUN_TEST(angle_unsigned_relaxes_to_max);
    RUN_TEST(elbow_straightens_wrong_winding);
    RUN_TEST(elbow_corrects_min_angle_on_right_side);
    RUN_TEST(ik_reaches_target_and_holds_radii);
    RUN_TEST(ik_unreachable_straightens_toward_target);
    RUN_TEST(ik_coincident_endpoints_do_nothing);
}

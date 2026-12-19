#include "greatest.h"
#include "pbd.h"
#include "test_util.h"
#include <math.h>

#define RIG_DT (1.f / 60.f)
#define RIG_STEPS (200)
#define RIG_ITERATIONS (10)
// damps the swing to rest within the run, keeping the dynamics in the stable,
// non-chaotic regime where float noise does not amplify
#define RIG_DAMPING (0.2f)

static pbd_particle rpart(pbd_vec2 pos, float inv_mass)
{
    pbd_particle p = {.position = pos, .previous_position = pos, .inv_mass = inv_mass};
    return p;
}

// a 3-particle chain: p0 pinned, two unit segments, and the joint angle locked to rest
// (min == max == pi, the tree pattern). Locking the angle makes the chain a rigid rod,
// i.e. a simple 1-DOF pendulum: stable and non-chaotic, so two translated instances
// stay in sync to float precision instead of amplifying the x+offset != x difference
static void make_chain_rig(pbd_rig* rig, pbd_distance_constraint* distances, pbd_angle_constraint* angles)
{
    distances[0] = (pbd_distance_constraint) {.p0 = 0, .p1 = 1, .min_distance = 1.f, .max_distance = 1.f, .stiffness = 1.f};
    distances[1] = (pbd_distance_constraint) {.p0 = 1, .p1 = 2, .min_distance = 1.f, .max_distance = 1.f, .stiffness = 1.f};
    angles[0] = (pbd_angle_constraint) {.p0 = 0, .p1 = 1, .p2 = 2, .min_angle = TEST_PI, .max_angle = TEST_PI,
                                   .stiffness = 1.f, .signed_angle = true};
    *rig = (pbd_rig) {.distances = distances, .num_distances = 2,
                      .angles = angles, .num_angles = 1,
                      .num_particles = 3};
}

// step both instances under gravity and report the worst placement error (instance 2 vs
// instance 1 + offset) and the worst distance violation seen over all steps
static void run_two_rig_instances(pbd_particle* inst1, pbd_particle* inst2, pbd_vec2 offset,
                                  const pbd_rig* rig,
                                  float* max_placement_error, float* max_distance_error)
{
    pbd_vec2 gravity = {0.f, -10.f};

    for (uint32_t step = 0; step < RIG_STEPS; ++step)
    {
        pbd_integrate(inst1, 3, gravity, RIG_DT, RIG_DAMPING);
        pbd_rig_solve(rig, inst1, 3, RIG_ITERATIONS);
        pbd_integrate(inst2, 3, gravity, RIG_DT, RIG_DAMPING);
        pbd_rig_solve(rig, inst2, 3, RIG_ITERATIONS);

        for (uint32_t i = 0; i < 3; ++i)
        {
            pbd_vec2 expected = vadd(inst1[i].position, offset);
            float placement_error = vdist(inst2[i].position, expected);
            if (placement_error > *max_placement_error)
                *max_placement_error = placement_error;
        }

        float error01 = fabsf(vdist(inst1[0].position, inst1[1].position) - 1.f);
        float error12 = fabsf(vdist(inst1[1].position, inst1[2].position) - 1.f);
        float distance_error = (error01 > error12) ? error01 : error12;
        if (distance_error > *max_distance_error)
            *max_distance_error = distance_error;
    }
}

static void setup_two_instances(pbd_rig* rig, pbd_distance_constraint* distances, pbd_angle_constraint* angles,
                                pbd_particle* inst1, pbd_particle* inst2, pbd_vec2 offset)
{
    make_chain_rig(rig, distances, angles);

    // the rigid rod starts tilted 0.5 rad from straight down and swings as a simple
    // pendulum of length 2
    inst1[0] = rpart((pbd_vec2) {0.f, 0.f}, 0.f);
    inst1[1] = rpart((pbd_vec2) {sinf(0.5f), -cosf(0.5f)}, 1.f);
    inst1[2] = rpart((pbd_vec2) {2.f * sinf(0.5f), -2.f * cosf(0.5f)}, 1.f);

    for (uint32_t i = 0; i < 3; ++i)
    {
        inst2[i] = inst1[i];
        inst2[i].position = vadd(inst1[i].position, offset);
        // previous_position must follow the translation, or the offset itself becomes a
        // velocity kick on the first step
        inst2[i].previous_position = inst2[i].position;
    }
}

//-----------------------------------------------------------------------------
// pbd_rig

TEST rig_instances_are_independent_of_placement(void)
{
    pbd_distance_constraint distances[2];
    pbd_angle_constraint angles[1];
    pbd_rig rig;
    pbd_particle inst1[3], inst2[3];
    pbd_vec2 offset = {2.f, 3.f};

    setup_two_instances(&rig, distances, angles, inst1, inst2, offset);

    float max_placement_error = 0.f;
    float max_distance_error = 0.f;
    run_two_rig_instances(inst1, inst2, offset, &rig, &max_placement_error, &max_distance_error);

    ASSERTm("instance 2 equals instance 1 plus the offset at every step", max_placement_error < 1e-4f);
    PASS();
}

TEST rig_distances_hold_at_rest_length(void)
{
    pbd_distance_constraint distances[2];
    pbd_angle_constraint angles[1];
    pbd_rig rig;
    pbd_particle inst1[3], inst2[3];
    pbd_vec2 offset = {2.f, 3.f};

    setup_two_instances(&rig, distances, angles, inst1, inst2, offset);

    float max_placement_error = 0.f;
    float max_distance_error = 0.f;
    run_two_rig_instances(inst1, inst2, offset, &rig, &max_placement_error, &max_distance_error);

    ASSERTm("distances stay at rest length at every step", max_distance_error < 1e-3f);
    PASS();
}

SUITE(rig_suite)
{
    RUN_TEST(rig_instances_are_independent_of_placement);
    RUN_TEST(rig_distances_hold_at_rest_length);
}

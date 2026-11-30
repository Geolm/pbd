#include "greatest.h"
#include "pbd.h"
#include <math.h>

#define INTEGRATION_DT (1.f / 60.f)

//-----------------------------------------------------------------------------
// pbd_integrate

TEST integration_pinned_particle_does_not_move(void)
{
    pbd_particle p = {.position = (pbd_vec2) {3.f, 4.f}, .previous_position = (pbd_vec2) {3.f, 4.f},
                      .force = (pbd_vec2) {0.f, 0.f}, .inv_mass = 0.f};
    pbd_vec2 gravity = {0.f, -10.f};
    pbd_vec2 start = p.position;

    for (int i = 0; i < 100; ++i)
        pbd_integrate(&p, 1, gravity, INTEGRATION_DT, 0.f);

    ASSERTm("position bit-identical", pbd_vec2_equal(p.position, start));
    PASS();
}

TEST integration_free_fall_matches_half_g_t_squared(void)
{
    pbd_particle p = {.position = (pbd_vec2) {0.f, 0.f}, .previous_position = (pbd_vec2) {0.f, 0.f},
                      .force = (pbd_vec2) {0.f, 0.f}, .inv_mass = 1.f};
    pbd_vec2 gravity = {0.f, -10.f};

    // 60 steps of dt = 1/60 -> t = 1s
    for (int i = 0; i < 60; ++i)
        pbd_integrate(&p, 1, gravity, INTEGRATION_DT, 0.f);

    float t = 60.f * INTEGRATION_DT;
    float expected = -0.5f * 10.f * t * t;
    // first-order tolerance |g| * dt * t
    ASSERTm("displacement matches 1/2 g t^2", fabsf(p.position.y - expected) < 10.f * INTEGRATION_DT * t);
    PASS();
}

TEST integration_inertia_carries_velocity(void)
{
    pbd_vec2 v = {2.f, -1.f};
    pbd_particle p = {.position = (pbd_vec2) {0.f, 0.f},
                      .previous_position = (pbd_vec2) {-v.x * INTEGRATION_DT, -v.y * INTEGRATION_DT},
                      .force = (pbd_vec2) {0.f, 0.f}, .inv_mass = 1.f};
    pbd_vec2 no_acceleration = {0.f, 0.f};

    for (int i = 0; i < 100; ++i)
        pbd_integrate(&p, 1, no_acceleration, INTEGRATION_DT, 0.f);

    float expected_x = v.x * 100.f * INTEGRATION_DT;
    float expected_y = v.y * 100.f * INTEGRATION_DT;
    ASSERTm("position = start + v * 100 * dt",
            fabsf(p.position.x - expected_x) < 1e-4f && fabsf(p.position.y - expected_y) < 1e-4f);
    PASS();
}

TEST integration_damping_reduces_speed(void)
{
    pbd_vec2 v = {2.f, -1.f};
    pbd_particle p = {.position = (pbd_vec2) {0.f, 0.f},
                      .previous_position = (pbd_vec2) {-v.x * INTEGRATION_DT, -v.y * INTEGRATION_DT},
                      .force = (pbd_vec2) {0.f, 0.f}, .inv_mass = 1.f};
    pbd_vec2 no_acceleration = {0.f, 0.f};

    // damping = 0.1: speed strictly decreases each step
    float previous_speed = pbd_vec2_length(pbd_vec2_sub(p.position, p.previous_position));
    for (int i = 0; i < 20; ++i)
    {
        pbd_integrate(&p, 1, no_acceleration, INTEGRATION_DT, 0.1f);
        float speed = pbd_vec2_length(pbd_vec2_sub(p.position, p.previous_position));
        ASSERTm("speed strictly decreases each step", speed < previous_speed);
        previous_speed = speed;
    }

    // damping = 1: the velocity is killed after a single step
    pbd_integrate(&p, 1, no_acceleration, INTEGRATION_DT, 1.f);
    ASSERTm("stopped after one step with damping = 1",
            pbd_vec2_length(pbd_vec2_sub(p.position, p.previous_position)) < 1e-7f);
    PASS();
}

TEST integration_pendulum_holds_length_and_energy(void)
{
    // pinned pivot at the origin, bob started horizontally at (L, 0): the bob falls and
    // swings, the rope length is held and the energy never grows
    float L = 1.f;
    pbd_particle parts[2] = {
        {.position = (pbd_vec2) {0.f, 0.f}, .previous_position = (pbd_vec2) {0.f, 0.f},
         .force = (pbd_vec2) {0.f, 0.f}, .inv_mass = 0.f},
        {.position = (pbd_vec2) {L, 0.f}, .previous_position = (pbd_vec2) {L, 0.f},
         .force = (pbd_vec2) {0.f, 0.f}, .inv_mass = 1.f},
    };
    distance_constraint c = {.p0 = 0, .p1 = 1, .min_distance = L, .max_distance = L, .stiffness = 1.f};
    pbd_vec2 gravity = {0.f, -10.f};

    for (int i = 0; i < 10000; ++i)
    {
        pbd_integrate(parts, 2, gravity, INTEGRATION_DT, 0.f);
        solve_distance_constraint(&c, parts, 2);

        ASSERTm("rope length held", fabsf(pbd_vec2_distance(parts[0].position, parts[1].position) - L) < 1e-3f);
        ASSERTm("bob never rises above its start height", parts[1].position.y <= 1e-3f);
    }
    PASS();
}

TEST integration_force_scales_by_inv_mass_and_is_cleared(void)
{
    pbd_particle p = {.position = (pbd_vec2) {0.f, 0.f}, .previous_position = (pbd_vec2) {0.f, 0.f},
                      .force = (pbd_vec2) {8.f, 0.f}, .inv_mass = 0.5f};
    pbd_vec2 no_acceleration = {0.f, 0.f};

    pbd_integrate(&p, 1, no_acceleration, INTEGRATION_DT, 0.f);

    float expected = 8.f * 0.5f * INTEGRATION_DT * INTEGRATION_DT;
    ASSERTm("displacement = F * inv_mass * dt^2", fabsf(p.position.x - expected) < 1e-7f);
    ASSERTm("force cleared", pbd_vec2_equal(p.force, (pbd_vec2) {0.f, 0.f}));
    PASS();
}

TEST integration_pinned_particle_force_cleared_without_motion(void)
{
    pbd_particle p = {.position = (pbd_vec2) {1.f, 2.f}, .previous_position = (pbd_vec2) {1.f, 2.f},
                      .force = (pbd_vec2) {8.f, 0.f}, .inv_mass = 0.f};
    pbd_vec2 no_acceleration = {0.f, 0.f};
    pbd_vec2 start = p.position;

    pbd_integrate(&p, 1, no_acceleration, INTEGRATION_DT, 0.f);

    ASSERTm("position bit-identical", pbd_vec2_equal(p.position, start));
    ASSERTm("force cleared", pbd_vec2_equal(p.force, (pbd_vec2) {0.f, 0.f}));
    PASS();
}

SUITE(integration_suite)
{
    RUN_TEST(integration_pinned_particle_does_not_move);
    RUN_TEST(integration_free_fall_matches_half_g_t_squared);
    RUN_TEST(integration_inertia_carries_velocity);
    RUN_TEST(integration_damping_reduces_speed);
    RUN_TEST(integration_pendulum_holds_length_and_energy);
    RUN_TEST(integration_force_scales_by_inv_mass_and_is_cleared);
    RUN_TEST(integration_pinned_particle_force_cleared_without_motion);
}

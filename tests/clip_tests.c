#include "greatest.h"
#include "pbd.h"
#include "test_util.h"
#include <math.h>

static pbd_particle cpart(pbd_vec2 pos, float inv_mass)
{
    return (pbd_particle) {.position = pos, .previous_position = pos, .inv_mass = inv_mass};
}

static pbd_key key(uint32_t particle, float time, float x, float y)
{
    return (pbd_key) {.particle = particle, .time = time, .offset = vset(x, y)};
}

//-----------------------------------------------------------------------------
// animation

TEST clip_offset_is_relative_to_the_root(void)
{
    pbd_particle parts[2] = {cpart(vset(10.f, 20.f), 0.f), cpart(vset(0.f, 0.f), 1.f)};
    pbd_key keys[1] = {key(1, 0.f, 1.f, 2.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 1};

    pbd_clip_apply(&clip, parts, 2, 0.5f, 0.f);

    ASSERTm("particle at root + offset", vsimilar(parts[1].position, vset(11.f, 22.f), 1e-6f));
    ASSERTm("dt = 0 places at rest", vequal(parts[1].previous_position, parts[1].position));
    PASS();
}

TEST clip_interpolates_between_keys(void)
{
    pbd_particle parts[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 1.f)};
    pbd_key keys[2] = {key(1, 0.f, 0.f, 0.f), key(1, 2.f, 4.f, 2.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};

    pbd_clip_apply(&clip, parts, 2, 0.5f, 0.f);
    ASSERTm("quarter of the way", vsimilar(parts[1].position, vset(1.f, 0.5f), 1e-6f));

    pbd_clip_apply(&clip, parts, 2, 1.f, 0.f);
    ASSERTm("midpoint", vsimilar(parts[1].position, vset(2.f, 1.f), 1e-6f));
    PASS();
}

TEST clip_holds_end_keys_outside_range(void)
{
    pbd_particle parts[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 1.f)};
    pbd_key keys[2] = {key(1, 1.f, 1.f, 0.f), key(1, 3.f, 5.f, 0.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};

    pbd_clip_apply(&clip, parts, 2, 0.f, 0.f);
    ASSERTm("before the first key: first offset", vsimilar(parts[1].position, vset(1.f, 0.f), 1e-6f));

    pbd_clip_apply(&clip, parts, 2, 4.f, 0.f);
    ASSERTm("after the last key: last offset", vsimilar(parts[1].position, vset(5.f, 0.f), 1e-6f));
    PASS();
}

TEST clip_velocity_comes_from_dt(void)
{
    pbd_particle parts[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 1.f)};
    pbd_key keys[2] = {key(1, 0.f, 0.f, 0.f), key(1, 1.f, 2.f, 0.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};

    pbd_clip_apply(&clip, parts, 2, 0.5f, 0.1f);

    ASSERTm("position is the sample at t", vsimilar(parts[1].position, vset(1.f, 0.f), 1e-6f));
    ASSERTm("previous_position is the sample at t - dt", vsimilar(parts[1].previous_position, vset(0.8f, 0.f), 1e-6f));
    PASS();
}

TEST clip_leaves_unkeyed_particles_untouched(void)
{
    pbd_particle parts[3] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(3.f, 4.f), 1.f), cpart(vset(0.f, 0.f), 1.f)};
    pbd_key keys[1] = {key(2, 0.f, 1.f, 1.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 1};

    pbd_clip_apply(&clip, parts, 3, 0.5f, 0.1f);

    ASSERTm("unkeyed particle keeps its position", vequal(parts[1].position, vset(3.f, 4.f)));
    ASSERTm("unkeyed particle keeps its previous_position", vequal(parts[1].previous_position, vset(3.f, 4.f)));
    PASS();
}

TEST clip_follows_the_root_across_instances(void)
{
    pbd_key keys[1] = {key(1, 0.f, 1.f, 2.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 1};

    pbd_particle inst1[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 1.f)};
    pbd_particle inst2[2] = {cpart(vset(7.f, -3.f), 0.f), cpart(vset(0.f, 0.f), 1.f)};

    pbd_clip_apply(&clip, inst1, 2, 0.5f, 0.f);
    pbd_clip_apply(&clip, inst2, 2, 0.5f, 0.f);

    ASSERTm("instance 1 driven relative to its root", vsimilar(inst1[1].position, vset(1.f, 2.f), 1e-6f));
    ASSERTm("instance 2 driven relative to its root", vsimilar(inst2[1].position, vset(8.f, -1.f), 1e-6f));
    ASSERTm("the driven offset is identical",
            vequal(vsub(inst1[1].position, inst1[0].position), vsub(inst2[1].position, inst2[0].position)));
    PASS();
}

TEST clip_duplicate_times_take_the_later_key(void)
{
    pbd_particle parts[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 1.f)};
    pbd_key keys[2] = {key(1, 1.f, 0.f, 0.f), key(1, 1.f, 9.f, 9.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};

    pbd_clip_apply(&clip, parts, 2, 1.f, 0.f);

    ASSERTm("the later key at the same time wins", vsimilar(parts[1].position, vset(9.f, 9.f), 1e-6f));
    PASS();
}
//-----------------------------------------------------------------------------
// animation + constraints

TEST clip_drives_free_particle_through_rig(void)
{
    // p0 root (anchor), p1 free, p2 driven by the clip as an anchor: the
    // constraint resolves around the driven particle, which stays exactly on
    // the clip
    pbd_particle parts[3] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 1.f), cpart(vset(0.f, 0.f), 0.f)};
    pbd_distance_constraint dist = {.p0 = 1, .p1 = 2, .min_distance = 1.f, .max_distance = 1.f, .stiffness = 1.f};
    pbd_key keys[2] = {key(2, 0.f, 1.f, 0.f), key(2, 1.f, 0.f, 1.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};

    pbd_clip_apply(&clip, parts, 3, 0.5f, 0.f);
    ASSERTm("driven particle on the clip", vsimilar(parts[2].position, vset(0.5f, 0.5f), 1e-6f));

    pbd_solve_distance_constraint(&dist, parts, 3);

    ASSERTm("driven particle still exactly on the clip", vsimilar(parts[2].position, vset(0.5f, 0.5f), 1e-6f));
    ASSERTm("free particle pulled to the rest length",
            fabsf(vdist(parts[1].position, parts[2].position) - 1.f) < 1e-5f);
    PASS();
}

TEST clip_release_carries_velocity(void)
{
    // driven particle with the clip's velocity in previous_position keeps that
    // velocity once released (inv_mass restored, clip no longer applied)
    pbd_particle parts[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 0.f)};
    pbd_key keys[2] = {key(1, 0.f, 0.f, 0.f), key(1, 1.f, 2.f, 0.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};

    float dt = 1.f / 60.f;
    pbd_clip_apply(&clip, parts, 2, 1.f, dt);

    parts[1].inv_mass = 1.f; // release
    for (int i = 0; i < 10; ++i)
        pbd_integrate(parts, 2, vset(0.f, 0.f), dt, 0.f);

    ASSERTm("released particle keeps moving at the clip velocity",
            vsimilar(parts[1].position, vset(2.f + 2.f * 10.f * dt, 0.f), 1e-4f));
    PASS();
}

//-----------------------------------------------------------------------------
// animation + collision

TEST clip_drives_disc_into_box_detected_and_resolved(void)
{
    // the clip walks a particle down onto a floor box: the query must see the
    // penetration grow with the animation and one push-out must clear it
    pbd_particle parts[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 0.f)};
    pbd_key keys[2] = {key(1, 0.f, 0.f, -1.f), key(1, 1.f, 0.f, -3.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};
    pbd_aabb floor = {.min = vset(-10.f, -5.f), .max = vset(10.f, -2.f)};

    pbd_clip_apply(&clip, parts, 2, 0.f, 0.f);
    pbd_penetration clear = pbd_disc_vs_aabb((pbd_disc) {.center = parts[1].position, .radius = 0.5f}, floor);
    ASSERTm("above the floor: no penetration", clear.depth == 0.f);

    pbd_clip_apply(&clip, parts, 2, 0.5f, 0.f);
    pbd_penetration hit = pbd_disc_vs_aabb((pbd_disc) {.center = parts[1].position, .radius = 0.5f}, floor);
    ASSERTm("driven particle exactly on the clip", vsimilar(parts[1].position, vset(0.f, -2.f), 1e-6f));
    ASSERTm("penetration detected through the animated pose", hit.depth > 0.f && fsimilar(hit.depth, 0.5f, 1e-5f));

    parts[1].position = vadd(parts[1].position, vscale(hit.normal, hit.depth));
    pbd_penetration after = pbd_disc_vs_aabb((pbd_disc) {.center = parts[1].position, .radius = 0.5f}, floor);
    ASSERTm("one push-out clears the floor", after.depth == 0.f);
    PASS();
}

TEST clip_drives_capsule_through_wall_detected_and_resolved(void)
{
    // a limb capsule from the root to a driven particle sweeps into a wall:
    // the cheapest face push must separate the animated shape
    pbd_particle parts[2] = {cpart(vset(0.f, 0.f), 0.f), cpart(vset(0.f, 0.f), 0.f)};
    pbd_key keys[2] = {key(1, 0.f, 0.f, 2.f), key(1, 1.f, 2.f, 2.f)};
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 2};
    pbd_aabb wall = {.min = vset(0.5f, -5.f), .max = vset(2.f, 5.f)};

    pbd_clip_apply(&clip, parts, 2, 0.f, 0.f);
    pbd_penetration clear = pbd_capsule_vs_aabb((pbd_capsule) {.p0 = parts[0].position, .p1 = parts[1].position, .radius0 = 0.25f, .radius1 = 0.25f}, wall);
    ASSERTm("limb clear of the wall: no penetration", clear.depth == 0.f);

    pbd_clip_apply(&clip, parts, 2, 1.f, 0.f);
    pbd_penetration hit = pbd_capsule_vs_aabb((pbd_capsule) {.p0 = parts[0].position, .p1 = parts[1].position, .radius0 = 0.25f, .radius1 = 0.25f}, wall);
    ASSERTm("sweep into the wall detected", fsimilar(hit.depth, 1.75f, 1e-5f));
    ASSERTm("push out along -x", vsimilar(hit.normal, vset(-1.f, 0.f), 1e-6f));

    parts[0].position = vadd(parts[0].position, vscale(hit.normal, hit.depth));
    parts[1].position = vadd(parts[1].position, vscale(hit.normal, hit.depth));
    pbd_penetration after = pbd_capsule_vs_aabb((pbd_capsule) {.p0 = parts[0].position, .p1 = parts[1].position, .radius0 = 0.25f, .radius1 = 0.25f}, wall);
    ASSERTm("one push-out clears the wall", after.depth == 0.f);
    PASS();
}

//-----------------------------------------------------------------------------
// everything together

TEST clip_rig_collision_full_frame_loop(void)
{
    // root pinned at the origin, p1 driven on a circle by the clip (anchor),
    // p2 free and pulled by the rig: every frame the driven particle must stay
    // exactly on the clip, the rig length must hold, and the floor must be
    // detected and resolved on p2
    enum { NUM = 3 };
    enum { NUM_KEYS = 120 };
    pbd_particle parts[NUM];
    parts[0] = cpart(vset(0.f, 0.f), 0.f);
    parts[1] = cpart(vset(0.f, 0.f), 0.f);
    parts[2] = cpart(vset(0.f, -1.f), 1.f);

    pbd_distance_constraint dist = {.p0 = 1, .p1 = 2, .min_distance = 1.f, .max_distance = 1.f, .stiffness = 1.f};
    pbd_rig rig = {.distances = &dist, .num_distances = 1, .num_particles = NUM};

    pbd_key keys[NUM_KEYS];
    for (uint32_t i = 0; i < NUM_KEYS; ++i)
    {
        float t = (float)i / 60.f;
        float angle = t * TEST_PI;
        keys[i] = key(1, t, 1.5f * cosf(angle), 1.5f * sinf(angle));
    }
    pbd_clip clip = {.root = 0, .keys = keys, .num_keys = NUM_KEYS};

    pbd_aabb floor = {.min = vset(-10.f, -5.f), .max = vset(10.f, -2.f)};
    pbd_vec2 gravity = vset(0.f, -10.f);
    float dt = 1.f / 60.f;
    uint32_t contacts = 0;

    for (uint32_t frame = 0; frame < NUM_KEYS; ++frame)
    {
        float t = (float)frame / 60.f;
        float angle = t * TEST_PI;

        pbd_integrate(parts, NUM, gravity, dt, 0.f);
        pbd_clip_apply(&clip, parts, NUM, t, dt);
        pbd_rig_solve(&rig, parts, NUM, 4);

        ASSERTm("driven particle exactly on the clip every frame",
                vsimilar(parts[1].position, vset(1.5f * cosf(angle), 1.5f * sinf(angle)), 1e-5f));
        ASSERTm("rig length held every frame", fabsf(vdist(parts[1].position, parts[2].position) - 1.f) < 1e-4f);

        pbd_penetration hit = pbd_disc_vs_aabb((pbd_disc) {.center = parts[2].position, .radius = 0.1f}, floor);
        if (hit.depth > 0.f)
        {
            ++contacts;
            parts[2].position = vadd(parts[2].position, vscale(hit.normal, hit.depth));
        }
        pbd_penetration after = pbd_disc_vs_aabb((pbd_disc) {.center = parts[2].position, .radius = 0.1f}, floor);
        ASSERTm("floor never left penetrating at frame end", after.depth == 0.f);
    }
    ASSERTm("the swing actually reaches the floor", contacts > 0);
    PASS();
}

SUITE(clip_suite)
{
    RUN_TEST(clip_offset_is_relative_to_the_root);
    RUN_TEST(clip_interpolates_between_keys);
    RUN_TEST(clip_holds_end_keys_outside_range);
    RUN_TEST(clip_velocity_comes_from_dt);
    RUN_TEST(clip_leaves_unkeyed_particles_untouched);
    RUN_TEST(clip_follows_the_root_across_instances);
    RUN_TEST(clip_duplicate_times_take_the_later_key);
    RUN_TEST(clip_drives_free_particle_through_rig);
    RUN_TEST(clip_release_carries_velocity);
    RUN_TEST(clip_drives_disc_into_box_detected_and_resolved);
    RUN_TEST(clip_drives_capsule_through_wall_detected_and_resolved);
    RUN_TEST(clip_rig_collision_full_frame_loop);
}

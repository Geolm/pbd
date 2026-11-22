#include "greatest.h"
#include "pbd.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static pbd_vec2 vset(float x, float y) { return (pbd_vec2){x, y}; }
static float vdist(pbd_vec2 a, pbd_vec2 b) { return hypotf(b.x - a.x, b.y - a.y); }
static bool vsimilar(pbd_vec2 a, pbd_vec2 b, float eps) { return fabsf(a.x - b.x) < eps && fabsf(a.y - b.y) < eps; }

static float particles_angle(const pbd_particle* p0, const pbd_particle* pivot, const pbd_particle* p2)
{
    pbd_vec2 v0 = {p0->position.x - pivot->position.x, p0->position.y - pivot->position.y};
    pbd_vec2 v2 = {p2->position.x - pivot->position.x, p2->position.y - pivot->position.y};
    return atan2f(v0.x * v2.y - v0.y * v2.x, v0.x * v2.x + v0.y * v2.y);
}

// unsigned turn angle at p1 between p0-p1 and p1-p2 (0..pi)
static float particles_unsigned_angle(const pbd_particle* p0, const pbd_particle* p1, const pbd_particle* p2)
{
    pbd_vec2 ref = {p1->position.x - p0->position.x, p1->position.y - p0->position.y};
    pbd_vec2 cur = {p2->position.x - p1->position.x, p2->position.y - p1->position.y};
    float lr = vdist(ref, vset(0.f, 0.f));
    float lc = vdist(cur, vset(0.f, 0.f));
    ref.x /= lr; ref.y /= lr;
    cur.x /= lc; cur.y /= lc;
    float cos_theta = ref.x * cur.x + ref.y * cur.y;
    return acosf(cos_theta > 1.f ? 1.f : (cos_theta < -1.f ? -1.f : cos_theta));
}

static pbd_rig* build_rig(pbd_rig_capacity cap)
{
    void* buf = malloc(pbd_rig_size(&cap));
    return pbd_rig_init(buf, &cap);
}

static pbd_instance* new_instance(const pbd_rig* rig)
{
    return pbd_instance_init(rig, (pbd_transform){.position = vset(0.f, 0.f), .rotation = 0.f}, malloc(pbd_instance_size(rig)));
}

//-----------------------------------------------------------------------------
// distance

TEST rig_distance_max_violated(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_distance(rig, 0, 1, 0.f, 5.f, 1.f);
    ASSERT(pbd_rig_error(rig).code == PBD_OK);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("distance at max", fabsf(vdist(parts[0].position, parts[1].position) - 5.f) < 1e-4f);
    ASSERTm("p0 moved", vsimilar(parts[0].position, vset(2.5f, 0.f), 1e-4f));
    ASSERTm("p1 moved", vsimilar(parts[1].position, vset(7.5f, 0.f), 1e-4f));
    PASS();
}

TEST rig_distance_min_violated(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_distance(rig, 0, 1, 2.f, 10.f, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("distance at min", fabsf(vdist(parts[0].position, parts[1].position) - 2.f) < 1e-4f);
    ASSERTm("p0 moved", vsimilar(parts[0].position, vset(-0.5f, 0.f), 1e-4f));
    ASSERTm("p1 moved", vsimilar(parts[1].position, vset(1.5f, 0.f), 1e-4f));
    PASS();
}

TEST rig_distance_one_pinned(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_distance(rig, 0, 1, 0.f, 5.f, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("pinned stays", vsimilar(parts[0].position, vset(0.f, 0.f), 1e-6f));
    ASSERTm("free takes full correction", vsimilar(parts[1].position, vset(5.f, 0.f), 1e-4f));
    PASS();
}

TEST rig_distance_coincident_particles(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(2.f, 3.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(2.f, 3.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_distance(rig, 0, 1, 1.f, 5.f, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("unchanged and finite",
            vsimilar(parts[0].position, vset(2.f, 3.f), 1e-6f) && vsimilar(parts[1].position, vset(2.f, 3.f), 1e-6f));
    PASS();
}

//-----------------------------------------------------------------------------
// angle

TEST rig_angle_signed_clamped_to_max(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .angle = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 1.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_angle(rig, 0, 1, 2, 0.f, (float)M_PI_4, 1.f, true);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("clamped to max", fabsf(particles_angle(&parts[0], &parts[1], &parts[2]) - (float)M_PI_4) < 1e-4f);
    PASS();
}

TEST rig_angle_signed_clamped_to_min(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .angle = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, -1.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_angle(rig, 0, 1, 2, -(float)M_PI_4, (float)M_PI, 1.f, true);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("clamped to min", fabsf(particles_angle(&parts[0], &parts[1], &parts[2]) + (float)M_PI_4) < 1e-4f);
    PASS();
}

TEST rig_angle_signed_straddling_seam_clamps_to_max(void)
{
    // current angle -3.05 == +3.23 is just past max 3.0 across the +-pi seam:
    // clamp to max with the short rotation, not to min the long way around
    pbd_vec2 v2 = vset(cosf(-3.05f), sinf(-3.05f));
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .angle = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, v2, 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_angle(rig, 0, 1, 2, 0.1f, 3.0f, 1.f, true);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("clamped to max across the seam", fabsf(particles_angle(&parts[0], &parts[1], &parts[2]) - 3.0f) < 1e-3f);
    PASS();
}

TEST rig_angle_signed_straddling_seam_clamps_to_min(void)
{
    // current angle +3.05 == -3.23 is just below min -3.0 across the +-pi seam:
    // clamp to min with the short rotation, not to max the long way around
    pbd_vec2 v2 = vset(cosf(3.05f), sinf(3.05f));
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .angle = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, v2, 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_angle(rig, 0, 1, 2, -3.0f, -0.1f, 1.f, true);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("clamped to min across the seam", fabsf(particles_angle(&parts[0], &parts[1], &parts[2]) + 3.0f) < 1e-3f);
    PASS();
}

TEST rig_angle_unsigned_clamped_to_max(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .angle = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 1.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_angle(rig, 0, 1, 2, 0.f, (float)M_PI_4, 1.f, false);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("clamped to max", fabsf(particles_unsigned_angle(&parts[0], &parts[1], &parts[2]) - (float)M_PI_4) < 1e-4f);
    PASS();
}

TEST rig_angle_unsigned_within_range_no_change(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .angle = 1});
    pbd_rig_add_particle(rig, 0, vset(-1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_angle(rig, 0, 1, 2, 0.f, (float)M_PI_4, 1.f, false);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("unchanged",
            vsimilar(parts[0].position, vset(-1.f, 0.f), 1e-6f) && vsimilar(parts[2].position, vset(1.f, 0.f), 1e-6f));
    PASS();
}

TEST rig_distance_unequal_mass_weighting(void)
{
    // inv_mass 1 vs 3: the correction splits 1:3 (higher inv_mass moves more)
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 3.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_distance(rig, 0, 1, 0.f, 5.f, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("distance at max", fabsf(vdist(parts[0].position, parts[1].position) - 5.f) < 1e-4f);
    ASSERTm("p0 moved 1/4 of the correction", vsimilar(parts[0].position, vset(1.25f, 0.f), 1e-4f));
    ASSERTm("p1 moved 3/4 of the correction", vsimilar(parts[1].position, vset(6.25f, 0.f), 1e-4f));
    PASS();
}

//-----------------------------------------------------------------------------
// elbow

TEST rig_elbow_wrong_winding_straightens(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .elbow = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, -1.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_elbow(rig, 0, 1, 2, 1.f, (float)M_PI_4, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    pbd_vec2 a = {parts[0].position.x - parts[1].position.x, parts[0].position.y - parts[1].position.y};
    pbd_vec2 b = {parts[2].position.x - parts[1].position.x, parts[2].position.y - parts[1].position.y};
    float dot = (a.x * b.x + a.y * b.y) / (vdist(a, vset(0.f, 0.f)) * vdist(b, vset(0.f, 0.f)));
    ASSERTm("straightened: arms anti-parallel, not folded together", fabsf(dot + 1.f) < 1e-3f);
    PASS();
}

TEST rig_elbow_wrong_winding_negative_straightens(void)
{
    // cross(a, b) > 0 is the wrong side for rest_winding -1
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .elbow = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 1.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_elbow(rig, 0, 1, 2, -1.f, (float)M_PI_4, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    pbd_vec2 a = {parts[0].position.x - parts[1].position.x, parts[0].position.y - parts[1].position.y};
    pbd_vec2 b = {parts[2].position.x - parts[1].position.x, parts[2].position.y - parts[1].position.y};
    float dot = (a.x * b.x + a.y * b.y) / (vdist(a, vset(0.f, 0.f)) * vdist(b, vset(0.f, 0.f)));
    ASSERTm("straightened: arms anti-parallel, not folded together", fabsf(dot + 1.f) < 1e-3f);
    PASS();
}

TEST rig_elbow_min_angle_enforced(void)
{
    // starting angle pi/6 is below min_angle pi/4
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .elbow = 1});
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.8660254f, 0.5f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_elbow(rig, 0, 1, 2, 1.f, (float)M_PI_4, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("angle at min", fabsf(particles_angle(&parts[0], &parts[1], &parts[2]) - (float)M_PI_4) < 1e-4f);
    PASS();
}

//-----------------------------------------------------------------------------
// ik

TEST rig_ik_solves_distances(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .ik = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 1.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(4.f, 0.f), 0.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_ik(rig, 0, 1, 2, 3.f, 3.f, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("radius0", fabsf(vdist(parts[0].position, parts[1].position) - 3.f) < 1e-4f);
    ASSERTm("radius1", fabsf(vdist(parts[1].position, parts[2].position) - 3.f) < 1e-4f);
    PASS();
}

TEST rig_ik_unreachable_straightens_toward_target(void)
{
    // p2 farther than radius0 + radius1: the limb straightens, p1 at radius0 from p0 along p0 -> p2
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .ik = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 1.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(100.f, 0.f), 0.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_ik(rig, 0, 1, 2, 1.f, 1.f, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("p1 at radius0 from p0 toward p2", vsimilar(parts[1].position, vset(1.f, 0.f), 1e-4f));
    PASS();
}

TEST rig_ik_unreachable_too_close_straightens_toward_target(void)
{
    // p2 closer than |radius0 - radius1|: the limb still straightens toward p2
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .ik = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 1.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(2.f, 0.f), 0.f, 0.f);
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_ik(rig, 0, 1, 2, 5.f, 1.f, 1.f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("p1 at radius0 from p0 toward p2", vsimilar(parts[1].position, vset(5.f, 0.f), 1e-4f));
    PASS();
}

//-----------------------------------------------------------------------------
// pose

static pbd_rig* pose_rig(void)
{
    // p0/p1 form the root (position / forward), p2 is pulled by a pose constraint
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .pose = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_pose(rig, 2, 0.5f);
    return rig;
}

TEST rig_pose_pulls_toward_target(void)
{
    pbd_rig* rig = pose_rig();
    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_target(rig, inst, 2, vset(30.f, 0.f));
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    // authored 0.5 at 60 Hz, one iteration: k' = 1 - 0.5^1 = 0.5, one step halfway
    ASSERTm("halfway to target", vsimilar(parts[2].position, vset(20.f, 0.f), 1e-4f));
    PASS();
}

TEST rig_pose_respects_instance_stiffness(void)
{
    pbd_rig* rig = pose_rig();
    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_target(rig, inst, 2, vset(30.f, 0.f));
    pbd_instance_set_stiffness(rig, inst, 2, 1.f);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("stiffness 1 snaps to target", vsimilar(parts[2].position, vset(30.f, 0.f), 1e-4f));
    PASS();
}

TEST rig_pose_zero_stiffness_holds(void)
{
    pbd_rig* rig = pose_rig();
    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_target(rig, inst, 2, vset(30.f, 0.f));
    pbd_instance_set_stiffness(rig, inst, 2, 0.f);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("no pull at stiffness 0", vsimilar(parts[2].position, vset(10.f, 0.f), 1e-6f));
    PASS();
}

TEST rig_pose_target_round_trips_through_root_frame(void)
{
    // instance rotated by +90 degrees: root at (0,0) facing +y
    pbd_rig* rig = pose_rig();
    pbd_instance* inst = pbd_instance_init(rig, (pbd_transform){.position = vset(0.f, 0.f), .rotation = (float)M_PI_2},
                                           malloc(pbd_instance_size(rig)));
    pbd_instance_set_target(rig, inst, 2, vset(0.f, 30.f));   // world +y = root-local +x
    pbd_instance_set_stiffness(rig, inst, 2, 1.f);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("particle pulled to world target", vsimilar(parts[2].position, vset(0.f, 30.f), 1e-4f));
    PASS();
}

TEST rig_reset_pose_restores_rest_target(void)
{
    pbd_rig* rig = pose_rig();
    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_target(rig, inst, 2, vset(30.f, 0.f));
    pbd_instance_set_stiffness(rig, inst, 2, 1.f);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    ASSERTm("moved to target", vsimilar(parts[2].position, vset(30.f, 0.f), 1e-4f));

    pbd_instance_reset_pose(rig, inst);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);   // stiffness back to authored 0.5
    ASSERTm("pulled halfway back to rest", vsimilar(parts[2].position, vset(20.f, 0.f), 1e-4f));
    PASS();
}

//-----------------------------------------------------------------------------
// mechanisms

TEST rig_motor_advances_at_speed(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .motor = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);     // pivot
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 0.f, 0.f);    // reference
    pbd_rig_add_particle(rig, 0, vset(40.f, 0.f), 1.f, 0.f);    // knee
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    ASSERT(pbd_rig_add_motor(rig, pbd_id("m"), 1, 0, 2, 1.5f) == 0);
    ASSERT(pbd_rig_error(rig).code == PBD_OK);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_motor(rig, inst, 0, 1.5f);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    float angle = particles_angle(&parts[1], &parts[0], &parts[2]);
    ASSERTm("advanced at most speed * dt", fabsf(angle - 1.5f / 60.f) < 1e-4f);
    ASSERTm("rotation preserves the radius", fabsf(vdist(parts[0].position, parts[2].position) - 40.f) < 1e-4f);
    PASS();
}

TEST rig_motor_reaches_target_without_overshoot(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .motor = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(40.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_motor(rig, pbd_id("m"), 1, 0, 2, 1.5f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_motor(rig, inst, 0, 1.5f);
    for (int i = 0; i < 60; ++i)
        pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    ASSERTm("reached the target in 1 s at 1.5 rad/s", fabsf(particles_angle(&parts[1], &parts[0], &parts[2]) - 1.5f) < 1e-4f);

    for (int i = 0; i < 60; ++i)
        pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("holds the target without overshooting", fabsf(particles_angle(&parts[1], &parts[0], &parts[2]) - 1.5f) < 1e-4f);
    PASS();
}

TEST rig_motor_speed_independent_of_iterations(void)
{
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 3, .motor = 1});
    pbd_rig_add_particle(rig2, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(40.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig2, 0, 1);
    pbd_rig_set_solver(rig2, 2, 0.f);
    pbd_rig_add_motor(rig2, 0, 1, 0, 2, 1.5f);

    pbd_rig* rig8 = build_rig((pbd_rig_capacity){.particles = 3, .motor = 1});
    pbd_rig_add_particle(rig8, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig8, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig8, 0, vset(40.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig8, 0, 1);
    pbd_rig_set_solver(rig8, 8, 0.f);
    pbd_rig_add_motor(rig8, 0, 1, 0, 2, 1.5f);

    pbd_instance* inst2 = new_instance(rig2);
    pbd_instance* inst8 = new_instance(rig8);
    pbd_instance_set_motor(rig2, inst2, 0, 1.5f);
    pbd_instance_set_motor(rig8, inst8, 0, 1.5f);
    for (int i = 0; i < 20; ++i)
    {
        pbd_instance_solve(rig2, inst2, 1.f / 60.f, NULL, NULL);
        pbd_instance_solve(rig8, inst8, 1.f / 60.f, NULL, NULL);
    }

    pbd_particle* p2 = pbd_instance_particles(rig2, inst2);
    pbd_particle* p8 = pbd_instance_particles(rig8, inst8);
    float a2 = particles_angle(&p2[1], &p2[0], &p2[2]);
    float a8 = particles_angle(&p8[1], &p8[0], &p8[2]);
    ASSERTm("same angle with 2 and 8 iterations", fabsf(a2 - a8) < 1e-6f);
    ASSERTm("advanced speed * time = 0.5 rad", fabsf(a2 - 0.5f) < 1e-4f);
    PASS();
}

TEST rig_slider_projects_and_clamps(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .slider = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(100.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(30.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    ASSERT(pbd_rig_add_slider(rig, 0, 1, 2, 0.f, 0.6f) == 0);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    parts[2].position = vset(50.f, 7.f);    // t = 0.5, 7 units off the line
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("projected onto the line", vsimilar(parts[2].position, vset(50.f, 0.f), 1e-5f));

    parts[2].position = vset(80.f, 3.f);    // t = 0.8 > max
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("clamped to max", vsimilar(parts[2].position, vset(60.f, 0.f), 1e-5f));

    parts[2].position = vset(-10.f, 3.f);   // t = -0.1 < min
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("clamped to min", vsimilar(parts[2].position, vset(0.f, 0.f), 1e-5f));
    PASS();
}

TEST swing_door_limited_and_self_closing(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .distance = 1, .angle = 1, .pose = 1});
    pbd_rig_add_particle(rig, pbd_id("hinge"), vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, pbd_id("tip"), vset(80.f, 0.f), 1.f, 3.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 2, 0.f);
    pbd_rig_add_distance(rig, 0, 2, 80.f, 80.f, 1.f);
    pbd_rig_add_angle(rig, 1, 0, 2, 0.f, 1.745f, 1.f, true);    // opens one way, up to 100 degrees
    pbd_rig_add_pose(rig, 2, 0.1f);
    ASSERT(pbd_rig_error(rig).code == PBD_OK);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    parts[2].position = vset(80.f * cosf(2.0944f), 80.f * sinf(2.0944f));    // 120 degrees: past the limit
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("never exceeds the max opening", particles_angle(&parts[1], &parts[0], &parts[2]) < 1.745f + 1e-4f);
    ASSERTm("panel length holds", fabsf(vdist(parts[0].position, parts[2].position) - 80.f) < 1e-3f);

    for (int i = 0; i < 300; ++i)    // released: the pose spring closes the door
        pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("closed back to rest", fabsf(particles_angle(&parts[1], &parts[0], &parts[2])) < 0.01f);
    ASSERTm("panel length still holds", fabsf(vdist(parts[0].position, parts[2].position) - 80.f) < 1e-3f);
    PASS();
}

TEST sliding_door_stays_on_rail(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .slider = 1, .pose = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(100.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, pbd_id("panel"), vset(0.f, 0.f), 1.f, 3.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 2, 0.f);
    pbd_rig_add_slider(rig, 0, 1, 2, 0.f, 0.6f);
    pbd_rig_add_pose(rig, 2, 0.05f);
    ASSERT(pbd_rig_error(rig).code == PBD_OK);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    pbd_instance_set_target(rig, inst, 2, vset(60.f, 0.f));    // the game opens it through the pose target
    for (int i = 0; i < 200; ++i)
        pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("opened along the rail", parts[2].position.x > 50.f && parts[2].position.x <= 60.f + 1e-3f);
    ASSERTm("stays on the rail line", fabsf(parts[2].position.y) < 1e-5f);

    parts[2].position = vset(90.f, 3.f);    // shoved past the rail end
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("clamped to the rail end", vsimilar(parts[2].position, vset(60.f, 0.f), 1e-5f));
    PASS();
}

TEST rig_motor_errors(void)
{
    // endpoint out of range
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .motor = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    ASSERT(pbd_rig_add_motor(rig, 0, 0, 1, 5, 1.f) == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("index error", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_MOTOR && e.ordinal == 0);

    // negative speed
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 3, .motor = 1});
    pbd_rig_add_particle(rig2, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(40.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig2, 0, 1);
    ASSERT(pbd_rig_add_motor(rig2, 0, 1, 0, 2, -1.f) == PBD_INVALID);
    e = pbd_rig_error(rig2);
    ASSERTm("negative speed", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_MOTOR && e.ordinal == 0);

    // id already used by a particle (one id space across kinds)
    pbd_rig* rig3 = build_rig((pbd_rig_capacity){.particles = 3, .motor = 1});
    pbd_rig_add_particle(rig3, pbd_id("m"), vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(40.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig3, 0, 1);
    ASSERT(pbd_rig_add_motor(rig3, pbd_id("m"), 1, 0, 2, 1.f) == PBD_INVALID);
    e = pbd_rig_error(rig3);
    ASSERTm("cross-kind duplicate id", e.code == PBD_ERROR_DUPLICATE_ID && e.kind == PBD_KIND_MOTOR && e.ordinal == 0);

    // capacity
    pbd_rig* rig4 = build_rig((pbd_rig_capacity){.particles = 3, .motor = 1});
    pbd_rig_add_particle(rig4, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig4, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig4, 0, vset(40.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig4, 0, 1);
    ASSERT(pbd_rig_add_motor(rig4, 0, 1, 0, 2, 1.f) == 0);
    ASSERT(pbd_rig_add_motor(rig4, 0, 1, 0, 2, 1.f) == PBD_INVALID);
    e = pbd_rig_error(rig4);
    ASSERTm("capacity error", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_MOTOR && e.ordinal == 1);
    PASS();
}

TEST rig_slider_errors(void)
{
    // endpoint out of range
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .slider = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(100.f, 0.f), 0.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    ASSERT(pbd_rig_add_slider(rig, 0, 1, 5, 0.f, 1.f) == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("index error", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_SLIDER && e.ordinal == 0);

    // min > max
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 3, .slider = 1});
    pbd_rig_add_particle(rig2, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(100.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(30.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig2, 0, 1);
    ASSERT(pbd_rig_add_slider(rig2, 0, 1, 2, 1.f, 0.f) == PBD_INVALID);
    e = pbd_rig_error(rig2);
    ASSERTm("min > max", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_SLIDER && e.ordinal == 0);

    // capacity
    pbd_rig* rig3 = build_rig((pbd_rig_capacity){.particles = 3, .slider = 1});
    pbd_rig_add_particle(rig3, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(100.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(30.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig3, 0, 1);
    ASSERT(pbd_rig_add_slider(rig3, 0, 1, 2, 0.f, 1.f) == 0);
    ASSERT(pbd_rig_add_slider(rig3, 0, 1, 2, 0.f, 1.f) == PBD_INVALID);
    e = pbd_rig_error(rig3);
    ASSERTm("capacity error", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_SLIDER && e.ordinal == 1);
    PASS();
}

TEST rig_find_resolves_motors(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .motor = 2});
    pbd_rig_add_particle(rig, pbd_id("pivot"), vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(40.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    ASSERT(pbd_rig_add_motor(rig, pbd_id("m1"), 1, 0, 2, 1.f) == 0);
    ASSERT(pbd_rig_add_motor(rig, pbd_id("m2"), 1, 0, 2, 2.f) == 1);

    ASSERT(pbd_rig_find(rig, pbd_id("m1")) == 0);
    ASSERT(pbd_rig_find(rig, pbd_id("m2")) == 1);
    ASSERT(pbd_rig_find(rig, pbd_id("pivot")) == 0);
    ASSERT(pbd_rig_find(rig, pbd_id("nope")) == PBD_INVALID);
    PASS();
}

//-----------------------------------------------------------------------------
// animation

// In these tests the pose constraint has stiffness 1 with one iteration, so after
// a solve the particle sits exactly on the pose target: the particle position
// is the sampled value.

TEST clip_sample_exact_at_keys(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .pose = 1, .clips = 1, .channels = 1, .keys = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);     // root
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);    // driven
    pbd_rig_add_particle(rig, 0, vset(20.f, 0.f), 0.f, 0.f);    // pinned forward reference keeps the root frame unrotated
    pbd_rig_set_root(rig, 0, 2);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_pose(rig, 1, 1.f);
    ASSERT(pbd_rig_add_clip(rig, pbd_id("walk"), 1.f, false) == 0);
    pbd_key keys[2] = {{0.f, {5.f, 5.f}}, {1.f, {15.f, -5.f}}};
    ASSERT(pbd_rig_add_channel(rig, 1, keys, 2) == 0);
    ASSERT(pbd_rig_error(rig).code == PBD_OK);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    pbd_clip_sample(rig, 0, 0.f, 1.f, inst);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("exact value at the first key", vsimilar(parts[1].position, vset(5.f, 5.f), 1e-5f));

    pbd_clip_sample(rig, 0, 1.f, 1.f, inst);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("exact value at the last key", vsimilar(parts[1].position, vset(15.f, -5.f), 1e-5f));
    PASS();
}

TEST clip_sample_linear_run_stays_linear(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 1, .channels = 1, .keys = 4});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_pose(rig, 1, 1.f);
    pbd_rig_add_clip(rig, 0, 1.f, false);
    pbd_key keys[4] = {{0.f, {10.f, 0.f}}, {0.25f, {20.f, 0.f}}, {0.5f, {30.f, 0.f}}, {0.75f, {40.f, 0.f}}};
    pbd_rig_add_channel(rig, 1, keys, 4);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    pbd_clip_sample(rig, 0, 0.375f, 1.f, inst);    // midpoint of the 20 -> 30 segment
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("equally spaced linear keys interpolate linearly", vsimilar(parts[1].position, vset(25.f, 0.f), 1e-4f));
    PASS();
}

TEST clip_sample_loop_wraps_and_nonloop_clamps(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 2, .channels = 2, .keys = 4});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_pose(rig, 1, 1.f);
    ASSERT(pbd_rig_add_clip(rig, 0, 1.f, true) == 0);
    pbd_key keys[2] = {{0.f, {0.f, 0.f}}, {1.f, {10.f, 0.f}}};
    pbd_rig_add_channel(rig, 1, keys, 2);    // channels go to the last added clip
    ASSERT(pbd_rig_add_clip(rig, 0, 1.f, false) == 1);
    pbd_rig_add_channel(rig, 1, keys, 2);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    pbd_clip_sample(rig, 0, 1.5f, 1.f, inst);    // wraps to 0.5
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("looping clip wraps time", vsimilar(parts[1].position, vset(5.f, 0.f), 1e-5f));

    pbd_clip_sample(rig, 0, 2.75f, 1.f, inst);   // wraps to 0.75
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("wraps over several cycles", vsimilar(parts[1].position, vset(7.5f, 0.f), 1e-5f));

    pbd_clip_sample(rig, 1, 5.f, 1.f, inst);     // clamps to the end
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("non-looping clip clamps to duration", vsimilar(parts[1].position, vset(10.f, 0.f), 1e-5f));

    pbd_clip_sample(rig, 1, -2.f, 1.f, inst);    // clamps to the start
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("non-looping clip clamps to zero", vsimilar(parts[1].position, vset(0.f, 0.f), 1e-5f));
    PASS();
}

TEST clip_sample_weight_blending(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 2, .channels = 2, .keys = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_pose(rig, 1, 1.f);
    pbd_rig_add_clip(rig, 0, 1.f, false);
    pbd_key open[1] = {{0.f, {20.f, 0.f}}};
    pbd_key closed[1] = {{0.f, {0.f, 0.f}}};
    pbd_rig_add_channel(rig, 1, open, 1);    // -> clip 0
    pbd_rig_add_clip(rig, 0, 1.f, false);
    pbd_rig_add_channel(rig, 1, closed, 1);  // -> clip 1

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    pbd_clip_sample(rig, 0, 0.f, 0.f, inst);    // weight 0: the target is untouched
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("weight 0 leaves the rest target", vsimilar(parts[1].position, vset(10.f, 0.f), 1e-5f));

    pbd_clip_sample(rig, 0, 0.f, 0.5f, inst);   // halfway from rest (10,0) to (20,0)
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("weight 0.5 blends halfway", vsimilar(parts[1].position, vset(15.f, 0.f), 1e-5f));

    pbd_clip_sample(rig, 0, 0.f, 1.f, inst);    // fully open
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("weight 1 takes the sampled value", vsimilar(parts[1].position, vset(20.f, 0.f), 1e-5f));

    pbd_clip_sample(rig, 1, 0.f, 0.5f, inst);   // crossfade toward the closed clip: (20,0) -> (0,0) at weight 0.5
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    ASSERTm("layering order is call order", vsimilar(parts[1].position, vset(10.f, 0.f), 1e-5f));
    PASS();
}

TEST rig_clip_errors(void)
{
    // duration <= 0
    pbd_rig* rig = build_rig((pbd_rig_capacity){.clips = 1});
    ASSERT(pbd_rig_add_clip(rig, 0, 0.f, false) == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("zero duration", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_CLIP && e.ordinal == 0);

    // id already used by a particle (one id space across kinds)
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 1, .clips = 1});
    pbd_rig_add_particle(rig2, pbd_id("walk"), vset(0.f, 0.f), 1.f, 0.f);
    ASSERT(pbd_rig_add_clip(rig2, pbd_id("walk"), 1.f, false) == PBD_INVALID);
    e = pbd_rig_error(rig2);
    ASSERTm("cross-kind duplicate id", e.code == PBD_ERROR_DUPLICATE_ID && e.kind == PBD_KIND_CLIP && e.ordinal == 0);

    // capacity
    pbd_rig* rig3 = build_rig((pbd_rig_capacity){.clips = 1});
    ASSERT(pbd_rig_add_clip(rig3, 0, 1.f, false) == 0);
    ASSERT(pbd_rig_add_clip(rig3, 0, 1.f, false) == PBD_INVALID);
    e = pbd_rig_error(rig3);
    ASSERTm("capacity error", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_CLIP && e.ordinal == 1);
    PASS();
}

TEST rig_channel_errors(void)
{
    // channel before any clip
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .channels = 1, .keys = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_add_pose(rig, 1, 1.f);
    pbd_key keys[1] = {{0.f, {5.f, 0.f}}};
    ASSERT(pbd_rig_add_channel(rig, 1, keys, 1) == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("no clip to add to", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_CHANNEL && e.ordinal == 0);

    // particle without a pose constraint
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 2, .clips = 1, .channels = 1, .keys = 1});
    pbd_rig_add_particle(rig2, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig2, 0, 1);
    pbd_rig_add_clip(rig2, 0, 1.f, false);
    ASSERT(pbd_rig_add_channel(rig2, 1, keys, 1) == PBD_INVALID);
    e = pbd_rig_error(rig2);
    ASSERTm("particle has no pose constraint", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_CHANNEL && e.ordinal == 0);

    // no keys
    pbd_rig* rig_nokeys = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 1, .channels = 1, .keys = 2});
    pbd_rig_add_particle(rig_nokeys, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig_nokeys, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig_nokeys, 0, 1);
    pbd_rig_add_pose(rig_nokeys, 1, 1.f);
    pbd_rig_add_clip(rig_nokeys, 0, 1.f, false);
    ASSERT(pbd_rig_add_channel(rig_nokeys, 1, keys, 0) == PBD_INVALID);
    e = pbd_rig_error(rig_nokeys);
    ASSERTm("no keys", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_CHANNEL && e.ordinal == 0);

    // non-increasing times
    pbd_rig* rig3 = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 1, .channels = 1, .keys = 2});
    pbd_rig_add_particle(rig3, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig3, 0, 1);
    pbd_rig_add_pose(rig3, 1, 1.f);
    pbd_rig_add_clip(rig3, 0, 1.f, false);
    pbd_key bad[2] = {{0.5f, {0.f, 0.f}}, {0.25f, {0.f, 0.f}}};
    ASSERT(pbd_rig_add_channel(rig3, 1, bad, 2) == PBD_INVALID);
    e = pbd_rig_error(rig3);
    ASSERTm("non-increasing times", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_CHANNEL && e.ordinal == 0);

    // key time outside [0, duration]
    pbd_rig* rig4 = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 1, .channels = 1, .keys = 2});
    pbd_rig_add_particle(rig4, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig4, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig4, 0, 1);
    pbd_rig_add_pose(rig4, 1, 1.f);
    pbd_rig_add_clip(rig4, 0, 1.f, false);
    pbd_key late[1] = {{2.f, {0.f, 0.f}}};
    ASSERT(pbd_rig_add_channel(rig4, 1, late, 1) == PBD_INVALID);
    e = pbd_rig_error(rig4);
    ASSERTm("key outside the clip duration", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_CHANNEL && e.ordinal == 0);

    // key capacity
    pbd_rig* rig5 = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 1, .channels = 1, .keys = 1});
    pbd_rig_add_particle(rig5, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig5, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig5, 0, 1);
    pbd_rig_add_pose(rig5, 1, 1.f);
    pbd_rig_add_clip(rig5, 0, 1.f, false);
    pbd_key two[2] = {{0.f, {0.f, 0.f}}, {1.f, {10.f, 0.f}}};
    ASSERT(pbd_rig_add_channel(rig5, 1, two, 2) == PBD_INVALID);
    e = pbd_rig_error(rig5);
    ASSERTm("keys overflow the capacity", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_CHANNEL && e.ordinal == 0);

    // channel capacity
    pbd_rig* rig6 = build_rig((pbd_rig_capacity){.particles = 2, .pose = 1, .clips = 1, .channels = 1, .keys = 4});
    pbd_rig_add_particle(rig6, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig6, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig6, 0, 1);
    pbd_rig_add_pose(rig6, 1, 1.f);
    pbd_rig_add_clip(rig6, 0, 1.f, false);
    ASSERT(pbd_rig_add_channel(rig6, 1, keys, 1) == 0);
    ASSERT(pbd_rig_add_channel(rig6, 1, keys, 1) == PBD_INVALID);
    e = pbd_rig_error(rig6);
    ASSERTm("channel capacity", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_CHANNEL && e.ordinal == 1);
    PASS();
}

TEST rig_find_resolves_clips(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 1, .clips = 2});
    pbd_rig_add_particle(rig, pbd_id("body"), vset(0.f, 0.f), 1.f, 0.f);
    ASSERT(pbd_rig_add_clip(rig, pbd_id("walk"), 1.f, true) == 0);
    ASSERT(pbd_rig_add_clip(rig, pbd_id("lunge"), 0.5f, false) == 1);

    ASSERT(pbd_rig_find(rig, pbd_id("walk")) == 0);
    ASSERT(pbd_rig_find(rig, pbd_id("lunge")) == 1);
    ASSERT(pbd_rig_find(rig, pbd_id("body")) == 0);
    ASSERT(pbd_rig_find(rig, pbd_id("nope")) == PBD_INVALID);
    PASS();
}

//-----------------------------------------------------------------------------
// builder errors

TEST rig_error_capacity(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 1});
    uint32_t a = pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    uint32_t b = pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    uint32_t d = pbd_rig_add_distance(rig, 0, 0, 1.f, 1.f, 1.f);

    ASSERT(a == 0);
    ASSERT(b == PBD_INVALID);
    ASSERT(d == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("capacity error", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_PARTICLE && e.ordinal == 1);
    ASSERTm("sticky: rig unchanged", pbd_rig_num_particles(rig) == 1);
    PASS();
}

TEST rig_error_duplicate_id(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2});
    uint32_t id = pbd_id("a");
    pbd_rig_add_particle(rig, id, vset(0.f, 0.f), 1.f, 0.f);
    uint32_t b = pbd_rig_add_particle(rig, id, vset(1.f, 0.f), 1.f, 0.f);

    ASSERT(b == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("duplicate id error", e.code == PBD_ERROR_DUPLICATE_ID && e.kind == PBD_KIND_PARTICLE && e.ordinal == 1);
    PASS();
}

TEST rig_error_index(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 1, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    uint32_t d = pbd_rig_add_distance(rig, 0, 5, 1.f, 1.f, 1.f);

    ASSERT(d == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("index error", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_DISTANCE && e.ordinal == 0);
    PASS();
}

TEST rig_error_value(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1, .pose = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    uint32_t d = pbd_rig_add_distance(rig, 0, 1, 5.f, 1.f, 1.f);   // min > max
    ASSERT(d == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("min > max", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_DISTANCE && e.ordinal == 0);

    // fresh rig: second pose constraint on one particle
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 2, .pose = 2});
    pbd_rig_add_particle(rig2, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig2, 0, 1);
    ASSERT(pbd_rig_add_pose(rig2, 0, 0.5f) == 0);
    ASSERT(pbd_rig_add_pose(rig2, 0, 0.5f) == PBD_INVALID);
    pbd_error e2 = pbd_rig_error(rig2);
    ASSERTm("duplicate pose", e2.code == PBD_ERROR_VALUE && e2.kind == PBD_KIND_POSE && e2.ordinal == 1);
    PASS();
}

TEST rig_error_root(void)
{
    // invalid indices
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 5);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("invalid root index", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_RIG);

    // same particle for position and forward
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 1});
    pbd_rig_add_particle(rig2, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig2, 0, 0);
    e = pbd_rig_error(rig2);
    ASSERTm("degenerate root", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_RIG);

    // never set
    pbd_rig* rig3 = build_rig((pbd_rig_capacity){.particles = 2});
    pbd_rig_add_particle(rig3, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(1.f, 0.f), 1.f, 0.f);
    e = pbd_rig_error(rig3);
    ASSERTm("root not set is a live error", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_RIG);
    PASS();
}

TEST rig_error_sticky_keeps_first(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_distance(rig, 0, 1, 5.f, 1.f, 1.f);       // VALUE, distance #0
    pbd_rig_add_distance(rig, 0, 9, 1.f, 1.f, 1.f);       // INDEX, ignored: error is sticky

    pbd_error e = pbd_rig_error(rig);
    ASSERTm("first error kept", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_DISTANCE && e.ordinal == 0);
    PASS();
}

//-----------------------------------------------------------------------------
// ids and find

TEST rig_find_resolves_ids(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3});
    pbd_rig_add_particle(rig, pbd_id("head"), vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, pbd_id("tail"), vset(2.f, 0.f), 1.f, 0.f);

    ASSERT(pbd_rig_find(rig, pbd_id("head")) == 0);
    ASSERT(pbd_rig_find(rig, pbd_id("tail")) == 2);
    ASSERT(pbd_rig_find(rig, pbd_id("nope")) == PBD_INVALID);
    ASSERT(pbd_rig_find(rig, 0) == PBD_INVALID);
    PASS();
}

//-----------------------------------------------------------------------------
// instancing

TEST instance_rest_pose_transformed(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(20.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);

    pbd_instance* inst = pbd_instance_init(rig, (pbd_transform){.position = vset(100.f, 200.f), .rotation = (float)M_PI_2},
                                           malloc(pbd_instance_size(rig)));
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("p0 at transform origin", vsimilar(parts[0].position, vset(100.f, 200.f), 1e-5f));
    ASSERTm("p1 rotated +y", vsimilar(parts[1].position, vset(100.f, 210.f), 1e-5f));
    ASSERTm("p2 rotated +y", vsimilar(parts[2].position, vset(100.f, 220.f), 1e-5f));
    PASS();
}

TEST instance_root_frame_recovered(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(5.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);

    pbd_instance* inst = pbd_instance_init(rig, (pbd_transform){.position = vset(30.f, -40.f), .rotation = (float)M_PI},
                                           malloc(pbd_instance_size(rig)));
    pbd_frame root = pbd_instance_root(rig, inst);

    ASSERTm("root position", vsimilar(root.position, vset(30.f, -40.f), 1e-5f));
    ASSERTm("root forward rotated 180", vsimilar(root.forward, vset(-1.f, 0.f), 1e-5f));
    PASS();
}

TEST instance_memcpy_is_position_independent(void)
{
    // a live instance moved to a new buffer (swap-to-last delete) keeps behaving identically
    pbd_rig* rig = pose_rig();
    uint32_t size = pbd_instance_size(rig);
    uint8_t* buf1 = malloc(size);
    uint8_t* buf2 = malloc(size);
    pbd_instance* a = pbd_instance_init(rig, (pbd_transform){.position = vset(0.f, 0.f), .rotation = 0.f}, buf1);
    pbd_instance* b = pbd_instance_init(rig, (pbd_transform){.position = vset(0.f, 0.f), .rotation = 0.f}, buf2);

    // run 5 frames on a, then move it to buf2's slot... simplest: memcpy the live state
    for (int f = 0; f < 5; ++f)
    {
        pbd_instance_set_target(rig, a, 2, vset(10.f + (float)f * 2.f, (float)f));
        pbd_instance_solve(rig, a, 1.f / 60.f, NULL, NULL);
    }
    memcpy(buf2, buf1, size);   // "swap-to-last delete" move

    for (int f = 5; f < 10; ++f)
    {
        pbd_instance_set_target(rig, a, 2, vset(10.f + (float)f * 2.f, (float)f));
        pbd_instance_set_target(rig, b, 2, vset(10.f + (float)f * 2.f, (float)f));
        pbd_instance_solve(rig, a, 1.f / 60.f, NULL, NULL);
        pbd_instance_solve(rig, b, 1.f / 60.f, NULL, NULL);
    }

    pbd_particle* pa = pbd_instance_particles(rig, a);
    pbd_particle* pb = pbd_instance_particles(rig, b);
    ASSERTm("moved instance gives the same result", vsimilar(pa[2].position, pb[2].position, 1e-6f));
    PASS();
}

TEST rig_bytes_unchanged_after_frame(void)
{
    pbd_rig* rig = pose_rig();
    uint32_t rig_size = pbd_rig_size(&(pbd_rig_capacity){.particles = 3, .pose = 1});
    uint8_t* snapshot = malloc(rig_size);
    memcpy(snapshot, rig, rig_size);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_target(rig, inst, 2, vset(30.f, 0.f));
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);

    ASSERTm("rig is read-only at runtime", memcmp(snapshot, rig, rig_size) == 0);
    PASS();
}

//-----------------------------------------------------------------------------
// frame-rate independence

// particle 2 of pose_rig() is pulled toward a fixed target; after 0.1 s the
// remaining displacement fraction must be (1 - 0.5)^6 regardless of Hz / iterations
static float pose_spring_final_x(float dt, uint32_t iterations, uint32_t num_steps)
{
    pbd_rig_capacity cap = {.particles = 3, .pose = 1};
    pbd_rig* rig = build_rig(cap);
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(1.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, iterations, 0.f);
    pbd_rig_add_pose(rig, 2, 0.5f);

    pbd_instance* inst = new_instance(rig);
    pbd_instance_set_target(rig, inst, 2, vset(110.f, 0.f));   // 100 units from rest
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    for (uint32_t s = 0; s < num_steps; ++s)
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
    return parts[2].position.x;
}

TEST frame_rate_pose_spring_independent(void)
{
    // 0.1 s = 6 authored frames: remaining fraction (0.5)^6 ~= 0.015625
    float expected = 10.f + 100.f * (1.f - 0.015625f);
    float r30 = pose_spring_final_x(1.f / 30.f, 1, 3);
    float r60 = pose_spring_final_x(1.f / 60.f, 1, 6);
    float r120 = pose_spring_final_x(1.f / 120.f, 1, 12);
    float r60i2 = pose_spring_final_x(1.f / 60.f, 2, 6);
    float r60i8 = pose_spring_final_x(1.f / 60.f, 8, 6);

    ASSERTm("30 Hz", fabsf(r30 - expected) < 1e-3f);
    ASSERTm("60 Hz", fabsf(r60 - expected) < 1e-3f);
    ASSERTm("120 Hz", fabsf(r120 - expected) < 1e-3f);
    ASSERTm("60 Hz, 2 iterations", fabsf(r60i2 - expected) < 1e-3f);
    ASSERTm("60 Hz, 8 iterations", fabsf(r60i8 - expected) < 1e-3f);
    PASS();
}

//-----------------------------------------------------------------------------
// substepping

// pinned p0 dragged +X by the game; soft distance [5,5] (k = 0.5 at 60 Hz) on p1.
// Same total path at 30 Hz (substepped) and 120 Hz (no substeps needed) must end close.
static float drag_final_x(float dt, uint32_t num_frames, float per_frame, float substep_distance)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .distance = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);   // pinned driver
    pbd_rig_add_particle(rig, 0, vset(5.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, substep_distance);
    pbd_rig_add_distance(rig, 0, 1, 5.f, 5.f, 0.5f);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    for (uint32_t f = 0; f < num_frames; ++f)
    {
        parts[0].position.x += per_frame;
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
    }
    return parts[1].position.x;
}

TEST substepping_matches_high_frame_rate(void)
{
    // 200 units total: 30 frames * 6.667 @30 Hz with substep distance 2
    //                       vs 120 frames * 1.667 @120 Hz, no substepping needed
    float slow = drag_final_x(1.f / 30.f, 30, 200.f / 30.f, 2.f);
    float fast = drag_final_x(1.f / 120.f, 120, 200.f / 120.f, 0.f);

    ASSERTm("substepped 30 Hz tracks un-substepped 120 Hz", fabsf(slow - fast) < 0.5f);
    // and the soft constraint visibly lagged: p1 is not at p0 + 5
    ASSERTm("soft constraint lags", slow < 200.f + 5.f - 0.5f);
    PASS();
}

//-----------------------------------------------------------------------------
// iteration hook

typedef struct hook_state
{
    uint32_t calls;
    float push;
} hook_state;

static void hook_push(void* user, pbd_particle* particles, const float* radii, uint32_t num_particles)
{
    hook_state* hs = user;
    (void)radii;
    hs->calls++;
    for (uint32_t i = 0; i < num_particles; ++i)
        if (particles[i].inv_mass > 0.f)
            particles[i].position.x += hs->push;
}

TEST hook_called_per_iteration_and_moves_particles(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 4, 0.f);

    pbd_instance* inst = new_instance(rig);
    hook_state hs = {.calls = 0, .push = 0.5f};
    pbd_instance_solve(rig, inst, 1.f / 60.f, hook_push, &hs);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    ASSERTm("called once per iteration", hs.calls == 4);
    ASSERTm("hook displacement accumulated", vsimilar(parts[0].position, vset(2.f, 0.f), 1e-5f));
    ASSERTm("all free particles moved", vsimilar(parts[1].position, vset(12.f, 0.f), 1e-5f));
    PASS();
}

TEST hook_null_changes_nothing(void)
{
    pbd_rig* rig = pose_rig();
    pbd_instance* inst = new_instance(rig);
    pbd_instance_solve(rig, inst, 1.f / 60.f, NULL, NULL);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    // pose constraint at stiffness 0.5 pulled p2 halfway to its rest target: no move at rest
    ASSERTm("rest pose stable with NULL hook", vsimilar(parts[2].position, vset(10.f, 0.f), 1e-6f));
    PASS();
}

//-----------------------------------------------------------------------------
// skinning

TEST skin_attachment_rest_position(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    ASSERT(pbd_rig_add_attachment(rig, pbd_id("hook"), 0, 1, 0.5f, 3.f) == 0);
    ASSERT(pbd_rig_add_attachment(rig, 0, 0, 1, 0.f, -2.f) == 1);
    ASSERT(pbd_rig_error(rig).code == PBD_OK);

    ASSERT(pbd_skin_num_points(rig) == 4);
    pbd_instance* inst = new_instance(rig);
    pbd_vec2 pts[4];
    pbd_skin_evaluate(rig, inst, pts);

    ASSERTm("particles come first", vsimilar(pts[0], vset(0.f, 0.f), 1e-6f) && vsimilar(pts[1], vset(10.f, 0.f), 1e-6f));
    ASSERTm("lerp(a, b, t) + normal(a->b) * offset", vsimilar(pts[2], vset(5.f, 3.f), 1e-6f));
    ASSERTm("negative offset goes the other side", vsimilar(pts[3], vset(0.f, -2.f), 1e-6f));
    PASS();
}

TEST skin_attachment_follows_bone_rotation_and_stretch(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 0.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_attachment(rig, pbd_id("hook"), 0, 1, 0.25f, 2.f);

    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);

    // game drives the bone end +90 deg and stretches it from 10 to 12
    parts[1].position = vset(0.f, 12.f);

    pbd_vec2 pts[3];
    pbd_skin_evaluate(rig, inst, pts);
    ASSERTm("point tracks the moved bone", vsimilar(pts[2], vset(-2.f, 3.f), 1e-6f));
    PASS();
}

TEST skin_attachment_coincident_bone_no_nan(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 1});
    pbd_rig_add_particle(rig, 0, vset(5.f, 5.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(5.f, 5.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_attachment(rig, 0, 0, 1, 0.5f, 3.f);

    pbd_instance* inst = new_instance(rig);
    pbd_vec2 pts[3];
    pbd_skin_evaluate(rig, inst, pts);
    ASSERTm("falls back to the bone point", vsimilar(pts[2], vset(5.f, 5.f), 1e-6f));
    PASS();
}

TEST rig_attachment_errors(void)
{
    // bone endpoint out of range
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 1});
    pbd_rig_add_particle(rig, pbd_id("a"), vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    ASSERT(pbd_rig_add_attachment(rig, 0, 0, 5, 0.f, 0.f) == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("index error", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_ATTACHMENT && e.ordinal == 0);

    // id already used by a particle (one id space across kinds)
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 1});
    pbd_rig_add_particle(rig2, pbd_id("a"), vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(10.f, 0.f), 1.f, 0.f);
    ASSERT(pbd_rig_add_attachment(rig2, pbd_id("a"), 0, 1, 0.f, 0.f) == PBD_INVALID);
    e = pbd_rig_error(rig2);
    ASSERTm("cross-kind duplicate id", e.code == PBD_ERROR_DUPLICATE_ID && e.kind == PBD_KIND_ATTACHMENT && e.ordinal == 0);

    // id already used by another attachment
    pbd_rig* rig3 = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 2});
    pbd_rig_add_particle(rig3, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig3, 0, 1);
    ASSERT(pbd_rig_add_attachment(rig3, pbd_id("a"), 0, 1, 0.f, 0.f) == 0);
    ASSERT(pbd_rig_add_attachment(rig3, pbd_id("a"), 0, 1, 0.f, 0.f) == PBD_INVALID);
    e = pbd_rig_error(rig3);
    ASSERTm("duplicate attachment id", e.code == PBD_ERROR_DUPLICATE_ID && e.kind == PBD_KIND_ATTACHMENT && e.ordinal == 1);

    // capacity
    pbd_rig* rig4 = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 1});
    pbd_rig_add_particle(rig4, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig4, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig4, 0, 1);
    ASSERT(pbd_rig_add_attachment(rig4, 0, 0, 1, 0.f, 0.f) == 0);
    ASSERT(pbd_rig_add_attachment(rig4, 0, 0, 1, 0.f, 0.f) == PBD_INVALID);
    e = pbd_rig_error(rig4);
    ASSERTm("capacity error", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_ATTACHMENT && e.ordinal == 1);
    PASS();
}

TEST rig_find_resolves_attachments(void)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 2, .attachments = 2});
    pbd_rig_add_particle(rig, pbd_id("head"), vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    ASSERT(pbd_rig_add_attachment(rig, pbd_id("hook"), 0, 1, 0.5f, 3.f) == 0);
    ASSERT(pbd_rig_add_attachment(rig, pbd_id("eye"), 0, 1, 0.5f, -3.f) == 1);

    ASSERT(pbd_rig_find(rig, pbd_id("hook")) == 0);
    ASSERT(pbd_rig_find(rig, pbd_id("eye")) == 1);
    ASSERT(pbd_rig_find(rig, pbd_id("head")) == 0);
    ASSERT(pbd_rig_find(rig, pbd_id("nope")) == PBD_INVALID);
    PASS();
}

//-----------------------------------------------------------------------------
// gait

// constraint-free rig, so only the gait moves anything: root (0) at the origin facing +x,
// forward (1) at (10, 0); leg 0 hip/knee/foot at (0, 6)/(0, 9)/(0, 12), leg 1 mirrored
// below. feet are authored with pose stiffness 0, so the gait owns them
static pbd_rig* gait_rig(float duration)
{
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 8, .pose = 2, .legs = 2});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 6.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 9.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, 12.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, -6.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, -9.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(0.f, -12.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    pbd_rig_set_solver(rig, 1, 0.f);
    pbd_rig_add_pose(rig, 4, 0.f);
    pbd_rig_add_pose(rig, 7, 0.f);
    pbd_rig_add_leg(rig, 2, 3, 4, 10.f, duration, 0);
    pbd_rig_add_leg(rig, 5, 6, 7, 10.f, duration, 1);
    return rig;
}

TEST gait_planted_foot_holds_below_threshold(void)
{
    pbd_rig* rig = gait_rig(0.1f);
    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    pbd_footfall events[8];
    float dt = 1.f / 60.f;

    // the root creeps +5 then +4: foot 0's ideal drifts 5 and 9 units, both under the 10 threshold
    parts[0].position.x += 5.f;
    ASSERTm("no event below threshold", pbd_gait_update(rig, inst, dt, events, 8) == 0);
    pbd_instance_solve(rig, inst, dt, NULL, NULL);
    parts[0].position.x += 4.f;
    ASSERTm("no event below threshold", pbd_gait_update(rig, inst, dt, events, 8) == 0);
    pbd_instance_solve(rig, inst, dt, NULL, NULL);

    ASSERTm("foot stays where it was planted", vsimilar(parts[4].position, vset(0.f, 12.f), 1e-6f));
    ASSERTm("foot stays pinned", parts[4].inv_mass == 0.f);
    PASS();
}

TEST gait_steps_ahead_of_rest_at_constant_speed(void)
{
    // dt/duration = 0.25 is exact in binary, so the step timeline is frame-exact
    pbd_rig* rig = gait_rig(1.0f);
    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    pbd_footfall events[8];
    uint32_t total_events = 0;
    float dt = 0.25f;

    // the root walks +2 per frame (8 u/s); foot 0's ideal drifts 2 per frame and crosses the
    // threshold at frame 6, when the ideal is at (12, 12) and the target is (12 + 8*1, 12)
    for (uint32_t frame = 0; frame < 12; ++frame)
    {
        parts[0].position.x += 2.f;
        parts[1].position.x += 2.f;    // keep the forward marker rigid with the root
        total_events += pbd_gait_update(rig, inst, dt, events, 8);
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
    }

    ASSERTm("one footfall per step", total_events == 1);
    ASSERTm("footfall carries the landing point", events[0].leg == 0 && vsimilar(events[0].position, vset(20.f, 12.f), 1e-6f));
    ASSERTm("foot lands ahead of its rest position", vsimilar(parts[4].position, vset(20.f, 12.f), 1e-6f));
    ASSERTm("foot is pinned after landing", parts[4].inv_mass == 0.f);
    PASS();
}

TEST gait_groups_alternate_one_at_a_time(void)
{
    // dt/duration = 0.25 is exact in binary, so the step timeline is frame-exact
    pbd_rig* rig = gait_rig(1.0f);
    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    pbd_footfall events[8];
    pbd_footfall all_events[8];
    uint32_t total_events = 0;
    float dt = 0.25f;

    // both feet drift in lockstep, but group 1 must wait while group 0 is mid-step
    for (uint32_t frame = 0; frame < 14; ++frame)
    {
        parts[0].position.x += 2.f;
        parts[1].position.x += 2.f;    // keep the forward marker rigid with the root
        uint32_t n = pbd_gait_update(rig, inst, dt, events, 8);
        for (uint32_t e = 0; e < n; ++e)
            all_events[total_events++] = events[e];
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
        if (frame < 10)
            ASSERTm("deferred group's foot stays planted", vsimilar(parts[7].position, vset(0.f, -12.f), 1e-6f));
    }

    // group 0 lands at (20, 12) on frame 10, then group 1 steps to (28, -12) and lands on frame 14
    ASSERTm("one event per group's step", total_events == 2);
    ASSERTm("group 0 lands first", all_events[0].leg == 0 && vsimilar(all_events[0].position, vset(20.f, 12.f), 1e-6f));
    ASSERTm("group 1 lands second", all_events[1].leg == 1 && vsimilar(all_events[1].position, vset(28.f, -12.f), 1e-6f));
    ASSERTm("both feet pinned at the end", parts[4].inv_mass == 0.f && parts[7].inv_mass == 0.f);
    PASS();
}

TEST gait_releases_animated_foot_and_replants(void)
{
    pbd_rig* rig = gait_rig(0.1f);
    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    pbd_footfall events[8];
    uint32_t leg0_events = 0, leg1_events = 0;
    float dt = 1.f / 60.f;

    // the game animates foot 0 through its pose target (60 units above the body) while the
    // body walks +2 per frame: the gait releases foot 0 and the other leg keeps stepping
    for (uint32_t frame = 0; frame < 20; ++frame)
    {
        parts[0].position.x += 2.f;
        parts[1].position.x += 2.f;
        pbd_instance_set_target(rig, inst, 4, vset(parts[0].position.x, 60.f));
        pbd_instance_set_stiffness(rig, inst, 4, 0.6f);
        uint32_t n = pbd_gait_update(rig, inst, dt, events, 8);
        for (uint32_t e = 0; e < n; ++e)
            if (events[e].leg == 0)
                leg0_events++;
            else
                leg1_events++;
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
    }

    ASSERTm("released foot keeps its rest mass", parts[4].inv_mass == 1.f);
    ASSERTm("pose target pulls the released foot up", parts[4].position.y > 30.f);
    ASSERTm("the other leg stepped while foot 0 was released", leg1_events >= 1);

    // stiffness back to 0: the gait plants foot 0 where it stands, then steps it back to the
    // ideal (the root has stopped, so the velocity decays to 0 and the last target is the ideal)
    pbd_instance_set_stiffness(rig, inst, 4, 0.f);
    for (uint32_t frame = 0; frame < 30; ++frame)
    {
        uint32_t n = pbd_gait_update(rig, inst, dt, events, 8);
        for (uint32_t e = 0; e < n; ++e)
            if (events[e].leg == 0)
                leg0_events++;
            else
                leg1_events++;
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
    }

    ASSERTm("foot is pinned again", parts[4].inv_mass == 0.f);
    ASSERTm("one footfall for the return step", leg0_events == 1);
    ASSERTm("foot returns to its ideal", vsimilar(parts[4].position, vset(parts[0].position.x, 12.f), 0.5f));
    PASS();
}

TEST rig_leg_errors(void)
{
    // foot out of range
    pbd_rig* rig = build_rig((pbd_rig_capacity){.particles = 3, .legs = 1});
    pbd_rig_add_particle(rig, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig, 0, vset(20.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig, 0, 1);
    ASSERT(pbd_rig_add_leg(rig, 0, 1, 5, 10.f, 0.1f, 0) == PBD_INVALID);
    pbd_error e = pbd_rig_error(rig);
    ASSERTm("index error", e.code == PBD_ERROR_INDEX && e.kind == PBD_KIND_LEG && e.ordinal == 0);

    // negative threshold
    pbd_rig* rig2 = build_rig((pbd_rig_capacity){.particles = 3, .legs = 1});
    pbd_rig_add_particle(rig2, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig2, 0, vset(20.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig2, 0, 1);
    ASSERT(pbd_rig_add_leg(rig2, 0, 1, 2, -1.f, 0.1f, 0) == PBD_INVALID);
    e = pbd_rig_error(rig2);
    ASSERTm("negative threshold", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_LEG && e.ordinal == 0);

    // zero duration
    pbd_rig* rig3 = build_rig((pbd_rig_capacity){.particles = 3, .legs = 1});
    pbd_rig_add_particle(rig3, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig3, 0, vset(20.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig3, 0, 1);
    ASSERT(pbd_rig_add_leg(rig3, 0, 1, 2, 10.f, 0.f, 0) == PBD_INVALID);
    e = pbd_rig_error(rig3);
    ASSERTm("zero duration", e.code == PBD_ERROR_VALUE && e.kind == PBD_KIND_LEG && e.ordinal == 0);

    // capacity
    pbd_rig* rig4 = build_rig((pbd_rig_capacity){.particles = 3, .legs = 1});
    pbd_rig_add_particle(rig4, 0, vset(0.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig4, 0, vset(10.f, 0.f), 1.f, 0.f);
    pbd_rig_add_particle(rig4, 0, vset(20.f, 0.f), 1.f, 0.f);
    pbd_rig_set_root(rig4, 0, 1);
    ASSERT(pbd_rig_add_leg(rig4, 0, 1, 2, 10.f, 0.1f, 0) == 0);
    ASSERT(pbd_rig_add_leg(rig4, 0, 1, 2, 10.f, 0.1f, 0) == PBD_INVALID);
    e = pbd_rig_error(rig4);
    ASSERTm("capacity error", e.code == PBD_ERROR_CAPACITY && e.kind == PBD_KIND_LEG && e.ordinal == 1);
    PASS();
}

//-----------------------------------------------------------------------------
// lizard (plan milestone 6: the reference creature built and driven end-to-end)

// rest pose in rig-local space: shoulder (root) at the origin, facing +x (neck); left is +y
#define LIZARD_BODY_COUNT (11)
enum { HEAD, NECK, SHOULDER, SPINE, PELVIS, TAIL_TIP = LIZARD_BODY_COUNT - 1 };
static const float lizard_body_x[LIZARD_BODY_COUNT] = {40.f, 20.f, 0.f, -20.f, -40.f, -55.f, -70.f, -85.f, -100.f, -115.f, -130.f};
static const float lizard_body_radius[LIZARD_BODY_COUNT] = {9.f, 7.f, 10.f, 11.f, 10.f, 7.f, 6.f, 5.f, 4.f, 3.f, 2.f};

static void lizard_add_leg(pbd_rig* rig, const uint32_t* body, uint32_t girdle, uint32_t foot_id, float side, float knee_dx, uint32_t group)
{
    pbd_vec2 front_pos = vset(lizard_body_x[girdle - 1], 0.f);
    pbd_vec2 hip_pos = vset(lizard_body_x[girdle], 8.f * side);
    pbd_vec2 knee_pos = vset(lizard_body_x[girdle] + knee_dx, 20.f * side);
    pbd_vec2 foot_pos = vset(lizard_body_x[girdle], 30.f * side);

    uint32_t hip = pbd_rig_add_particle(rig, 0, hip_pos, 1.f, 3.f);
    uint32_t knee = pbd_rig_add_particle(rig, 0, knee_pos, 1.f, 2.f);
    uint32_t foot = pbd_rig_add_particle(rig, foot_id, foot_pos, 1.f, 3.f);

    // the hip is tied to two body particles, so it turns with the girdle
    pbd_rig_add_distance(rig, hip, body[girdle], 8.f, 8.f, 1.f);
    pbd_rig_add_distance(rig, hip, body[girdle - 1], vdist(hip_pos, front_pos), vdist(hip_pos, front_pos), 1.f);

    pbd_rig_add_ik(rig, hip, knee, foot, vdist(hip_pos, knee_pos), vdist(knee_pos, foot_pos), (side * knee_dx > 0.f) ? 1.f : -1.f);
    pbd_rig_add_pose(rig, foot, 0.f);    // feet are authored with stiffness 0: the gait owns them
    pbd_rig_add_leg(rig, hip, knee, foot, 10.f, 0.15f, group);
}

static pbd_rig* build_lizard(void)
{
    pbd_rig_capacity capacity =
    {
        .particles = 23, .distance = 18, .angle = 9, .ik = 4, .pose = 6, .legs = 4,
        .attachments = 4, .clips = 3, .channels = 3, .keys = 10,
    };
    pbd_rig* rig = build_rig(capacity);

    uint32_t body[LIZARD_BODY_COUNT];
    for (uint32_t i = 0; i < LIZARD_BODY_COUNT; ++i)
    {
        uint32_t id = (i == HEAD) ? pbd_id("head") : (i == TAIL_TIP) ? pbd_id("tail_tip") : 0;
        body[i] = pbd_rig_add_particle(rig, id, vset(lizard_body_x[i], 0.f), 1.f, lizard_body_radius[i]);
    }
    pbd_rig_set_root(rig, body[SHOULDER], body[NECK]);
    pbd_rig_set_solver(rig, 4, 4.f);    // 4 iterations, one substep per 4 units of driver motion

    // rigid spine; the tail can shrink by 10% and is soft, so it lags behind
    for (uint32_t i = 0; i + 1 < LIZARD_BODY_COUNT; ++i)
    {
        float length = lizard_body_x[i] - lizard_body_x[i + 1];
        bool tail = i >= PELVIS;
        pbd_rig_add_distance(rig, body[i], body[i + 1], tail ? length * 0.9f : length, length, tail ? 0.7f : 1.f);
    }
    for (uint32_t i = 1; i + 1 < LIZARD_BODY_COUNT; ++i)
        pbd_rig_add_angle(rig, body[i - 1], body[i], body[i + 1], 0.f, (i > PELVIS) ? 0.8f : 0.4f, 1.f, false);

    pbd_rig_add_pose(rig, body[HEAD], 0.5f);        // steered by the game through its target
    pbd_rig_add_pose(rig, body[TAIL_TIP], 0.05f);   // weak pull, animated by "sway"

    // diagonal pairs step together: front-left + rear-right, then front-right + rear-left
    lizard_add_leg(rig, body, SHOULDER, pbd_id("foot_fl"), 1.f, 10.f, 0);
    lizard_add_leg(rig, body, SHOULDER, 0, -1.f, 10.f, 1);
    lizard_add_leg(rig, body, PELVIS, 0, 1.f, -10.f, 1);
    lizard_add_leg(rig, body, PELVIS, 0, -1.f, -10.f, 0);

    pbd_rig_add_attachment(rig, pbd_id("eye_l"), body[NECK], body[HEAD], 0.8f, 4.f);
    pbd_rig_add_attachment(rig, pbd_id("eye_r"), body[NECK], body[HEAD], 0.8f, -4.f);
    pbd_rig_add_attachment(rig, pbd_id("mount_front"), body[SPINE], body[SHOULDER], 0.5f, 0.f);
    pbd_rig_add_attachment(rig, pbd_id("mount_back"), body[PELVIS], body[SPINE], 0.5f, 0.f);

    // keys are root-local: the lunge goes forward wherever the lizard faces
    pbd_rig_add_clip(rig, pbd_id("lunge"), 0.4f, false);
    pbd_rig_add_channel(rig, body[HEAD], (pbd_key[]){{0.f, {40.f, 0.f}}, {0.15f, {62.f, 0.f}}, {0.4f, {40.f, 0.f}}}, 3);

    pbd_rig_add_clip(rig, pbd_id("sway"), 1.2f, true);
    pbd_rig_add_channel(rig, body[TAIL_TIP], (pbd_key[]){{0.f, {-130.f, 0.f}}, {0.3f, {-125.f, 25.f}},
                                                         {0.9f, {-125.f, -25.f}}, {1.2f, {-130.f, 0.f}}}, 4);

    pbd_rig_add_clip(rig, pbd_id("wave"), 0.6f, true);
    pbd_rig_add_channel(rig, pbd_rig_find(rig, pbd_id("foot_fl")), (pbd_key[]){{0.f, {0.f, 30.f}}, {0.3f, {15.f, 38.f}}, {0.6f, {0.f, 30.f}}}, 3);
    return rig;
}

TEST lizard_rig_builds_and_ids_resolve(void)
{
    pbd_rig* rig = build_lizard();
    ASSERTm("rig is valid", pbd_rig_error(rig).code == PBD_OK);

    ASSERT(pbd_rig_find(rig, pbd_id("head")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("tail_tip")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("foot_fl")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("eye_l")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("eye_r")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("mount_front")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("mount_back")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("lunge")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("sway")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("wave")) != PBD_INVALID);
    ASSERT(pbd_rig_find(rig, pbd_id("nope")) == PBD_INVALID);
    PASS();
}

TEST lizard_feet_planted_then_step_while_body_moves(void)
{
    // body particles are 0..10; each leg adds hip, knee, foot, so the four feet are 13, 16, 19, 22
    pbd_rig* rig = build_lizard();
    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    pbd_footfall events[8];
    uint32_t head = pbd_rig_find(rig, pbd_id("head"));
    float dt = 1.f / 60.f;

    // rest frame: nothing drives the lizard, the feet are planted and pinned
    ASSERTm("rest frame emits no footfalls", pbd_gait_update(rig, inst, dt, events, 8) == 0);
    pbd_instance_solve(rig, inst, dt, NULL, NULL);
    ASSERTm("feet are pinned at rest", parts[13].inv_mass == 0.f && parts[16].inv_mass == 0.f && parts[19].inv_mass == 0.f && parts[22].inv_mass == 0.f);
    ASSERTm("rest pose is stable", vsimilar(parts[head].position, vset(40.f, 0.f), 1e-4f));

    // steer the head toward a fixed world point far ahead (re-issued every frame so the world
    // point stays put as the root moves); the pull relaxes as the body arrives
    uint32_t total_events = 0;
    for (uint32_t frame = 0; frame < 240; ++frame)
    {
        pbd_instance_set_target(rig, inst, head, vset(150.f, 0.f));
        total_events += pbd_gait_update(rig, inst, dt, events, 8);
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
    }

    ASSERTm("the body moved forward", parts[SHOULDER].position.x > 10.f);
    ASSERTm("feet stepped while the body moved", total_events >= 1);
    ASSERTm("a foot left its planted position", vdist(parts[13].position, vset(0.f, 30.f)) > 1.f || vdist(parts[16].position, vset(0.f, -30.f)) > 1.f ||
                                                  vdist(parts[19].position, vset(-40.f, 30.f)) > 1.f || vdist(parts[22].position, vset(-40.f, -30.f)) > 1.f);

    // constraints hold after the simulation: spine lengths within [min, max], leg IK radii close
    for (uint32_t i = 0; i + 1 < LIZARD_BODY_COUNT; ++i)
    {
        float len = vdist(parts[i].position, parts[i + 1].position);
        float max_len = lizard_body_x[i] - lizard_body_x[i + 1];
        float min_len = (i >= PELVIS) ? max_len * 0.9f : max_len;
        ASSERTm("spine segment length within limits", len >= min_len - 0.5f && len <= max_len + 0.5f);
    }
    for (uint32_t k = 0; k < 4; ++k)
    {
        pbd_particle* hip = &parts[11 + 3 * k];
        pbd_particle* knee = &parts[12 + 3 * k];
        pbd_particle* foot = &parts[13 + 3 * k];
        ASSERTm("IK keeps hip-knee radius", fabsf(vdist(hip->position, knee->position) - hypotf(10.f, 12.f)) < 0.5f);
        ASSERTm("IK keeps knee-foot radius", fabsf(vdist(knee->position, foot->position) - hypotf(10.f, 10.f)) < 0.5f);
    }
    for (uint32_t i = 1; i + 1 < LIZARD_BODY_COUNT; ++i)
        ASSERTm("spine angle within limit", particles_unsigned_angle(&parts[i - 1], &parts[i], &parts[i + 1]) <= ((i > PELVIS) ? 0.8f : 0.4f) + 0.05f);
    PASS();
}

TEST lizard_lunge_clip_moves_body_forward(void)
{
    // the spine is rigid and straight at rest, so the head's target at (62, 0) root-local cannot
    // extend the head further along +x; the pull propagates down the chain and the whole body
    // (root included) lunges forward, the soft tail absorbing the compression
    pbd_rig* rig = build_lizard();
    pbd_instance* inst = new_instance(rig);
    pbd_particle* parts = pbd_instance_particles(rig, inst);
    pbd_footfall events[8];
    uint32_t lunge = pbd_rig_find(rig, pbd_id("lunge"));
    float dt = 1.f / 60.f;

    // hold the lunge at its forward key (t = 0.15: root-local head target (62, 0))
    pbd_clip_sample(rig, lunge, 0.15f, 1.f, inst);
    for (uint32_t frame = 0; frame < 30; ++frame)
    {
        pbd_gait_update(rig, inst, dt, events, 8);
        pbd_instance_solve(rig, inst, dt, NULL, NULL);
    }

    ASSERTm("the body lunged forward", parts[SHOULDER].position.x > 2.f);
    ASSERTm("the head stays extended ahead of the root", parts[HEAD].position.x - parts[SHOULDER].position.x > 30.f);
    PASS();
}

SUITE(pbd_suite)
{
    RUN_TEST(rig_distance_max_violated);
    RUN_TEST(rig_distance_min_violated);
    RUN_TEST(rig_distance_one_pinned);
    RUN_TEST(rig_distance_coincident_particles);
    RUN_TEST(rig_angle_signed_clamped_to_max);
    RUN_TEST(rig_angle_signed_clamped_to_min);
    RUN_TEST(rig_angle_signed_straddling_seam_clamps_to_max);
    RUN_TEST(rig_angle_signed_straddling_seam_clamps_to_min);
    RUN_TEST(rig_angle_unsigned_clamped_to_max);
    RUN_TEST(rig_angle_unsigned_within_range_no_change);
    RUN_TEST(rig_distance_unequal_mass_weighting);
    RUN_TEST(rig_elbow_wrong_winding_straightens);
    RUN_TEST(rig_elbow_wrong_winding_negative_straightens);
    RUN_TEST(rig_elbow_min_angle_enforced);
    RUN_TEST(rig_ik_solves_distances);
    RUN_TEST(rig_ik_unreachable_straightens_toward_target);
    RUN_TEST(rig_ik_unreachable_too_close_straightens_toward_target);
    RUN_TEST(rig_pose_pulls_toward_target);
    RUN_TEST(rig_pose_respects_instance_stiffness);
    RUN_TEST(rig_pose_zero_stiffness_holds);
    RUN_TEST(rig_pose_target_round_trips_through_root_frame);
    RUN_TEST(rig_reset_pose_restores_rest_target);
    RUN_TEST(rig_motor_advances_at_speed);
    RUN_TEST(rig_motor_reaches_target_without_overshoot);
    RUN_TEST(rig_motor_speed_independent_of_iterations);
    RUN_TEST(rig_slider_projects_and_clamps);
    RUN_TEST(swing_door_limited_and_self_closing);
    RUN_TEST(sliding_door_stays_on_rail);
    RUN_TEST(rig_motor_errors);
    RUN_TEST(rig_slider_errors);
    RUN_TEST(rig_find_resolves_motors);
    RUN_TEST(clip_sample_exact_at_keys);
    RUN_TEST(clip_sample_linear_run_stays_linear);
    RUN_TEST(clip_sample_loop_wraps_and_nonloop_clamps);
    RUN_TEST(clip_sample_weight_blending);
    RUN_TEST(rig_clip_errors);
    RUN_TEST(rig_channel_errors);
    RUN_TEST(rig_find_resolves_clips);
    RUN_TEST(rig_error_capacity);
    RUN_TEST(rig_error_duplicate_id);
    RUN_TEST(rig_error_index);
    RUN_TEST(rig_error_value);
    RUN_TEST(rig_error_root);
    RUN_TEST(rig_error_sticky_keeps_first);
    RUN_TEST(rig_find_resolves_ids);
    RUN_TEST(instance_rest_pose_transformed);
    RUN_TEST(instance_root_frame_recovered);
    RUN_TEST(instance_memcpy_is_position_independent);
    RUN_TEST(rig_bytes_unchanged_after_frame);
    RUN_TEST(frame_rate_pose_spring_independent);
    RUN_TEST(substepping_matches_high_frame_rate);
    RUN_TEST(hook_called_per_iteration_and_moves_particles);
    RUN_TEST(hook_null_changes_nothing);
    RUN_TEST(skin_attachment_rest_position);
    RUN_TEST(skin_attachment_follows_bone_rotation_and_stretch);
    RUN_TEST(skin_attachment_coincident_bone_no_nan);
    RUN_TEST(rig_attachment_errors);
    RUN_TEST(rig_find_resolves_attachments);
    RUN_TEST(gait_planted_foot_holds_below_threshold);
    RUN_TEST(gait_steps_ahead_of_rest_at_constant_speed);
    RUN_TEST(gait_groups_alternate_one_at_a_time);
    RUN_TEST(gait_releases_animated_foot_and_replants);
    RUN_TEST(rig_leg_errors);
    RUN_TEST(lizard_rig_builds_and_ids_resolve);
    RUN_TEST(lizard_feet_planted_then_step_while_body_moves);
    RUN_TEST(lizard_lunge_clip_moves_body_forward);
}

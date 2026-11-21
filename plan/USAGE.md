# Usage example

A small scene that exercises every feature of the planned API (see [PLAN.md](PLAN.md)). It is documentation: the API does
not exist yet. Rendering and audio are user stubs (`draw_disc`, `draw_dot`, `play_footstep`).

| Feature | Where |
|---|---|
| Rig building, capacities, ids, `pbd_rig_find` | `build_lizard`, `game_init` |
| Distance (rigid, soft), unsigned angle, IK, pose | `build_lizard`, `add_leg` |
| Signed angle limits, return spring | `build_swing_door` |
| Slider | `build_sliding_door` |
| Motor, elbow | `build_folding_arm` |
| Legs, gait groups, footfall events | `add_leg`, `game_frame` step 4 |
| Attachments, skinning | `build_lizard`, `draw` |
| Clips: one-shot, looping, layered, animated foot | `build_lizard`, `game_frame` step 3 |
| Sticky build errors | `check`, `error_example` |
| Instance pool, swap-to-last delete | `instance_pool`, `pool_remove` |
| `set_target`, `set_stiffness`, `set_motor`, root frame | `game_frame` step 2 |
| Iteration hook: collisions (two-way door push) | `door_iterate`, `lizard_iterate` |
| Iteration hook: two-way link (tails tied by a rope) | `lizard_iterate`, `game_frame` step 5 |
| One-way link (banner stuck on the back) | `game_frame` step 5 |

## User helpers

```c
#include "pbd.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void draw_disc(pbd_vec2 center, float radius);
void draw_dot(pbd_vec2 center);
void play_footstep(pbd_vec2 position);

static pbd_vec2 vec2(float x, float y)
{
    return (pbd_vec2){x, y};
}

static float distance(pbd_vec2 a, pbd_vec2 b)
{
    return hypotf(b.x - a.x, b.y - a.y);
}

static void check(const pbd_rig* rig, const char* name)
{
    pbd_error error = pbd_rig_error(rig);
    if (error.code != PBD_OK)
    {
        // kind + ordinal point at the failing add call (e.g. distance #12): a loader maps it back to its source entry
        fprintf(stderr, "%s: error %d on entry kind %d #%u\n", name, error.code, error.kind, error.ordinal);
        exit(EXIT_FAILURE);
    }
}
```

## Lizard rig

Rest pose in rig-local space: shoulder (root) at the origin, facing +x (neck). Left is +y.

```c
#define BODY_COUNT (11)
enum { HEAD, NECK, SHOULDER, SPINE, PELVIS, TAIL_TIP = BODY_COUNT - 1 };
static const float body_x[BODY_COUNT] = {40.f, 20.f, 0.f, -20.f, -40.f, -55.f, -70.f, -85.f, -100.f, -115.f, -130.f};
static const float body_radius[BODY_COUNT] = {9.f, 7.f, 10.f, 11.f, 10.f, 7.f, 6.f, 5.f, 4.f, 3.f, 2.f};

static void add_leg(pbd_rig* rig, const uint32_t* body, uint32_t girdle, uint32_t foot_id, float side, float knee_dx, uint32_t group)
{
    pbd_vec2 front_pos = vec2(body_x[girdle - 1], 0.f);
    pbd_vec2 hip_pos = vec2(body_x[girdle], 8.f * side);
    pbd_vec2 knee_pos = vec2(body_x[girdle] + knee_dx, 20.f * side);
    pbd_vec2 foot_pos = vec2(body_x[girdle], 30.f * side);

    uint32_t hip = pbd_rig_add_particle(rig, 0, hip_pos, 1.f, 3.f);
    uint32_t knee = pbd_rig_add_particle(rig, 0, knee_pos, 1.f, 2.f);
    uint32_t foot = pbd_rig_add_particle(rig, foot_id, foot_pos, 1.f, 3.f);

    // the hip is tied to two body particles, so it turns with the girdle
    pbd_rig_add_distance(rig, hip, body[girdle], 8.f, 8.f, 1.f);
    pbd_rig_add_distance(rig, hip, body[girdle - 1], distance(hip_pos, front_pos), distance(hip_pos, front_pos), 1.f);

    pbd_rig_add_ik(rig, hip, knee, foot, distance(hip_pos, knee_pos), distance(knee_pos, foot_pos), (side * knee_dx > 0.f) ? 1.f : -1.f);
    pbd_rig_add_pose(rig, foot, 0.f);   // feet are authored with stiffness 0: the gait owns them
    pbd_rig_add_leg(rig, hip, knee, foot, 10.f, 0.15f, group);
}

static pbd_rig* build_lizard(void)
{
    pbd_rig_capacity capacity =
    {
        .particles = 23, .distance = 18, .angle = 9, .ik = 4, .pose = 6, .legs = 4,
        .attachments = 4, .clips = 3, .channels = 3, .keys = 10,
    };
    pbd_rig* rig = pbd_rig_init(malloc(pbd_rig_size(&capacity)), &capacity);

    uint32_t body[BODY_COUNT];
    for (uint32_t i = 0; i < BODY_COUNT; ++i)
    {
        uint32_t id = (i == HEAD) ? pbd_id("head") : (i == TAIL_TIP) ? pbd_id("tail_tip") : 0;
        body[i] = pbd_rig_add_particle(rig, id, vec2(body_x[i], 0.f), 1.f, body_radius[i]);
    }
    pbd_rig_set_root(rig, body[SHOULDER], body[NECK]);
    pbd_rig_set_solver(rig, 4, 4.f);    // 4 iterations, one substep per 4 units of driver motion

    // rigid spine; the tail can shrink by 10% and is soft, so it lags behind
    for (uint32_t i = 0; i + 1 < BODY_COUNT; ++i)
    {
        float length = body_x[i] - body_x[i + 1];
        bool tail = i >= PELVIS;
        pbd_rig_add_distance(rig, body[i], body[i + 1], tail ? length * 0.9f : length, length, tail ? 0.7f : 1.f);
    }
    for (uint32_t i = 1; i + 1 < BODY_COUNT; ++i)
        pbd_rig_add_angle(rig, body[i - 1], body[i], body[i + 1], 0.f, (i > PELVIS) ? 0.8f : 0.4f, 1.f, false);

    pbd_rig_add_pose(rig, body[HEAD], 0.5f);        // steered by the game through its target
    pbd_rig_add_pose(rig, body[TAIL_TIP], 0.05f);   // weak pull, animated by "sway"

    // diagonal pairs step together: front-left + rear-right, then front-right + rear-left
    add_leg(rig, body, SHOULDER, pbd_id("foot_fl"), 1.f, 10.f, 0);
    add_leg(rig, body, SHOULDER, 0, -1.f, 10.f, 1);
    add_leg(rig, body, PELVIS, 0, 1.f, -10.f, 1);
    add_leg(rig, body, PELVIS, 0, -1.f, -10.f, 0);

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
```

## Mechanism rigs

```c
// self-closing swing door: pushed open by the lizard (iteration hook), the pose spring closes it
static pbd_rig* build_swing_door(void)
{
    pbd_rig_capacity capacity = {.particles = 3, .distance = 1, .angle = 1, .pose = 1};
    pbd_rig* rig = pbd_rig_init(malloc(pbd_rig_size(&capacity)), &capacity);
    uint32_t hinge = pbd_rig_add_particle(rig, pbd_id("hinge"), vec2(0.f, 0.f), 0.f, 0.f);
    uint32_t wall = pbd_rig_add_particle(rig, 0, vec2(10.f, 0.f), 0.f, 0.f);
    uint32_t tip = pbd_rig_add_particle(rig, pbd_id("tip"), vec2(80.f, 0.f), 1.f, 3.f);    // radius = half panel thickness
    pbd_rig_set_root(rig, hinge, wall);
    pbd_rig_set_solver(rig, 2, 0.f);    // 0: no substepping, the pinned particles never move
    pbd_rig_add_distance(rig, hinge, tip, 80.f, 80.f, 1.f);
    pbd_rig_add_angle(rig, wall, hinge, tip, 0.f, 1.745f, 1.f, true);  // opens one way, up to 100 degrees
    pbd_rig_add_pose(rig, tip, 0.1f);
    return rig;
}

// sliding door: the game opens it through the pose target, the slider keeps it on its rail
static pbd_rig* build_sliding_door(void)
{
    pbd_rig_capacity capacity = {.particles = 3, .slider = 1, .pose = 1};
    pbd_rig* rig = pbd_rig_init(malloc(pbd_rig_size(&capacity)), &capacity);
    uint32_t rail_a = pbd_rig_add_particle(rig, 0, vec2(0.f, 0.f), 0.f, 0.f);
    uint32_t rail_b = pbd_rig_add_particle(rig, 0, vec2(100.f, 0.f), 0.f, 0.f);
    uint32_t panel = pbd_rig_add_particle(rig, pbd_id("panel"), vec2(0.f, 0.f), 1.f, 3.f);
    pbd_rig_set_root(rig, rail_a, rail_b);
    pbd_rig_set_solver(rig, 2, 0.f);
    pbd_rig_add_slider(rig, rail_a, rail_b, panel, 0.f, 0.6f);
    pbd_rig_add_pose(rig, panel, 0.05f);   // closes slowly when released
    return rig;
}

// folding arm: the motor swings the inner arm, the outer arm trails and only folds to one side
static pbd_rig* build_folding_arm(void)
{
    pbd_rig_capacity capacity = {.particles = 4, .distance = 2, .motor = 1, .elbow = 1, .pose = 1};
    pbd_rig* rig = pbd_rig_init(malloc(pbd_rig_size(&capacity)), &capacity);
    uint32_t pivot = pbd_rig_add_particle(rig, 0, vec2(0.f, 0.f), 0.f, 0.f);
    uint32_t ref = pbd_rig_add_particle(rig, 0, vec2(10.f, 0.f), 0.f, 0.f);
    uint32_t knee = pbd_rig_add_particle(rig, 0, vec2(40.f, 0.f), 1.f, 3.f);
    uint32_t tip = pbd_rig_add_particle(rig, 0, vec2(80.f, 0.f), 1.f, 3.f);
    pbd_rig_set_root(rig, pivot, ref);
    pbd_rig_set_solver(rig, 4, 0.f);
    pbd_rig_add_distance(rig, pivot, knee, 40.f, 40.f, 1.f);
    pbd_rig_add_distance(rig, knee, tip, 40.f, 40.f, 1.f);
    pbd_rig_add_motor(rig, pbd_id("arm_motor"), ref, pivot, knee, 1.5f);    // rad/s
    pbd_rig_add_elbow(rig, pivot, knee, tip, 1.f, 0.5f, 1.f);
    pbd_rig_add_pose(rig, tip, 0.05f);     // lazy pull toward straight: the outer arm folds while the motor turns
    return rig;
}

// banner carried on the lizard's back: pole pinned by the game (one-way link), soft ribbon trailing
static pbd_rig* build_banner(void)
{
    pbd_rig_capacity capacity = {.particles = 4, .distance = 2};
    pbd_rig* rig = pbd_rig_init(malloc(pbd_rig_size(&capacity)), &capacity);
    uint32_t pole_back = pbd_rig_add_particle(rig, pbd_id("pole_back"), vec2(0.f, 0.f), 0.f, 1.f);
    uint32_t pole_front = pbd_rig_add_particle(rig, pbd_id("pole_front"), vec2(20.f, 0.f), 0.f, 1.f);
    uint32_t ribbon_0 = pbd_rig_add_particle(rig, 0, vec2(-8.f, 0.f), 1.f, 2.f);
    uint32_t ribbon_1 = pbd_rig_add_particle(rig, 0, vec2(-16.f, 0.f), 1.f, 2.f);
    pbd_rig_set_root(rig, pole_back, pole_front);
    pbd_rig_set_solver(rig, 2, 2.f);       // substeps follow the pinned pole when the lizard runs
    pbd_rig_add_distance(rig, pole_back, ribbon_0, 6.f, 8.f, 0.5f);
    pbd_rig_add_distance(rig, ribbon_0, ribbon_1, 6.f, 8.f, 0.5f);
    return rig;
}
```

## Build errors

```c
static void error_example(void* buffer)
{
    pbd_rig_capacity capacity = {.particles = 2, .distance = 1};
    pbd_rig* rig = pbd_rig_init(buffer, &capacity);
    uint32_t a = pbd_rig_add_particle(rig, pbd_id("a"), vec2(0.f, 0.f), 1.f, 1.f);
    uint32_t b = pbd_rig_add_particle(rig, pbd_id("a"), vec2(10.f, 0.f), 1.f, 1.f);   // duplicate id: returns PBD_INVALID
    pbd_rig_add_distance(rig, a, b, 10.f, 10.f, 1.f);                                 // ignored: the error is sticky

    pbd_error error = pbd_rig_error(rig);
    assert(error.code == PBD_ERROR_DUPLICATE_ID && error.kind == PBD_KIND_PARTICLE && error.ordinal == 1);
}
```

## Instance pool

Instances hold no pointers, so a pool is a flat array and deleting is a `memcpy` of the last slot. (`aligned_alloc` is
C11 but missing on MSVC: use `_aligned_malloc` / `_aligned_free` there.)

```c
typedef struct instance_pool
{
    uint8_t* slots;
    uint32_t slot_size, count, capacity;
} instance_pool;

static instance_pool pool_create(const pbd_rig* rig, uint32_t capacity)
{
    uint32_t slot_size = pbd_instance_size(rig);    // multiple of 64: slots never share a cache line
    return (instance_pool){.slots = aligned_alloc(64, (size_t)slot_size * capacity), .slot_size = slot_size, .capacity = capacity};
}

static pbd_instance* pool_get(const instance_pool* pool, uint32_t index)
{
    return (pbd_instance*)(pool->slots + (size_t)index * pool->slot_size);
}

static pbd_instance* pool_add(instance_pool* pool, const pbd_rig* rig, pbd_transform transform)
{
    assert(pool->count < pool->capacity);
    return pbd_instance_init(rig, transform, pool_get(pool, pool->count++));
}

// game handles pointing to the last slot must be redirected to `index`
static void pool_remove(instance_pool* pool, uint32_t index)
{
    assert(index < pool->count);
    if (index != --pool->count)
        memcpy(pool_get(pool, index), pool_get(pool, pool->count), pool->slot_size);
}

// single instances only need the 4-byte alignment malloc gives
static pbd_instance* new_instance(const pbd_rig* rig, pbd_transform transform)
{
    return pbd_instance_init(rig, transform, malloc(pbd_instance_size(rig)));
}
```

## Iteration hooks

User code, called by `pbd_instance_solve` at the start of each iteration. The library only gives the particles and radii.

```c
typedef struct segment
{
    pbd_vec2 a, b;
    float radius;
} segment;

static pbd_vec2 closest_on_segment(segment s, pbd_vec2 p, float* t)
{
    float dx = s.b.x - s.a.x, dy = s.b.y - s.a.y;
    float length2 = dx * dx + dy * dy;
    *t = (length2 > 0.f) ? fminf(fmaxf(((p.x - s.a.x) * dx + (p.y - s.a.y) * dy) / length2, 0.f), 1.f) : 0.f;
    return vec2(s.a.x + dx * *t, s.a.y + dy * *t);
}

// door side of the two-way push: the panel is moved out of the lizard's circles
typedef struct door_contact
{
    const pbd_particle* lizard;
    const float* lizard_radii;
    uint32_t lizard_count;
    uint32_t hinge, tip;
} door_contact;

static void door_iterate(void* user, pbd_particle* particles, const float* radii, uint32_t num_particles)
{
    const door_contact* contact = user;
    pbd_particle* tip = &particles[contact->tip];
    for (uint32_t i = 0; i < contact->lizard_count; ++i)
    {
        segment panel = {particles[contact->hinge].position, tip->position, radii[contact->tip]};
        pbd_vec2 center = contact->lizard[i].position;
        float t;
        pbd_vec2 closest = closest_on_segment(panel, center, &t);
        pbd_vec2 out = vec2(closest.x - center.x, closest.y - center.y);
        float d = hypotf(out.x, out.y);
        float penetration = contact->lizard_radii[i] + panel.radius - d;

        // the hinge is pinned: the tip moves 1/t times as much as the contact point (lever)
        if (penetration > 0.f && d > 1e-6f && t > 0.05f)
        {
            tip->position.x += out.x * penetration / (d * t);
            tip->position.y += out.y * penetration / (d * t);
        }
    }
    (void)num_particles;
}

// lizard side: blocked by the door where it stopped, and tail tied to the other lizard's tail
typedef struct lizard_contact
{
    segment door;
    bool tied;
    pbd_vec2 rope_middle;       // snapshot taken before both solves
    float rope_half_length;
    uint32_t tail_tip;
} lizard_contact;

static void lizard_iterate(void* user, pbd_particle* particles, const float* radii, uint32_t num_particles)
{
    const lizard_contact* contact = user;
    for (uint32_t i = 0; i < num_particles; ++i)
    {
        if (particles[i].inv_mass == 0.f)
            continue;   // planted feet stay planted
        float t;
        pbd_vec2 closest = closest_on_segment(contact->door, particles[i].position, &t);
        pbd_vec2 out = vec2(particles[i].position.x - closest.x, particles[i].position.y - closest.y);
        float d = hypotf(out.x, out.y);
        float penetration = radii[i] + contact->door.radius - d;
        if (penetration > 0.f && d > 1e-6f)
        {
            particles[i].position.x += out.x * penetration / d;
            particles[i].position.y += out.y * penetration / d;
        }
    }

    // each end stays within half the rope of the shared middle: symmetric, and no live read of the other lizard
    pbd_particle* tail = &particles[contact->tail_tip];
    pbd_vec2 to_middle = vec2(contact->rope_middle.x - tail->position.x, contact->rope_middle.y - tail->position.y);
    float d = hypotf(to_middle.x, to_middle.y);
    if (contact->tied && d > contact->rope_half_length)
    {
        tail->position.x += to_middle.x * (d - contact->rope_half_length) / d;
        tail->position.y += to_middle.y * (d - contact->rope_half_length) / d;
    }
}
```

## Game

```c
typedef struct game
{
    pbd_rig *lizard_rig, *door_rig, *sliding_rig, *arm_rig, *banner_rig;
    instance_pool lizards;
    pbd_instance *door, *sliding, *arm, *banner;

    // resolved once from ids
    uint32_t head, tail_tip, foot_fl, mount_front_point, mount_back_point, lunge, sway, wave;
    uint32_t door_hinge, door_tip, panel, arm_motor, pole_front, pole_back;

    float time;
    float lunge_time;   // < 0 when not playing
} game;

static void game_init(game* g)
{
    g->lizard_rig = build_lizard();
    g->door_rig = build_swing_door();
    g->sliding_rig = build_sliding_door();
    g->arm_rig = build_folding_arm();
    g->banner_rig = build_banner();
    check(g->lizard_rig, "lizard");
    check(g->door_rig, "swing door");
    check(g->sliding_rig, "sliding door");
    check(g->arm_rig, "folding arm");
    check(g->banner_rig, "banner");

    g->lizards = pool_create(g->lizard_rig, 16);
    pool_add(&g->lizards, g->lizard_rig, (pbd_transform){.position = {100.f, 200.f}, .rotation = 0.f});
    pool_add(&g->lizards, g->lizard_rig, (pbd_transform){.position = {-100.f, 200.f}, .rotation = 3.1416f});
    g->door = new_instance(g->door_rig, (pbd_transform){.position = {300.f, 120.f}, .rotation = 1.5708f});
    g->sliding = new_instance(g->sliding_rig, (pbd_transform){.position = {500.f, 100.f}, .rotation = 0.f});
    g->arm = new_instance(g->arm_rig, (pbd_transform){.position = {700.f, 300.f}, .rotation = 0.f});
    g->banner = new_instance(g->banner_rig, (pbd_transform){.position = {80.f, 200.f}, .rotation = 0.f});

    // ids are per rig and unique across kinds; an attachment index becomes a skin point after the particles
    uint32_t num_particles = pbd_rig_num_particles(g->lizard_rig);
    g->head = pbd_rig_find(g->lizard_rig, pbd_id("head"));
    g->tail_tip = pbd_rig_find(g->lizard_rig, pbd_id("tail_tip"));
    g->foot_fl = pbd_rig_find(g->lizard_rig, pbd_id("foot_fl"));
    g->mount_front_point = num_particles + pbd_rig_find(g->lizard_rig, pbd_id("mount_front"));
    g->mount_back_point = num_particles + pbd_rig_find(g->lizard_rig, pbd_id("mount_back"));
    g->lunge = pbd_rig_find(g->lizard_rig, pbd_id("lunge"));
    g->sway = pbd_rig_find(g->lizard_rig, pbd_id("sway"));
    g->wave = pbd_rig_find(g->lizard_rig, pbd_id("wave"));
    g->door_hinge = pbd_rig_find(g->door_rig, pbd_id("hinge"));
    g->door_tip = pbd_rig_find(g->door_rig, pbd_id("tip"));
    g->panel = pbd_rig_find(g->sliding_rig, pbd_id("panel"));
    g->arm_motor = pbd_rig_find(g->arm_rig, pbd_id("arm_motor"));
    g->pole_front = pbd_rig_find(g->banner_rig, pbd_id("pole_front"));
    g->pole_back = pbd_rig_find(g->banner_rig, pbd_id("pole_back"));

    g->time = 0.f;
    g->lunge_time = -1.f;
}

static bool is_near(pbd_frame a, pbd_frame b, float radius)
{
    return distance(a.position, b.position) < radius;
}

static void game_frame(game* g, float dt, pbd_vec2 mouse, bool attack, bool wave)
{
    g->time += dt;
    pbd_instance* a = pool_get(&g->lizards, 0);
    pbd_instance* b = pool_get(&g->lizards, 1);
    pbd_particle* a_particles = pbd_instance_particles(g->lizard_rig, a);
    pbd_particle* b_particles = pbd_instance_particles(g->lizard_rig, b);

    // 1. reset: pose targets and stiffness back to rest
    for (uint32_t i = 0; i < g->lizards.count; ++i)
        pbd_instance_reset_pose(g->lizard_rig, pool_get(&g->lizards, i));
    pbd_instance_reset_pose(g->door_rig, g->door);
    pbd_instance_reset_pose(g->sliding_rig, g->sliding);
    pbd_instance_reset_pose(g->arm_rig, g->arm);

    // 2. game inputs: lizard a follows the mouse, lizard b walks in circles
    pbd_instance_set_target(g->lizard_rig, a, g->head, mouse);
    pbd_instance_set_target(g->lizard_rig, b, g->head, vec2(200.f + 80.f * cosf(g->time), 200.f + 80.f * sinf(g->time)));
    if (wave)
        pbd_instance_set_stiffness(g->lizard_rig, a, g->foot_fl, 0.6f);    // the gait releases the foot, "wave" drives it

    pbd_frame a_root = pbd_instance_root(g->lizard_rig, a);
    pbd_frame sliding_root = pbd_instance_root(g->sliding_rig, g->sliding);
    if (is_near(a_root, sliding_root, 120.f))
    {
        pbd_vec2 open = vec2(sliding_root.position.x + sliding_root.forward.x * 60.f, sliding_root.position.y + sliding_root.forward.y * 60.f);
        pbd_instance_set_target(g->sliding_rig, g->sliding, g->panel, open);
        pbd_instance_set_stiffness(g->sliding_rig, g->sliding, g->panel, 0.3f);   // stronger than the closing spring
    }
    bool arm_open = is_near(a_root, pbd_instance_root(g->arm_rig, g->arm), 150.f);
    pbd_instance_set_motor(g->arm_rig, g->arm, g->arm_motor, arm_open ? 1.5708f : 0.f);

    // 3. clips: time is the game's, layers apply in call order
    for (uint32_t i = 0; i < g->lizards.count; ++i)
        pbd_clip_sample(g->lizard_rig, g->sway, g->time, 1.f, pool_get(&g->lizards, i));
    if (attack && g->lunge_time < 0.f)
        g->lunge_time = 0.f;
    if (g->lunge_time >= 0.f)
    {
        pbd_clip_sample(g->lizard_rig, g->lunge, g->lunge_time, 1.f, a);     // overrides steering for 0.4 s
        g->lunge_time = (g->lunge_time + dt > 0.4f) ? -1.f : g->lunge_time + dt;
    }
    if (wave)
        pbd_clip_sample(g->lizard_rig, g->wave, g->time, 1.f, a);

    // 4. gait
    pbd_footfall events[8];
    for (uint32_t i = 0; i < g->lizards.count; ++i)
    {
        uint32_t num_events = pbd_gait_update(g->lizard_rig, pool_get(&g->lizards, i), dt, events, 8);
        for (uint32_t e = 0; e < num_events; ++e)
            play_footstep(events[e].position);
    }

    // 5. solve: the door first, pushed by lizard a as it stands before its own solve
    door_contact door_hook =
    {
        .lizard = a_particles, .lizard_radii = pbd_rig_radii(g->lizard_rig), .lizard_count = pbd_rig_num_particles(g->lizard_rig),
        .hinge = g->door_hinge, .tip = g->door_tip,
    };
    pbd_instance_solve(g->door_rig, g->door, dt, door_iterate, &door_hook);
    pbd_instance_solve(g->sliding_rig, g->sliding, dt, NULL, NULL);
    pbd_instance_solve(g->arm_rig, g->arm, dt, NULL, NULL);

    // then the lizards, blocked by the door where it stopped; a and b are tied by their tails
    const pbd_particle* door_particles = pbd_instance_particles(g->door_rig, g->door);
    pbd_vec2 tail_a = a_particles[g->tail_tip].position;
    pbd_vec2 tail_b = b_particles[g->tail_tip].position;
    lizard_contact contact =
    {
        .door = {door_particles[g->door_hinge].position, door_particles[g->door_tip].position, pbd_rig_radii(g->door_rig)[g->door_tip]},
        .rope_middle = vec2((tail_a.x + tail_b.x) * 0.5f, (tail_a.y + tail_b.y) * 0.5f),
        .rope_half_length = 20.f,
        .tail_tip = g->tail_tip,
    };
    // the hook reads only snapshots: lizards could be solved on separate threads
    for (uint32_t i = 0; i < g->lizards.count; ++i)
    {
        contact.tied = i < 2;
        pbd_instance_solve(g->lizard_rig, pool_get(&g->lizards, i), dt, lizard_iterate, &contact);
    }

    // one-way link: the banner pole is pinned on lizard a's back after its solve, then the banner is solved
    pbd_vec2 points[64];
    assert(pbd_skin_num_points(g->lizard_rig) <= 64);
    pbd_skin_evaluate(g->lizard_rig, a, points);
    pbd_particle* banner = pbd_instance_particles(g->banner_rig, g->banner);
    banner[g->pole_front].position = points[g->mount_front_point];
    banner[g->pole_back].position = points[g->mount_back_point];
    pbd_instance_solve(g->banner_rig, g->banner, dt, NULL, NULL);
}
```

## Rendering

The library exports points; the renderer decides what to draw (e.g. onedraw discs in a smooth-min group).

```c
static void draw(const pbd_rig* rig, const pbd_instance* instance)
{
    pbd_vec2 points[64];
    uint32_t num_points = pbd_skin_num_points(rig);
    uint32_t num_particles = pbd_rig_num_particles(rig);
    const float* radii = pbd_rig_radii(rig);
    assert(num_points <= 64);

    pbd_skin_evaluate(rig, instance, points);
    for (uint32_t i = 0; i < num_particles; ++i)
        draw_disc(points[i], radii[i]);
    for (uint32_t i = num_particles; i < num_points; ++i)
        draw_dot(points[i]);    // attachments: eyes, mounts
}

static void game_draw(const game* g)
{
    for (uint32_t i = 0; i < g->lizards.count; ++i)
        draw(g->lizard_rig, pool_get(&g->lizards, i));
    draw(g->door_rig, g->door);
    draw(g->sliding_rig, g->sliding);
    draw(g->arm_rig, g->arm);
    draw(g->banner_rig, g->banner);
}

static void game_shutdown(game* g)
{
    // rigs and instances are plain user buffers
    free(g->lizards.slots);
    free(g->door);
    free(g->sliding);
    free(g->arm);
    free(g->banner);
    free(g->lizard_rig);
    free(g->door_rig);
    free(g->sliding_rig);
    free(g->arm_rig);
    free(g->banner_rig);
}
```

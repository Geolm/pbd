#include "pbd.h"
#include <assert.h>
#include <math.h>
#include <string.h>

#define PBD_EPSILON (1e-6f)
#define PBD_REF_HZ  (60.f)
#define PBD_PI      (3.14159265f)

//-----------------------------------------------------------------------------------------------------------------------------

static inline pbd_vec2 vec2_add(pbd_vec2 a, pbd_vec2 b) { return (pbd_vec2){a.x + b.x, a.y + b.y}; }
static inline pbd_vec2 vec2_sub(pbd_vec2 a, pbd_vec2 b) { return (pbd_vec2){a.x - b.x, a.y - b.y}; }
static inline pbd_vec2 vec2_scale(pbd_vec2 a, float f) { return (pbd_vec2){a.x * f, a.y * f}; }
static inline pbd_vec2 vec2_skew(pbd_vec2 v) { return (pbd_vec2){-v.y, v.x}; }
static inline float vec2_dot(pbd_vec2 a, pbd_vec2 b) { return fmaf(a.x, b.x, a.y * b.y); }
static inline float vec2_cross(pbd_vec2 a, pbd_vec2 b) { return fmaf(a.x, b.y, -a.y * b.x); }
static inline float vec2_sq_length(pbd_vec2 v) { return vec2_dot(v, v); }
static inline float vec2_length(pbd_vec2 v) { return sqrtf(vec2_sq_length(v)); }
static inline float vec2_distance(pbd_vec2 a, pbd_vec2 b) { return vec2_length(vec2_sub(b, a)); }
static inline pbd_vec2 vec2_direction(float angle) { return (pbd_vec2){cosf(angle), sinf(angle)}; }
//-----------------------------------------------------------------------------------------------------------------------------
static inline pbd_vec2 vec2_lerp(pbd_vec2 a, pbd_vec2 b, float t)
{
    float one_minus_t = 1.f - t;
    return (pbd_vec2){fmaf(a.x, one_minus_t, b.x * t), fmaf(a.y, one_minus_t, b.y * t)};
}
static inline pbd_vec2 vec2_rotate(pbd_vec2 point, pbd_vec2 rotation)
{
    return (pbd_vec2){fmaf(point.x, rotation.x, -point.y * rotation.y), fmaf(point.y, rotation.x, point.x * rotation.y)};
}
static inline float float_clamp(float f, float a, float b) { if (f < a) return a; if (f > b) return b; return f; }
static inline float float_square(float f) { return f * f; }
static inline float float_sign(float f) { if (f > 0.f) return 1.f; if (f < 0.f) return -1.f; return 0.f; }
static inline float float_max(float a, float b) { return (a > b) ? a : b; }

//-----------------------------------------------------------------------------------------------------------------------------

typedef struct pbd_rig_particle
{
    pbd_vec2 rest_position;
    float inv_mass;
    float radius;
    uint32_t id;
} pbd_rig_particle;

typedef struct pbd_distance_constraint
{
    uint32_t p0, p1;
    float min_distance, max_distance, stiffness;
} pbd_distance_constraint;

typedef struct pbd_angle_constraint
{
    uint32_t p0, p1, p2;
    float min_angle, max_angle, stiffness;
    uint32_t signed_angle;
} pbd_angle_constraint;

typedef struct pbd_elbow_constraint
{
    uint32_t p0, p1, p2;
    float rest_winding, min_angle, stiffness;
} pbd_elbow_constraint;

typedef struct pbd_ik_constraint
{
    uint32_t p0, p1, p2;
    float radius0, radius1, direction;
} pbd_ik_constraint;

typedef struct pbd_pose_constraint
{
    uint32_t particle;
    float stiffness;
} pbd_pose_constraint;

typedef struct pbd_motor_constraint
{
    uint32_t id, p0, p1, p2;
    float speed;
} pbd_motor_constraint;

typedef struct pbd_slider_constraint
{
    uint32_t p0, p1, p2;
    float min, max;
} pbd_slider_constraint;

typedef struct pbd_leg
{
    uint32_t hip, knee, foot;
    float threshold, duration;
    uint32_t group;
} pbd_leg;

typedef struct pbd_attachment
{
    uint32_t id, a, b;
    float t, offset;
} pbd_attachment;

typedef struct pbd_clip
{
    uint32_t id;
    float duration;
    uint32_t loop, first_channel, num_channels;
} pbd_clip;

typedef struct pbd_channel
{
    uint32_t pose, first_key, num_keys;
} pbd_channel;

enum
{
    PBD_RIG_PARTICLES,
    PBD_RIG_DISTANCE,
    PBD_RIG_ANGLE,
    PBD_RIG_ELBOW,
    PBD_RIG_IK,
    PBD_RIG_POSE,
    PBD_RIG_MOTOR,
    PBD_RIG_SLIDER,
    PBD_RIG_LEGS,
    PBD_RIG_ATTACHMENTS,
    PBD_RIG_CLIPS,
    PBD_RIG_CHANNELS,
    PBD_RIG_KEYS,
    PBD_RIG_RADII,    // derived: one float per particle, filled by add_particle
    PBD_RIG_COUNT
};

enum
{
    PBD_INST_PARTICLES,
    PBD_INST_PREV_POS,
    PBD_INST_DRIVER_POS,    // solve-start snapshot of the pinned particles' targets
    PBD_INST_POSE_TARGET,   // root-local
    PBD_INST_POSE_PREV,     // previous frame's target, for substep interpolation
    PBD_INST_POSE_STIFF,    // current (game-settable) pose stiffness
    PBD_INST_MOTOR_TARGET,
    PBD_INST_MOTOR_CURRENT,
    PBD_INST_PREV_ROOT,     // pbd_frame at the start of the last solve
    PBD_INST_LEG_PROGRESS,  // -1: planted, [0, 1]: stepping
    PBD_INST_LEG_START,     // foot position when the step started
    PBD_INST_LEG_TARGET,    // predicted landing position
    PBD_INST_COUNT
};

typedef struct pbd_rig_header
{
    pbd_error error;
    uint32_t counts[PBD_RIG_COUNT];
    uint32_t capacities[PBD_RIG_COUNT];
    uint32_t offsets[PBD_RIG_COUNT];      // rig array byte offsets from the buffer start
    uint32_t root_particle, root_forward; // PBD_INVALID = unset
    uint32_t iterations;
    float substep_distance;
    uint32_t inst_offsets[PBD_INST_COUNT];
    uint32_t inst_size;                   // rounded up to 64
} pbd_rig_header;

static const uint32_t rig_elem_size[PBD_RIG_COUNT] =
{
    sizeof(pbd_rig_particle), sizeof(pbd_distance_constraint), sizeof(pbd_angle_constraint), sizeof(pbd_elbow_constraint),
    sizeof(pbd_ik_constraint), sizeof(pbd_pose_constraint), sizeof(pbd_motor_constraint), sizeof(pbd_slider_constraint),
    sizeof(pbd_leg), sizeof(pbd_attachment), sizeof(pbd_clip), sizeof(pbd_channel), sizeof(pbd_key), sizeof(float),
};

static const uint32_t inst_elem_size[PBD_INST_COUNT] =
{
    sizeof(pbd_particle), sizeof(pbd_vec2), sizeof(pbd_vec2), sizeof(pbd_vec2), sizeof(pbd_vec2),
    sizeof(float), sizeof(float), sizeof(float), sizeof(pbd_frame),
    sizeof(float), sizeof(pbd_vec2), sizeof(pbd_vec2),
};

//-----------------------------------------------------------------------------------------------------------------------------
static uint32_t inst_count(const pbd_rig_header* h, uint32_t kind)
{
    switch (kind)
    {
        case PBD_INST_PARTICLES:
        case PBD_INST_PREV_POS:
        case PBD_INST_DRIVER_POS:
            return h->counts[PBD_RIG_PARTICLES];
        case PBD_INST_POSE_TARGET:
        case PBD_INST_POSE_PREV:
        case PBD_INST_POSE_STIFF:
            return h->counts[PBD_RIG_POSE];
        case PBD_INST_MOTOR_TARGET:
        case PBD_INST_MOTOR_CURRENT:
            return h->counts[PBD_RIG_MOTOR];
        case PBD_INST_LEG_PROGRESS:
        case PBD_INST_LEG_START:
        case PBD_INST_LEG_TARGET:
            return h->counts[PBD_RIG_LEGS];
        default:
            return 1;
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
static uint32_t layout_rig(pbd_rig_header* h)
{
    uint32_t off = (uint32_t)sizeof(pbd_rig_header);
    for (uint32_t i = 0; i < PBD_RIG_COUNT; ++i)
    {
        h->offsets[i] = off;
        uint32_t cap = (i == PBD_RIG_RADII) ? h->capacities[PBD_RIG_PARTICLES] : h->capacities[i];
        off += cap * rig_elem_size[i];
    }
    uint32_t inst = 0;
    for (uint32_t i = 0; i < PBD_INST_COUNT; ++i)
    {
        h->inst_offsets[i] = inst;
        inst += inst_count(h, i) * inst_elem_size[i];
    }
    h->inst_size = (inst + 63u) & ~63u;
    return off;
}

static pbd_rig_header* rig_header(pbd_rig* rig) { return (pbd_rig_header*)rig; }
static const pbd_rig_header* rig_header_const(const pbd_rig* rig) { return (const pbd_rig_header*)rig; }

static void* rig_array(pbd_rig* rig, uint32_t kind) { return (uint8_t*)rig + rig_header(rig)->offsets[kind]; }
static const void* rig_array_const(const pbd_rig* rig, uint32_t kind) { return (const uint8_t*)rig + rig_header_const(rig)->offsets[kind]; }
static void* inst_array(void* instance, const pbd_rig_header* h, uint32_t kind) { return (uint8_t*)instance + h->inst_offsets[kind]; }
static const void* inst_array_const(const void* instance, const pbd_rig_header* h, uint32_t kind) { return (const uint8_t*)instance + h->inst_offsets[kind]; }

//-----------------------------------------------------------------------------------------------------------------------------

static bool rig_ok(const pbd_rig* rig) { return rig_header_const(rig)->error.code == PBD_OK; }

//-----------------------------------------------------------------------------------------------------------------------------
static void rig_fail(pbd_rig* rig, pbd_error_code code, pbd_kind kind, uint32_t ordinal)
{
    pbd_rig_header* h = rig_header(rig);
    if (h->error.code == PBD_OK)
        h->error = (pbd_error){.code = code, .kind = kind, .ordinal = ordinal};
}

//-----------------------------------------------------------------------------------------------------------------------------
static bool rig_id_used(const pbd_rig* rig, uint32_t id)
{
    const pbd_rig_header* h = rig_header_const(rig);
    const pbd_rig_particle* parts = rig_array_const(rig, PBD_RIG_PARTICLES);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_PARTICLES]; ++i)
        if (parts[i].id == id)
            return true;
    const pbd_attachment* atts = rig_array_const(rig, PBD_RIG_ATTACHMENTS);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_ATTACHMENTS]; ++i)
        if (atts[i].id == id)
            return true;
    const pbd_motor_constraint* motors = rig_array_const(rig, PBD_RIG_MOTOR);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_MOTOR]; ++i)
        if (motors[i].id == id)
            return true;
    const pbd_clip* clips = rig_array_const(rig, PBD_RIG_CLIPS);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_CLIPS]; ++i)
        if (clips[i].id == id)
            return true;
    return false;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_size(const pbd_rig_capacity* capacity)
{
    pbd_rig_header h;
    memset(&h, 0, sizeof(h));
    h.capacities[PBD_RIG_PARTICLES] = capacity->particles;
    h.capacities[PBD_RIG_DISTANCE] = capacity->distance;
    h.capacities[PBD_RIG_ANGLE] = capacity->angle;
    h.capacities[PBD_RIG_ELBOW] = capacity->elbow;
    h.capacities[PBD_RIG_IK] = capacity->ik;
    h.capacities[PBD_RIG_POSE] = capacity->pose;
    h.capacities[PBD_RIG_MOTOR] = capacity->motor;
    h.capacities[PBD_RIG_SLIDER] = capacity->slider;
    h.capacities[PBD_RIG_LEGS] = capacity->legs;
    h.capacities[PBD_RIG_ATTACHMENTS] = capacity->attachments;
    h.capacities[PBD_RIG_CLIPS] = capacity->clips;
    h.capacities[PBD_RIG_CHANNELS] = capacity->channels;
    h.capacities[PBD_RIG_KEYS] = capacity->keys;
    return layout_rig(&h);
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_rig* pbd_rig_init(void* buffer, const pbd_rig_capacity* capacity)
{
    pbd_rig* rig = buffer;
    pbd_rig_header* h = rig_header(rig);
    memset(rig, 0, pbd_rig_size(capacity));
    h->error = (pbd_error){.code = PBD_OK, .kind = PBD_KIND_RIG, .ordinal = 0};
    h->root_particle = PBD_INVALID;
    h->root_forward = PBD_INVALID;
    h->capacities[PBD_RIG_PARTICLES] = capacity->particles;
    h->capacities[PBD_RIG_DISTANCE] = capacity->distance;
    h->capacities[PBD_RIG_ANGLE] = capacity->angle;
    h->capacities[PBD_RIG_ELBOW] = capacity->elbow;
    h->capacities[PBD_RIG_IK] = capacity->ik;
    h->capacities[PBD_RIG_POSE] = capacity->pose;
    h->capacities[PBD_RIG_MOTOR] = capacity->motor;
    h->capacities[PBD_RIG_SLIDER] = capacity->slider;
    h->capacities[PBD_RIG_LEGS] = capacity->legs;
    h->capacities[PBD_RIG_ATTACHMENTS] = capacity->attachments;
    h->capacities[PBD_RIG_CLIPS] = capacity->clips;
    h->capacities[PBD_RIG_CHANNELS] = capacity->channels;
    h->capacities[PBD_RIG_KEYS] = capacity->keys;
    layout_rig(h);
    return rig;
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_rig_set_root(pbd_rig* rig, uint32_t particle, uint32_t forward)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return;
    if (particle >= h->counts[PBD_RIG_PARTICLES] || forward >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_RIG, 0);
        return;
    }
    if (particle == forward)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_RIG, 0);
        return;
    }
    h->root_particle = particle;
    h->root_forward = forward;
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_rig_set_solver(pbd_rig* rig, uint32_t iterations, float substep_distance)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return;
    if (iterations == 0 || substep_distance < 0.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_RIG, 0);
        return;
    }
    h->iterations = iterations;
    h->substep_distance = substep_distance;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_particle(pbd_rig* rig, uint32_t id, pbd_vec2 rest_position, float inv_mass, float radius)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_PARTICLES];
    if (id != 0 && rig_id_used(rig, id))
    {
        rig_fail(rig, PBD_ERROR_DUPLICATE_ID, PBD_KIND_PARTICLE, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_PARTICLE, ordinal);
        return PBD_INVALID;
    }
    if (inv_mass < 0.f || radius < 0.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_PARTICLE, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_PARTICLES] = ordinal + 1;
    pbd_rig_particle* parts = rig_array(rig, PBD_RIG_PARTICLES);
    parts[ordinal] = (pbd_rig_particle){.rest_position = rest_position, .inv_mass = inv_mass, .radius = radius, .id = id};
    ((float*)rig_array(rig, PBD_RIG_RADII))[ordinal] = radius;
    layout_rig(h);
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_distance(pbd_rig* rig, uint32_t p0, uint32_t p1, float min_distance, float max_distance, float stiffness)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_DISTANCE];
    if (p0 >= h->counts[PBD_RIG_PARTICLES] || p1 >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_DISTANCE, ordinal);
        return PBD_INVALID;
    }
    if (min_distance < 0.f || max_distance < 0.f || min_distance > max_distance || stiffness < 0.f || stiffness > 1.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_DISTANCE, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_DISTANCE])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_DISTANCE, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_DISTANCE] = ordinal + 1;
    pbd_distance_constraint* cs = rig_array(rig, PBD_RIG_DISTANCE);
    cs[ordinal] = (pbd_distance_constraint){.p0 = p0, .p1 = p1, .min_distance = min_distance, .max_distance = max_distance, .stiffness = stiffness};
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_angle(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float min_angle, float max_angle, float stiffness, bool signed_angle)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_ANGLE];
    if (p0 >= h->counts[PBD_RIG_PARTICLES] || p1 >= h->counts[PBD_RIG_PARTICLES] || p2 >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_ANGLE, ordinal);
        return PBD_INVALID;
    }
    if (min_angle > max_angle || stiffness < 0.f || stiffness > 1.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_ANGLE, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_ANGLE])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_ANGLE, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_ANGLE] = ordinal + 1;
    pbd_angle_constraint* cs = rig_array(rig, PBD_RIG_ANGLE);
    cs[ordinal] = (pbd_angle_constraint){.p0 = p0, .p1 = p1, .p2 = p2, .min_angle = min_angle, .max_angle = max_angle,
                                         .stiffness = stiffness, .signed_angle = signed_angle ? 1u : 0u};
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_elbow(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float rest_winding, float min_angle, float stiffness)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_ELBOW];
    if (p0 >= h->counts[PBD_RIG_PARTICLES] || p1 >= h->counts[PBD_RIG_PARTICLES] || p2 >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_ELBOW, ordinal);
        return PBD_INVALID;
    }
    if (fabsf(rest_winding) != 1.f || min_angle < 0.f || min_angle > PBD_EPSILON + PBD_PI || stiffness < 0.f || stiffness > 1.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_ELBOW, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_ELBOW])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_ELBOW, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_ELBOW] = ordinal + 1;
    pbd_elbow_constraint* cs = rig_array(rig, PBD_RIG_ELBOW);
    cs[ordinal] = (pbd_elbow_constraint){.p0 = p0, .p1 = p1, .p2 = p2, .rest_winding = rest_winding, .min_angle = min_angle, .stiffness = stiffness};
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_ik(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float radius0, float radius1, float direction)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_IK];
    if (p0 >= h->counts[PBD_RIG_PARTICLES] || p1 >= h->counts[PBD_RIG_PARTICLES] || p2 >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_IK, ordinal);
        return PBD_INVALID;
    }
    if (radius0 < 0.f || radius1 < 0.f || fabsf(direction) != 1.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_IK, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_IK])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_IK, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_IK] = ordinal + 1;
    pbd_ik_constraint* cs = rig_array(rig, PBD_RIG_IK);
    cs[ordinal] = (pbd_ik_constraint){.p0 = p0, .p1 = p1, .p2 = p2, .radius0 = radius0, .radius1 = radius1, .direction = direction};
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_pose(pbd_rig* rig, uint32_t particle, float stiffness)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_POSE];
    if (particle >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_POSE, ordinal);
        return PBD_INVALID;
    }
    const pbd_pose_constraint* poses = rig_array_const(rig, PBD_RIG_POSE);
    for (uint32_t i = 0; i < ordinal; ++i)
    {
        if (poses[i].particle == particle)
        {
            rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_POSE, ordinal);
            return PBD_INVALID;
        }
    }
    if (stiffness < 0.f || stiffness > 1.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_POSE, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_POSE])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_POSE, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_POSE] = ordinal + 1;
    pbd_pose_constraint* cs = rig_array(rig, PBD_RIG_POSE);
    cs[ordinal] = (pbd_pose_constraint){.particle = particle, .stiffness = stiffness};
    layout_rig(h);
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_attachment(pbd_rig* rig, uint32_t id, uint32_t a, uint32_t b, float t, float offset)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_ATTACHMENTS];
    if (id != 0 && rig_id_used(rig, id))
    {
        rig_fail(rig, PBD_ERROR_DUPLICATE_ID, PBD_KIND_ATTACHMENT, ordinal);
        return PBD_INVALID;
    }
    if (a >= h->counts[PBD_RIG_PARTICLES] || b >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_ATTACHMENT, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_ATTACHMENTS])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_ATTACHMENT, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_ATTACHMENTS] = ordinal + 1;
    pbd_attachment* atts = rig_array(rig, PBD_RIG_ATTACHMENTS);
    atts[ordinal] = (pbd_attachment){.id = id, .a = a, .b = b, .t = t, .offset = offset};
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_motor(pbd_rig* rig, uint32_t id, uint32_t p0, uint32_t p1, uint32_t p2, float speed)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_MOTOR];
    if (id != 0 && rig_id_used(rig, id))
    {
        rig_fail(rig, PBD_ERROR_DUPLICATE_ID, PBD_KIND_MOTOR, ordinal);
        return PBD_INVALID;
    }
    if (p0 >= h->counts[PBD_RIG_PARTICLES] || p1 >= h->counts[PBD_RIG_PARTICLES] || p2 >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_MOTOR, ordinal);
        return PBD_INVALID;
    }
    if (speed < 0.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_MOTOR, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_MOTOR])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_MOTOR, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_MOTOR] = ordinal + 1;
    pbd_motor_constraint* cs = rig_array(rig, PBD_RIG_MOTOR);
    cs[ordinal] = (pbd_motor_constraint){.id = id, .p0 = p0, .p1 = p1, .p2 = p2, .speed = speed};
    layout_rig(h);
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_slider(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float min, float max)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_SLIDER];
    if (p0 >= h->counts[PBD_RIG_PARTICLES] || p1 >= h->counts[PBD_RIG_PARTICLES] || p2 >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_SLIDER, ordinal);
        return PBD_INVALID;
    }
    if (min > max)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_SLIDER, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_SLIDER])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_SLIDER, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_SLIDER] = ordinal + 1;
    pbd_slider_constraint* cs = rig_array(rig, PBD_RIG_SLIDER);
    cs[ordinal] = (pbd_slider_constraint){.p0 = p0, .p1 = p1, .p2 = p2, .min = min, .max = max};
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_clip(pbd_rig* rig, uint32_t id, float duration, bool loop)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_CLIPS];
    if (id != 0 && rig_id_used(rig, id))
    {
        rig_fail(rig, PBD_ERROR_DUPLICATE_ID, PBD_KIND_CLIP, ordinal);
        return PBD_INVALID;
    }
    if (duration <= 0.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_CLIP, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_CLIPS])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_CLIP, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_CLIPS] = ordinal + 1;
    pbd_clip* clips = rig_array(rig, PBD_RIG_CLIPS);
    clips[ordinal] = (pbd_clip){.id = id, .duration = duration, .loop = loop ? 1u : 0u,
                                .first_channel = h->counts[PBD_RIG_CHANNELS], .num_channels = 0};
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_channel(pbd_rig* rig, uint32_t particle, const pbd_key* keys, uint32_t num_keys)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_CHANNELS];
    if (h->counts[PBD_RIG_CLIPS] == 0)
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_CHANNEL, ordinal);
        return PBD_INVALID;
    }
    const pbd_pose_constraint* poses = rig_array_const(rig, PBD_RIG_POSE);
    uint32_t pose = PBD_INVALID;
    for (uint32_t i = 0; i < h->counts[PBD_RIG_POSE]; ++i)
        if (poses[i].particle == particle)
        {
            pose = i;
            break;
        }
    if (pose == PBD_INVALID)
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_CHANNEL, ordinal);
        return PBD_INVALID;
    }
    const pbd_clip* clip = &((const pbd_clip*)rig_array_const(rig, PBD_RIG_CLIPS))[h->counts[PBD_RIG_CLIPS] - 1];
    if (num_keys == 0)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_CHANNEL, ordinal);
        return PBD_INVALID;
    }
    for (uint32_t i = 0; i + 1 < num_keys; ++i)
        if (keys[i + 1].time <= keys[i].time)
        {
            rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_CHANNEL, ordinal);
            return PBD_INVALID;
        }
    for (uint32_t i = 0; i < num_keys; ++i)
        if (keys[i].time < 0.f || keys[i].time > clip->duration)
        {
            rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_CHANNEL, ordinal);
            return PBD_INVALID;
        }
    if (ordinal >= h->capacities[PBD_RIG_CHANNELS] || h->counts[PBD_RIG_KEYS] + num_keys > h->capacities[PBD_RIG_KEYS])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_CHANNEL, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_CHANNELS] = ordinal + 1;
    pbd_channel* chs = rig_array(rig, PBD_RIG_CHANNELS);
    chs[ordinal] = (pbd_channel){.pose = pose, .first_key = h->counts[PBD_RIG_KEYS], .num_keys = num_keys};
    pbd_key* ks = rig_array(rig, PBD_RIG_KEYS);
    for (uint32_t i = 0; i < num_keys; ++i)
        ks[h->counts[PBD_RIG_KEYS] + i] = keys[i];
    h->counts[PBD_RIG_KEYS] += num_keys;
    pbd_clip* clips = rig_array(rig, PBD_RIG_CLIPS);
    clips[h->counts[PBD_RIG_CLIPS] - 1].num_channels++;
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_add_leg(pbd_rig* rig, uint32_t hip, uint32_t knee, uint32_t foot, float threshold, float duration, uint32_t group)
{
    pbd_rig_header* h = rig_header(rig);
    if (!rig_ok(rig))
        return PBD_INVALID;
    uint32_t ordinal = h->counts[PBD_RIG_LEGS];
    if (hip >= h->counts[PBD_RIG_PARTICLES] || knee >= h->counts[PBD_RIG_PARTICLES] || foot >= h->counts[PBD_RIG_PARTICLES])
    {
        rig_fail(rig, PBD_ERROR_INDEX, PBD_KIND_LEG, ordinal);
        return PBD_INVALID;
    }
    if (threshold < 0.f || duration <= 0.f)
    {
        rig_fail(rig, PBD_ERROR_VALUE, PBD_KIND_LEG, ordinal);
        return PBD_INVALID;
    }
    if (ordinal >= h->capacities[PBD_RIG_LEGS])
    {
        rig_fail(rig, PBD_ERROR_CAPACITY, PBD_KIND_LEG, ordinal);
        return PBD_INVALID;
    }
    h->counts[PBD_RIG_LEGS] = ordinal + 1;
    pbd_leg* legs = rig_array(rig, PBD_RIG_LEGS);
    legs[ordinal] = (pbd_leg){.hip = hip, .knee = knee, .foot = foot, .threshold = threshold, .duration = duration, .group = group};
    layout_rig(h);
    return ordinal;
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_error pbd_rig_error(const pbd_rig* rig)
{
    const pbd_rig_header* h = rig_header_const(rig);
    if (h->error.code != PBD_OK)
        return h->error;
    if (h->root_particle == PBD_INVALID)
        return (pbd_error){.code = PBD_ERROR_VALUE, .kind = PBD_KIND_RIG, .ordinal = 0};
    return (pbd_error){.code = PBD_OK, .kind = PBD_KIND_RIG, .ordinal = 0};
}

//-----------------------------------------------------------------------------------------------------------------------------

uint32_t pbd_rig_num_particles(const pbd_rig* rig)
{
    return rig_header_const(rig)->counts[PBD_RIG_PARTICLES];
}

//-----------------------------------------------------------------------------------------------------------------------------
const float* pbd_rig_radii(const pbd_rig* rig)
{
    return rig_array_const(rig, PBD_RIG_RADII);
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_rig_find(const pbd_rig* rig, uint32_t id)
{
    const pbd_rig_header* h = rig_header_const(rig);
    if (id == 0)
        return PBD_INVALID;
    const pbd_rig_particle* parts = rig_array_const(rig, PBD_RIG_PARTICLES);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_PARTICLES]; ++i)
        if (parts[i].id == id)
            return i;
    const pbd_attachment* atts = rig_array_const(rig, PBD_RIG_ATTACHMENTS);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_ATTACHMENTS]; ++i)
        if (atts[i].id == id)
            return i;
    const pbd_motor_constraint* motors = rig_array_const(rig, PBD_RIG_MOTOR);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_MOTOR]; ++i)
        if (motors[i].id == id)
            return i;
    const pbd_clip* clips = rig_array_const(rig, PBD_RIG_CLIPS);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_CLIPS]; ++i)
        if (clips[i].id == id)
            return i;
    return PBD_INVALID;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_id(const char* name)
{
    uint32_t hash = 2166136261u;
    for (const char* p = name; *p; ++p)
    {
        hash ^= (uint8_t)*p;
        hash *= 16777619u;
    }
    return hash;
}

//-----------------------------------------------------------------------------------------------------------------------------
static float convert_stiffness(float k, float exponent)
{
    if (k >= 1.f)
        return 1.f;
    if (k <= 0.f)
        return 0.f;
    return 1.f - powf(1.f - k, exponent);
}

//-----------------------------------------------------------------------------------------------------------------------------
static void solve_distance(const pbd_distance_constraint* c, float stiffness, pbd_particle* particles)
{
    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];

    if ((p0->inv_mass + p1->inv_mass) > PBD_EPSILON)
    {
        pbd_vec2 delta = vec2_sub(p0->position, p1->position);
        float delta_length = vec2_length(delta);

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
            delta = vec2_scale(delta, 1.f / delta_length);
            p0->position = vec2_add(p0->position, vec2_scale(delta, -diff * p0->inv_mass * stiffness));
            p1->position = vec2_add(p1->position, vec2_scale(delta, diff * p1->inv_mass * stiffness));
        }
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
static void solve_angle(const pbd_angle_constraint* c, float stiffness, pbd_particle* particles)
{
    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    float weight_sum = p0->inv_mass + p2->inv_mass;
    if (weight_sum < PBD_EPSILON)
        return;

    if (c->signed_angle)
    {
        pbd_vec2 v0 = vec2_sub(p0->position, p1->position);
        pbd_vec2 v2 = vec2_sub(p2->position, p1->position);

        float len0 = vec2_length(v0);
        float len2 = vec2_length(v2);
        if (len0 < PBD_EPSILON || len2 < PBD_EPSILON)
            return;
        v0 = vec2_scale(v0, 1.f / len0);
        v2 = vec2_scale(v2, 1.f / len2);

        float angle = atan2f(vec2_cross(v0, v2), vec2_dot(v0, v2));
        float target_angle = angle;
        if (angle < c->min_angle || angle > c->max_angle)
        {
            // out of range: pick the bound reached by the shortest rotation, so a
            // range straddling the +-pi seam (e.g. [-3, 3]) doesn't swing the long way
            float ccw_to_min = c->min_angle - angle;
            if (ccw_to_min < 0.f)
                ccw_to_min += 2.f * PBD_PI;
            float cw_to_max = angle - c->max_angle;
            if (cw_to_max < 0.f)
                cw_to_max += 2.f * PBD_PI;
            target_angle = (ccw_to_min <= cw_to_max) ? c->min_angle : c->max_angle;
        }
        float delta_angle = target_angle - angle;
        if (delta_angle > PBD_PI)
            delta_angle -= 2.f * PBD_PI;
        else if (delta_angle < -PBD_PI)
            delta_angle += 2.f * PBD_PI;
        if (fabsf(delta_angle) < PBD_EPSILON)
            return;

        delta_angle *= stiffness;

        // rotating v0 by +a DECREASES the angle from v0 to v2, and rotating v2 by +b increases
        // it, so v0 must be rotated in the opposite direction for the split to add up.
        pbd_vec2 v0r = vec2_rotate(v0, vec2_direction(-delta_angle * (p0->inv_mass / weight_sum)));
        pbd_vec2 v2r = vec2_rotate(v2, vec2_direction(delta_angle * (p2->inv_mass / weight_sum)));

        p0->position = vec2_add(p1->position, vec2_scale(v0r, len0));
        p2->position = vec2_add(p1->position, vec2_scale(v2r, len2));
    }
    else    // unsigned angle constraint = dot
    {
        pbd_vec2 ref = vec2_sub(p1->position, p0->position);
        float len_ref = vec2_length(ref);
        if (len_ref < PBD_EPSILON)
            return;
        ref = vec2_scale(ref, 1.f / len_ref);

        pbd_vec2 cur = vec2_sub(p2->position, p1->position);
        float len_cur = vec2_length(cur);
        if (len_cur < PBD_EPSILON)
            return;
        cur = vec2_scale(cur, 1.f / len_cur);

        float cos_theta = float_clamp(vec2_dot(ref, cur), -1.f, 1.f);
        float angle = acosf(cos_theta);
        float sign = (vec2_cross(ref, cur) < 0.f) ? -1.f : 1.f;

        // note: c->min_angle is intentionally not enforced in the unsigned variant.
        if (angle <= c->max_angle)
            return;

        // the new turn angle is |target_angle|, independent of the current one, so the target
        // must be the relaxed angle (lerp toward max_angle), not max_angle * stiffness,
        // otherwise stiffness < 1 would snap past the max and the joint would stay over-bent.
        float target_angle = sign * ((1.f - stiffness) * angle + stiffness * c->max_angle);

        pbd_vec2 to_p2 = vec2_rotate(ref, vec2_direction(target_angle * (p2->inv_mass / weight_sum)));
        pbd_vec2 to_p0 = vec2_rotate(ref, vec2_direction(-target_angle * (p0->inv_mass / weight_sum)));

        p2->position = vec2_add(p1->position, vec2_scale(to_p2, len_cur));
        p0->position = vec2_sub(p1->position, vec2_scale(to_p0, len_ref));
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
// stolen from https://iquilezles.org/articles/simpleik/
//-----------------------------------------------------------------------------------------------------------------------------
static void solve_ik(const pbd_ik_constraint* c, pbd_particle* particles)
{
    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    pbd_vec2 p = vec2_sub(p2->position, p0->position);

    float h = vec2_dot(p, p);
    float sq_r0 = float_square(c->radius0);
    float w = h + sq_r0 - float_square(c->radius1);
    float s = 4.f * sq_r0 * h - w * w;

    // hard constraint: p1 is placed directly, inv_mass is ignored (the limb relies on this,
    // p0/p2 being the only pinned particles and p1 the only free one).
    // h must be > 0: with p0 == p2 and equal radii s is exactly 0, and .5f / h would be NaN.
    if (h > PBD_EPSILON && s >= 0.f)
    {
        p1->position = vec2_add(vec2_scale(p, w), vec2_scale(vec2_skew(p), float_sign(c->direction) * sqrtf(s)));
        p1->position = vec2_scale(p1->position, .5f / h);
        p1->position = vec2_add(p0->position, p1->position);
    }
    else if (h > PBD_EPSILON)
    {
        // unreachable (p2 too far or too close): straighten the limb toward the target,
        // p1 at radius0 from p0 along p0 -> p2
        p1->position = vec2_add(p0->position, vec2_scale(p, c->radius0 / sqrtf(h)));
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
static void solve_elbow(const pbd_elbow_constraint* c, float stiffness, pbd_particle* particles)
{
    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    float weight_sum = p0->inv_mass + p2->inv_mass;
    if (weight_sum < PBD_EPSILON)
        return;

    pbd_vec2 a = vec2_sub(p0->position, p1->position);
    pbd_vec2 b = vec2_sub(p2->position, p1->position);

    float la = vec2_length(a);
    float lb = vec2_length(b);
    if (la < PBD_EPSILON || lb < PBD_EPSILON)
        return;
    a = vec2_scale(a, 1.f / la);
    b = vec2_scale(b, 1.f / lb);

    float dot = float_clamp(vec2_dot(a, b), -1.f, 1.f);
    float cross = vec2_cross(a, b);

    float corr = 0.f;

    // hard constraint of elbow
    if (cross * c->rest_winding < 0.f)
    {
        // folded to the wrong side: straighten (arms anti-parallel) instead of
        // collapsing them onto the same ray (theta = 0)
        float theta = atan2f(cross, dot);   // (-pi, pi)
        corr = -c->rest_winding * PBD_PI - theta;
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

    corr *= stiffness;

    // rotating a by +a DECREASES the angle from a to b, and rotating b by +b increases it,
    // so a must be rotated in the opposite direction of b for the split to add up.
    float a0 = -corr * (p0->inv_mass / weight_sum);
    float a2 = corr * (p2->inv_mass / weight_sum);

    pbd_vec2 to_p0 = vec2_rotate(a, vec2_direction(a0));
    pbd_vec2 to_p2 = vec2_rotate(b, vec2_direction(a2));

    p0->position = vec2_add(p1->position, vec2_scale(to_p0, la));
    p2->position = vec2_add(p1->position, vec2_scale(to_p2, lb));
}

//-----------------------------------------------------------------------------------------------------------------------------
static void solve_motor(const pbd_motor_constraint* c, float angle, pbd_particle* particles)
{
    pbd_particle* p0 = &particles[c->p0];
    pbd_particle* p1 = &particles[c->p1];
    pbd_particle* p2 = &particles[c->p2];

    float weight_sum = p0->inv_mass + p2->inv_mass;
    if (weight_sum < PBD_EPSILON)
        return;

    pbd_vec2 v0 = vec2_sub(p0->position, p1->position);
    pbd_vec2 v2 = vec2_sub(p2->position, p1->position);
    float len0 = vec2_length(v0);
    float len2 = vec2_length(v2);
    if (len0 < PBD_EPSILON || len2 < PBD_EPSILON)
        return;
    v0 = vec2_scale(v0, 1.f / len0);
    v2 = vec2_scale(v2, 1.f / len2);

    float delta = angle - atan2f(vec2_cross(v0, v2), vec2_dot(v0, v2));
    if (delta > PBD_PI)
        delta -= 2.f * PBD_PI;
    else if (delta < -PBD_PI)
        delta += 2.f * PBD_PI;
    if (fabsf(delta) < PBD_EPSILON)
        return;

    pbd_vec2 v0r = vec2_rotate(v0, vec2_direction(-delta * (p0->inv_mass / weight_sum)));
    pbd_vec2 v2r = vec2_rotate(v2, vec2_direction(delta * (p2->inv_mass / weight_sum)));

    p0->position = vec2_add(p1->position, vec2_scale(v0r, len0));
    p2->position = vec2_add(p1->position, vec2_scale(v2r, len2));
}

//-----------------------------------------------------------------------------------------------------------------------------
static void solve_slider(const pbd_slider_constraint* c, pbd_particle* particles)
{
    pbd_particle* p2 = &particles[c->p2];
    if (p2->inv_mass < PBD_EPSILON)
        return;

    pbd_vec2 a = particles[c->p0].position;
    pbd_vec2 ab = vec2_sub(particles[c->p1].position, a);
    float sq_len = vec2_sq_length(ab);
    if (sq_len < PBD_EPSILON)
        return;

    float t = float_clamp(vec2_dot(vec2_sub(p2->position, a), ab) / sq_len, c->min, c->max);
    p2->position = vec2_add(a, vec2_scale(ab, t));
}

//-----------------------------------------------------------------------------------------------------------------------------
static pbd_frame frame_of(const pbd_rig_header* h, const pbd_particle* parts)
{
    pbd_vec2 pos = parts[h->root_particle].position;
    pbd_vec2 f = vec2_sub(parts[h->root_forward].position, pos);
    float len = vec2_length(f);
    pbd_vec2 forward = len > PBD_EPSILON ? vec2_scale(f, 1.f / len) : (pbd_vec2){1.f, 0.f};
    return (pbd_frame){.position = pos, .forward = forward};
}

//-----------------------------------------------------------------------------------------------------------------------------
static uint32_t pose_index(const pbd_rig* rig, uint32_t particle)
{
    const pbd_rig_header* h = rig_header_const(rig);
    const pbd_pose_constraint* poses = rig_array_const(rig, PBD_RIG_POSE);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_POSE]; ++i)
        if (poses[i].particle == particle)
            return i;
    assert(false && "particle has no pose constraint");
    return 0;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_instance_size(const pbd_rig* rig)
{
    return rig_header_const(rig)->inst_size;
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_instance* pbd_instance_init(const pbd_rig* rig, pbd_transform transform, void* buffer)
{
    assert(rig_ok(rig) && "init a broken rig");
    const pbd_rig_header* h = rig_header_const(rig);
    const pbd_rig_particle* rparts = rig_array_const(rig, PBD_RIG_PARTICLES);
    memset(buffer, 0, h->inst_size);

    pbd_particle* parts = inst_array(buffer, h, PBD_INST_PARTICLES);
    pbd_vec2* prev = inst_array(buffer, h, PBD_INST_PREV_POS);
    float cs = cosf(transform.rotation);
    float sn = sinf(transform.rotation);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_PARTICLES]; ++i)
    {
        pbd_vec2 r = rparts[i].rest_position;
        pbd_vec2 w = {transform.position.x + r.x * cs - r.y * sn, transform.position.y + r.x * sn + r.y * cs};
        parts[i] = (pbd_particle){.position = w, .inv_mass = rparts[i].inv_mass};
        prev[i] = w;
    }

    const pbd_pose_constraint* poses = rig_array_const(rig, PBD_RIG_POSE);
    pbd_vec2 root_rest = rparts[h->root_particle].rest_position;
    pbd_vec2* tgt = inst_array(buffer, h, PBD_INST_POSE_TARGET);
    pbd_vec2* ptgt = inst_array(buffer, h, PBD_INST_POSE_PREV);
    float* stiff = inst_array(buffer, h, PBD_INST_POSE_STIFF);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_POSE]; ++i)
    {
        pbd_vec2 local = {rparts[poses[i].particle].rest_position.x - root_rest.x,
                         rparts[poses[i].particle].rest_position.y - root_rest.y};
        tgt[i] = local;
        ptgt[i] = local;
        stiff[i] = poses[i].stiffness;
    }

    pbd_frame* prev_root = inst_array(buffer, h, PBD_INST_PREV_ROOT);
    *prev_root = frame_of(h, parts);

    const pbd_motor_constraint* motors = rig_array_const(rig, PBD_RIG_MOTOR);
    float* mtgt = inst_array(buffer, h, PBD_INST_MOTOR_TARGET);
    float* mcur = inst_array(buffer, h, PBD_INST_MOTOR_CURRENT);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_MOTOR]; ++i)
    {
        pbd_vec2 v0 = vec2_sub(rparts[motors[i].p0].rest_position, rparts[motors[i].p1].rest_position);
        pbd_vec2 v2 = vec2_sub(rparts[motors[i].p2].rest_position, rparts[motors[i].p1].rest_position);
        mtgt[i] = atan2f(vec2_cross(v0, v2), vec2_dot(v0, v2));
        mcur[i] = mtgt[i];
    }

    float* progress = inst_array(buffer, h, PBD_INST_LEG_PROGRESS);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_LEGS]; ++i)
        progress[i] = -1.f;
    return buffer;
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_particle* pbd_instance_particles(const pbd_rig* rig, pbd_instance* instance)
{
    return inst_array(instance, rig_header_const(rig), PBD_INST_PARTICLES);
}

//-----------------------------------------------------------------------------------------------------------------------------
pbd_frame pbd_instance_root(const pbd_rig* rig, const pbd_instance* instance)
{
    const pbd_rig_header* h = rig_header_const(rig);
    const pbd_particle* parts = inst_array_const(instance, h, PBD_INST_PARTICLES);
    return frame_of(h, parts);
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_instance_reset_pose(const pbd_rig* rig, pbd_instance* instance)
{
    const pbd_rig_header* h = rig_header_const(rig);
    const pbd_rig_particle* rparts = rig_array_const(rig, PBD_RIG_PARTICLES);
    const pbd_pose_constraint* poses = rig_array_const(rig, PBD_RIG_POSE);
    pbd_vec2 root_rest = rparts[h->root_particle].rest_position;
    pbd_vec2* tgt = inst_array(instance, h, PBD_INST_POSE_TARGET);
    float* stiff = inst_array(instance, h, PBD_INST_POSE_STIFF);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_POSE]; ++i)
    {
        tgt[i] = (pbd_vec2){rparts[poses[i].particle].rest_position.x - root_rest.x,
                           rparts[poses[i].particle].rest_position.y - root_rest.y};
        stiff[i] = poses[i].stiffness;
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_instance_set_target(const pbd_rig* rig, pbd_instance* instance, uint32_t particle, pbd_vec2 world_position)
{
    const pbd_rig_header* h = rig_header_const(rig);
    uint32_t i = pose_index(rig, particle);
    pbd_frame root = frame_of(h, inst_array_const(instance, h, PBD_INST_PARTICLES));
    pbd_vec2 d = vec2_sub(world_position, root.position);
    // local = R(-root_angle) * (world - root_position)
    pbd_vec2 local = {d.x * root.forward.x + d.y * root.forward.y, -d.x * root.forward.y + d.y * root.forward.x};
    ((pbd_vec2*)inst_array(instance, h, PBD_INST_POSE_TARGET))[i] = local;
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_instance_set_stiffness(const pbd_rig* rig, pbd_instance* instance, uint32_t particle, float stiffness)
{
    const pbd_rig_header* h = rig_header_const(rig);
    uint32_t i = pose_index(rig, particle);
    ((float*)inst_array(instance, h, PBD_INST_POSE_STIFF))[i] = stiffness;
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_instance_set_motor(const pbd_rig* rig, pbd_instance* instance, uint32_t motor, float target_angle)
{
    const pbd_rig_header* h = rig_header_const(rig);
    assert(motor < h->counts[PBD_RIG_MOTOR]);
    ((float*)inst_array(instance, h, PBD_INST_MOTOR_TARGET))[motor] = target_angle;
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_instance_solve(const pbd_rig* rig, pbd_instance* instance, float dt, pbd_iterate_fn iterate, void* user)
{
    const pbd_rig_header* h = rig_header_const(rig);
    uint32_t n = h->counts[PBD_RIG_PARTICLES];
    if (n == 0 || h->root_particle == PBD_INVALID || h->iterations == 0)
        return;

    pbd_particle* parts = inst_array(instance, h, PBD_INST_PARTICLES);
    ((pbd_frame*)inst_array(instance, h, PBD_INST_PREV_ROOT))[0] = frame_of(h, parts);
    pbd_vec2* prev = inst_array(instance, h, PBD_INST_PREV_POS);
    pbd_vec2* driver = inst_array(instance, h, PBD_INST_DRIVER_POS);
    const float* radii = rig_array_const(rig, PBD_RIG_RADII);

    uint32_t np = h->counts[PBD_RIG_POSE];
    const pbd_pose_constraint* poses = rig_array_const(rig, PBD_RIG_POSE);
    pbd_vec2* tgt = inst_array(instance, h, PBD_INST_POSE_TARGET);
    pbd_vec2* ptgt = inst_array(instance, h, PBD_INST_POSE_PREV);
    const float* stiff = inst_array_const(instance, h, PBD_INST_POSE_STIFF);
    float* mcur = inst_array(instance, h, PBD_INST_MOTOR_CURRENT);
    const float* mtgt = inst_array_const(instance, h, PBD_INST_MOTOR_TARGET);

    float max_disp = 0.f;
    for (uint32_t i = 0; i < n; ++i)
        if (parts[i].inv_mass == 0.f)
        {
            driver[i] = parts[i].position;
            max_disp = float_max(max_disp, vec2_distance(driver[i], prev[i]));
        }
    for (uint32_t i = 0; i < np; ++i)
        max_disp = float_max(max_disp, vec2_distance(tgt[i], ptgt[i]));

    uint32_t substeps = 1;
    if (h->substep_distance > 0.f && max_disp > h->substep_distance)
        substeps = (uint32_t)ceilf(max_disp / h->substep_distance);
    float dt_sub = dt / (float)substeps;

    const pbd_distance_constraint* dists = rig_array_const(rig, PBD_RIG_DISTANCE);
    const pbd_angle_constraint* angles = rig_array_const(rig, PBD_RIG_ANGLE);
    const pbd_elbow_constraint* elbows = rig_array_const(rig, PBD_RIG_ELBOW);
    const pbd_ik_constraint* iks = rig_array_const(rig, PBD_RIG_IK);
    const pbd_motor_constraint* motors = rig_array_const(rig, PBD_RIG_MOTOR);
    const pbd_slider_constraint* sliders = rig_array_const(rig, PBD_RIG_SLIDER);
    uint32_t nd = h->counts[PBD_RIG_DISTANCE];
    uint32_t na = h->counts[PBD_RIG_ANGLE];
    uint32_t ne = h->counts[PBD_RIG_ELBOW];
    uint32_t ni = h->counts[PBD_RIG_IK];
    uint32_t nm = h->counts[PBD_RIG_MOTOR];
    uint32_t ns = h->counts[PBD_RIG_SLIDER];

    for (uint32_t s = 1; s <= substeps; ++s)
    {
        float factor = (float)s / (float)substeps;
        for (uint32_t i = 0; i < n; ++i)
            if (parts[i].inv_mass == 0.f)
                parts[i].position = vec2_lerp(prev[i], driver[i], factor);

        for (uint32_t i = 0; i < nm; ++i)
            mcur[i] += float_clamp(mtgt[i] - mcur[i], -motors[i].speed * dt_sub, motors[i].speed * dt_sub);

        pbd_vec2 root_pos = parts[h->root_particle].position;
        pbd_vec2 fwd = vec2_sub(parts[h->root_forward].position, root_pos);
        float flen = vec2_length(fwd);
        float ca = 1.f, sa = 0.f;
        if (flen > PBD_EPSILON)
        {
            ca = fwd.x / flen;
            sa = fwd.y / flen;
        }
        float exponent = (dt / (float)substeps) * PBD_REF_HZ / (float)h->iterations;

        for (uint32_t it = 0; it < h->iterations; ++it)
        {
            if (iterate)
                iterate(user, parts, radii, n);

            for (uint32_t i = 0; i < np; ++i)
            {
                float k = convert_stiffness(stiff[i], exponent);
                if (k <= 0.f)
                    continue;
                pbd_particle* pp = &parts[poses[i].particle];
                if (pp->inv_mass == 0.f)
                    continue;
                pbd_vec2 local = vec2_lerp(ptgt[i], tgt[i], factor);
                pbd_vec2 world = {root_pos.x + local.x * ca - local.y * sa, root_pos.y + local.x * sa + local.y * ca};
                pp->position = vec2_lerp(pp->position, world, k);
            }
            for (uint32_t i = 0; i < nm; ++i)
                solve_motor(&motors[i], mcur[i], parts);
            for (uint32_t i = 0; i < nd; ++i)
                solve_distance(&dists[i], convert_stiffness(dists[i].stiffness, exponent), parts);
            for (uint32_t i = 0; i < ns; ++i)
                solve_slider(&sliders[i], parts);
            for (uint32_t i = 0; i < na; ++i)
                solve_angle(&angles[i], convert_stiffness(angles[i].stiffness, exponent), parts);
            for (uint32_t i = 0; i < ne; ++i)
                solve_elbow(&elbows[i], convert_stiffness(elbows[i].stiffness, exponent), parts);
            for (uint32_t i = 0; i < ni; ++i)
                solve_ik(&iks[i], parts);
        }
    }

    for (uint32_t i = 0; i < n; ++i)
        prev[i] = parts[i].position;
    for (uint32_t i = 0; i < np; ++i)
        ptgt[i] = tgt[i];
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_skin_num_points(const pbd_rig* rig)
{
    const pbd_rig_header* h = rig_header_const(rig);
    return h->counts[PBD_RIG_PARTICLES] + h->counts[PBD_RIG_ATTACHMENTS];
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_skin_evaluate(const pbd_rig* rig, const pbd_instance* instance, pbd_vec2* points)
{
    const pbd_rig_header* h = rig_header_const(rig);
    const pbd_particle* parts = inst_array_const(instance, h, PBD_INST_PARTICLES);
    uint32_t n = h->counts[PBD_RIG_PARTICLES];
    for (uint32_t i = 0; i < n; ++i)
        points[i] = parts[i].position;
    const pbd_attachment* atts = rig_array_const(rig, PBD_RIG_ATTACHMENTS);
    for (uint32_t i = 0; i < h->counts[PBD_RIG_ATTACHMENTS]; ++i)
    {
        pbd_vec2 pa = parts[atts[i].a].position;
        pbd_vec2 ab = vec2_sub(parts[atts[i].b].position, pa);
        float len = vec2_length(ab);
        pbd_vec2 p = vec2_add(pa, vec2_scale(ab, atts[i].t));
        if (len > PBD_EPSILON)
            p = vec2_add(p, vec2_scale(vec2_skew(ab), atts[i].offset / len));
        points[n + i] = p;
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
static float catmull_rom_f(float p0, float p1, float p2, float p3, float u)
{
    float u2 = u * u;
    float u3 = u2 * u;
    return 0.5f * (2.f * p1 + (-p0 + p2) * u + (2.f * p0 - 5.f * p1 + 4.f * p2 - p3) * u2 + (-p0 + 3.f * p1 - 3.f * p2 + p3) * u3);
}

//-----------------------------------------------------------------------------------------------------------------------------
static pbd_vec2 sample_channel(const pbd_key* keys, uint32_t n, float t)
{
    if (n == 1)
        return keys[0].value;
    uint32_t i = 0;
    while (i + 1 < n && t > keys[i + 1].time)
        ++i;
    float u = (t - keys[i].time) / (keys[i + 1].time - keys[i].time);
    u = float_clamp(u, 0.f, 1.f);
    if (n == 2)
        return vec2_lerp(keys[i].value, keys[i + 1].value, u);
    pbd_vec2 p0 = keys[i > 0 ? i - 1 : 0].value;
    pbd_vec2 p1 = keys[i].value;
    pbd_vec2 p2 = keys[i + 1].value;
    pbd_vec2 p3 = keys[i + 2 < n ? i + 2 : n - 1].value;
    return (pbd_vec2){catmull_rom_f(p0.x, p1.x, p2.x, p3.x, u), catmull_rom_f(p0.y, p1.y, p2.y, p3.y, u)};
}

//-----------------------------------------------------------------------------------------------------------------------------
void pbd_clip_sample(const pbd_rig* rig, uint32_t clip, float time, float weight, pbd_instance* instance)
{
    const pbd_rig_header* h = rig_header_const(rig);
    assert(clip < h->counts[PBD_RIG_CLIPS]);
    const pbd_clip* clips = rig_array_const(rig, PBD_RIG_CLIPS);
    const pbd_clip* c = &clips[clip];
    float t = c->loop ? fmodf(time, c->duration) : float_clamp(time, 0.f, c->duration);

    const pbd_channel* chs = rig_array_const(rig, PBD_RIG_CHANNELS);
    const pbd_key* keys = rig_array_const(rig, PBD_RIG_KEYS);
    pbd_vec2* tgt = inst_array(instance, h, PBD_INST_POSE_TARGET);
    for (uint32_t i = 0; i < c->num_channels; ++i)
    {
        const pbd_channel* ch = &chs[c->first_channel + i];
        pbd_vec2 sampled = sample_channel(&keys[ch->first_key], ch->num_keys, t);
        tgt[ch->pose] = vec2_lerp(tgt[ch->pose], sampled, weight);
    }
}

//-----------------------------------------------------------------------------------------------------------------------------
static bool foot_released(const pbd_rig_header* h, const pbd_pose_constraint* poses, const float* stiff, uint32_t foot)
{
    for (uint32_t p = 0; p < h->counts[PBD_RIG_POSE]; ++p)
        if (poses[p].particle == foot && stiff[p] > 0.f)
            return true;
    return false;
}

//-----------------------------------------------------------------------------------------------------------------------------
uint32_t pbd_gait_update(const pbd_rig* rig, pbd_instance* instance, float dt, pbd_footfall* events, uint32_t max_events)
{
    const pbd_rig_header* h = rig_header_const(rig);
    uint32_t nlegs = h->counts[PBD_RIG_LEGS];
    if (nlegs == 0 || h->root_particle == PBD_INVALID || dt <= 0.f)
        return 0;

    pbd_particle* parts = inst_array(instance, h, PBD_INST_PARTICLES);
    const pbd_rig_particle* rparts = rig_array_const(rig, PBD_RIG_PARTICLES);
    const pbd_leg* legs = rig_array_const(rig, PBD_RIG_LEGS);
    const pbd_pose_constraint* poses = rig_array_const(rig, PBD_RIG_POSE);
    const float* stiff = inst_array_const(instance, h, PBD_INST_POSE_STIFF);
    float* progress = inst_array(instance, h, PBD_INST_LEG_PROGRESS);
    pbd_vec2* start = inst_array(instance, h, PBD_INST_LEG_START);
    pbd_vec2* target = inst_array(instance, h, PBD_INST_LEG_TARGET);

    pbd_frame root = frame_of(h, parts);
    const pbd_frame* prev_root = inst_array_const(instance, h, PBD_INST_PREV_ROOT);
    pbd_vec2 vel = vec2_scale(vec2_sub(root.position, prev_root->position), 1.f / dt);
    pbd_vec2 root_rest = rparts[h->root_particle].rest_position;
    float ca = root.forward.x;
    float sa = root.forward.y;
    uint32_t emitted = 0;

    for (uint32_t i = 0; i < nlegs; ++i)
    {
        pbd_particle* foot = &parts[legs[i].foot];

        if (foot_released(h, poses, stiff, legs[i].foot))
        {
            foot->inv_mass = rparts[legs[i].foot].inv_mass;
            progress[i] = -1.f;
            continue;
        }

        if (progress[i] >= 0.f)
        {
            progress[i] += dt / legs[i].duration;
            if (progress[i] >= 1.f)
            {
                progress[i] = -1.f;
                foot->position = target[i];
                if (emitted < max_events)
                    events[emitted++] = (pbd_footfall){.leg = i, .position = target[i]};
            }
            else
                foot->position = vec2_lerp(start[i], target[i], progress[i]);
            foot->inv_mass = 0.f;
            continue;
        }

        foot->inv_mass = 0.f;
        pbd_vec2 offset = vec2_sub(rparts[legs[i].foot].rest_position, root_rest);
        pbd_vec2 ideal = {root.position.x + offset.x * ca - offset.y * sa, root.position.y + offset.x * sa + offset.y * ca};
        if (vec2_distance(foot->position, ideal) <= legs[i].threshold)
            continue;

        bool deferred = false;
        for (uint32_t j = 0; j < nlegs && !deferred; ++j)
            deferred = progress[j] >= 0.f;
        if (deferred)
            continue;

        for (uint32_t k = 0; k < nlegs; ++k)
        {
            if (legs[k].group != legs[i].group || progress[k] >= 0.f || foot_released(h, poses, stiff, legs[k].foot))
                continue;
            start[k] = parts[legs[k].foot].position;
            pbd_vec2 off = vec2_sub(rparts[legs[k].foot].rest_position, root_rest);
            pbd_vec2 idl = {root.position.x + off.x * ca - off.y * sa, root.position.y + off.x * sa + off.y * ca};
            target[k] = vec2_add(idl, vec2_scale(vel, legs[k].duration));
            progress[k] = 0.f;
        }
    }
    return emitted;
}

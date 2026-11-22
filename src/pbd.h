#ifndef PBD_H
#define PBD_H

#include <stdbool.h>
#include <stdint.h>

//-----------------------------------------------------------------------------
#define PBD_VERSION "0.5.1"

// sentinel returned by the builder and lookup functions on failure / miss
#define PBD_INVALID (UINT32_MAX)

typedef struct pbd_vec2 { float x, y; } pbd_vec2;
typedef struct pbd_particle { pbd_vec2 position; float inv_mass; } pbd_particle;
typedef struct pbd_transform { pbd_vec2 position; float rotation; } pbd_transform;     // instancing placement
typedef struct pbd_frame { pbd_vec2 position, forward; } pbd_frame;                   // root frame, forward normalized
typedef struct pbd_key { float time; pbd_vec2 value; } pbd_key;                       // root-local value, like the rest pose
typedef struct pbd_footfall { uint32_t leg; pbd_vec2 position; } pbd_footfall;       // emitted on landing

typedef enum pbd_error_code { PBD_OK, PBD_ERROR_CAPACITY, PBD_ERROR_INDEX, PBD_ERROR_DUPLICATE_ID, PBD_ERROR_VALUE } pbd_error_code;
typedef enum pbd_kind { PBD_KIND_PARTICLE, PBD_KIND_DISTANCE, PBD_KIND_ANGLE, PBD_KIND_ELBOW, PBD_KIND_IK, PBD_KIND_POSE,
                        PBD_KIND_MOTOR, PBD_KIND_SLIDER, PBD_KIND_LEG, PBD_KIND_ATTACHMENT, PBD_KIND_CLIP, PBD_KIND_CHANNEL,
                        PBD_KIND_RIG } pbd_kind;
typedef struct pbd_error { pbd_error_code code; pbd_kind kind; uint32_t ordinal; } pbd_error;

typedef struct pbd_rig pbd_rig;             // opaque, = start of the user's buffer
typedef struct pbd_instance pbd_instance;   // same

//-----------------------------------------------------------------------------
// Rig building.
//
// The user allocates a buffer of pbd_rig_size(capacity) bytes, initializes it
// with pbd_rig_init, then fills it with the add functions. The rig is read-only
// after building; all mutable state lives in instances.
//
// Build checks stay on in release: the rig holds a sticky error (the first
// failure), later mutating calls do nothing, and add calls return PBD_INVALID.
// Check pbd_rig_error once after building; it also live-checks that the root
// was set.

typedef struct pbd_rig_capacity
{
    uint32_t particles, distance, angle, elbow, ik, pose, motor, slider, legs, attachments, clips, channels, keys;
} pbd_rig_capacity;

uint32_t pbd_rig_size(const pbd_rig_capacity* capacity);
pbd_rig* pbd_rig_init(void* buffer, const pbd_rig_capacity* capacity);        // the rig lives in buffer
void     pbd_rig_set_root(pbd_rig* rig, uint32_t particle, uint32_t forward);
void     pbd_rig_set_solver(pbd_rig* rig, uint32_t iterations, float substep_distance);   // 0: no substepping
uint32_t pbd_rig_add_particle(pbd_rig* rig, uint32_t id, pbd_vec2 rest_position, float inv_mass, float radius);
uint32_t pbd_rig_add_distance(pbd_rig* rig, uint32_t p0, uint32_t p1, float min_distance, float max_distance, float stiffness);
uint32_t pbd_rig_add_angle(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float min_angle, float max_angle, float stiffness, bool signed_angle);
uint32_t pbd_rig_add_elbow(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float rest_winding, float min_angle, float stiffness);
uint32_t pbd_rig_add_ik(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float radius0, float radius1, float direction);
uint32_t pbd_rig_add_pose(pbd_rig* rig, uint32_t particle, float stiffness);                        // target = rest position
uint32_t pbd_rig_add_attachment(pbd_rig* rig, uint32_t id, uint32_t a, uint32_t b, float t, float offset);   // lerp(a, b, t) + normal(a->b) * offset
uint32_t pbd_rig_add_motor(pbd_rig* rig, uint32_t id, uint32_t p0, uint32_t p1, uint32_t p2, float speed);   // rotates p2 around p1, at most speed rad/s
uint32_t pbd_rig_add_slider(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float min, float max);      // keeps p2 on the p0->p1 line at t in [min, max]
uint32_t pbd_rig_add_clip(pbd_rig* rig, uint32_t id, float duration, bool loop);
uint32_t pbd_rig_add_channel(pbd_rig* rig, uint32_t particle, const pbd_key* keys, uint32_t num_keys);      // to the last added clip, keys are copied
uint32_t pbd_rig_add_leg(pbd_rig* rig, uint32_t hip, uint32_t knee, uint32_t foot, float threshold, float duration, uint32_t group);
pbd_error pbd_rig_error(const pbd_rig* rig);    // {code, kind, ordinal} of the first failed call, code PBD_OK if none

//-----------------------------------------------------------------------------
// Rig accessors.

uint32_t pbd_rig_num_particles(const pbd_rig* rig);
const float* pbd_rig_radii(const pbd_rig* rig);                 // per particle, for renderers and other instances' hooks
uint32_t pbd_rig_find(const pbd_rig* rig, uint32_t id);         // particle / attachment / motor / clip lookup; index into that kind's array
uint32_t pbd_id(const char* name);                              // FNV-1a 32-bit

//-----------------------------------------------------------------------------
// Instance.
//
// The user allocates pbd_instance_size(rig) bytes and initializes with
// pbd_instance_init, which places the rig's rest pose at a transform. Instances
// hold no pointers, so a pool of them is a flat array and swap-to-last delete
// is a memcpy.

uint32_t pbd_instance_size(const pbd_rig* rig);
pbd_instance* pbd_instance_init(const pbd_rig* rig, pbd_transform transform, void* buffer);    // the instance lives in buffer
pbd_particle* pbd_instance_particles(const pbd_rig* rig, pbd_instance* instance);             // game writes drivers here
pbd_frame pbd_instance_root(const pbd_rig* rig, const pbd_instance* instance);

// pose constraint state, addressed by particle index (the particle must have a pose constraint)
void     pbd_instance_reset_pose(const pbd_rig* rig, pbd_instance* instance);
void     pbd_instance_set_motor(const pbd_rig* rig, pbd_instance* instance, uint32_t motor, float target_angle);
void     pbd_instance_set_target(const pbd_rig* rig, pbd_instance* instance, uint32_t particle, pbd_vec2 world_position);
void     pbd_instance_set_stiffness(const pbd_rig* rig, pbd_instance* instance, uint32_t particle, float stiffness);

// samples a clip's channels into the instance's pose targets: target = lerp(target, sampled, weight),
// so layering order is call order (crossfade A -> B: sample A at weight 1, then B at weight s)
void     pbd_clip_sample(const pbd_rig* rig, uint32_t clip, float time, float weight, pbd_instance* instance);

// Advances the gait (pipeline step 4, before solve): keeps feet planted until their ideal position
// drifts past the leg's threshold, then steps them to a target predicted ahead of the root motion
// (ideal + root velocity * duration). Legs share a group: any leg past its threshold steps all legs
// of the group, and one group steps at a time. The gait owns the foot's inv_mass (0 planted or
// stepping, rest mass while the game raises the foot's pose stiffness) and writes the stepping
// foot's position. Returns the number of footfalls written to events.
uint32_t pbd_gait_update(const pbd_rig* rig, pbd_instance* instance, float dt, pbd_footfall* events, uint32_t max_events);

// optional hook called at the start of each iteration, before the constraints
// (so bone lengths and limits keep the last word); user code must respect inv_mass
typedef void (*pbd_iterate_fn)(void* user, pbd_particle* particles, const float* radii, uint32_t num_particles);

void     pbd_instance_solve(const pbd_rig* rig, pbd_instance* instance, float dt, pbd_iterate_fn iterate, void* user);  // iterate may be NULL

//-----------------------------------------------------------------------------
// Skinning: world-space export. points[0..num_particles) are the particles
// (draw them with pbd_rig_radii), the following points are the attachments in
// rig order. What to draw with them is the renderer's business.

uint32_t pbd_skin_num_points(const pbd_rig* rig);
void     pbd_skin_evaluate(const pbd_rig* rig, const pbd_instance* instance, pbd_vec2* points);

#endif // PBD_H

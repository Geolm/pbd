# 2D Procedural Animation Library — Overview Plan

## Goal

A portable C11 library to animate procedural 2D **creatures** and constraint-driven **mechanisms** with position-based
constraints.
- Reference creature: a **lizard** (spine, tail, 4 IK legs, head steered by the game through its pose target, so clips
  like a lunge can blend on top; a pinned head would ignore its pose).
- Reference mechanisms: a **self-closing swing door** and a **sliding door**.

The library is the product. Rendering, windowing, file formats and the editor/viewer are out of scope: rigs are built
through the API, and the library outputs world-space points (particles with their radius, attachment hook points)
that any renderer can consume.

## Principles

- **Single file, no dependencies.** `pbd.h` + `pbd.c`, C standard library only (`math.h`, `stdint.h`, `stdbool.h`, `assert.h`).
- **The solver has the last word.** Keyframes and procedural logic drive *inputs* (targets, pose, motors, parameters),
  never particle positions directly. Bone lengths, joint limits and winding always hold.
- **One rig model for everything.** A creature is a rig with legs and clips; a mechanism is a rig with pinned anchors,
  limits and motors. Same instance, solve and skinning code.
- **No inertia (V1).** Purely positional; the lag/follow look comes from chained constraints solved head → tail.
  An opt-in Verlet step can be reconsidered later if secondary motion looks too stiff.
- **Frame-rate independent.** Only what evolves over time sees `dt`: motors use angular speeds, gait uses durations,
  clips use absolute time. Hard constraints (stiffness 1) are pure projections with no time. Every stiffness < 1 is
  authored at 60 Hz for a full solve and converted once per solve: `k' = 1 - (1 - k)^(dt * 60 / iterations)`,
  which makes it independent of both frame rate and iteration count. The rig stays read-only, so the internal
  constraint solvers take the converted stiffness as a parameter.
  Hard chains still depend on how far drivers move per solve (a fast head cuts corners at low frame rate), so the solve
  **substeps**: `ceil(max driver displacement / substep_distance)` substeps, where drivers are pinned particles and pose
  targets (the head is steered through its pose target), both interpolated from their previous value, each substep
  running the full iteration count with `dt / substeps`.
- **Rig = template, instance = creature or mechanism.** The library instantiates any number of instances from one rig.
  The rig is never written after it is built; all mutable state lives in the instance.
- **Rigs are built through the API.** Ad-hoc `pbd_rig_add_*` functions; reading a rig from JSON or any other format is
  the user's code (the future viewer will use sj.h).
- **Caller-provided memory.** No allocation in the library; functions report required sizes.
- **Fixed solve order** by constraint type; order inside a type is the order of the `add` calls.
- **Top-down view (V1).** No gravity, no mirroring: rotation covers every heading. Side view is a V2 candidate
  (gravity, which likely needs inertia, plus mirroring); V1 must not block it. The previous positions kept for substepping
  are also what a Verlet step would need.
- **Parallel-ready, single-threaded.** No threading code, but instances can be updated concurrently (see below).
- **Renderer-agnostic skinning:** everything drawable is defined by points.

## Files

| File | Content |
|---|---|
| `src/pbd.h` | public API: `pbd_vec2`, rig builder, instance, animation, gait, skinning |
| `src/pbd.c` | implementation; vec2 helpers (the used subset of `vec2.h`) and constraint solvers are `static` |
| `tests/` | headless unit tests with greatest.h (test-only dependency), reference rigs (lizard, swing door, sliding door) built with the API, ASan build |

The existing public `solve_*` functions and unprefixed constraint structs become `static` in `pbd.c`, as do the vec2
helpers it uses (`pbd_vec2` stays the public struct). The C++ operator-overload block inherited from the old `vec2.h`
is removed (AGENTS.md forbids operator overloading), and `tests/test_vec2.c` goes with it. The vec2 merge into
`pbd.h` already happened; `aabb.h` no longer exists.

## Core concepts

### Identifiers
- The library never sees names. Named entries (particles, attachments, motors, clips) get a 32-bit id when added;
  id 0 means unnamed. `pbd_id(name)` = FNV-1a 32-bit hash is a helper; game code computes ids once at init.
- Ids are unique across all kinds (a duplicate is a build error), so one `pbd_rig_find` serves every kind. A name reused
  across kinds (a particle and a motor both named "tip") is therefore a build error; a loader can prefix names with the
  kind if it needs to. `pbd_rig_find` returns the index into that kind's array; the caller knows which kind it looks up.
- All indices are `uint32_t`, in the API and in storage. Measured cost vs `uint16_t`: +4 to 8 bytes per constraint,
  ~350 bytes per lizard rig, shared by all instances (instances store no indices).

### Errors
- Only rig building can fail on data; a valid rig can't make the runtime fail. Runtime misuse (e.g. `set_target` on a
  particle without pose constraint) is a programmer error: asserts.
- Build checks stay on in release, since rigs come from user-edited data files. The rig holds a **sticky error**: the
  first one is kept, later mutating calls do nothing (`add` returns `PBD_INVALID` = `UINT32_MAX`; `set_root` /
  `set_solver` are ignored). The user checks `pbd_rig_error` once after building.
- Codes: `PBD_ERROR_CAPACITY`, `PBD_ERROR_INDEX`, `PBD_ERROR_DUPLICATE_ID`, `PBD_ERROR_VALUE` (min > max, negative length,
  a second pose constraint on one particle...). The error also records the failing entry's kind and ordinal
  ("distance #12"), so a loader can point at the source entry. No log callback, no formatting in the library.
- "Root not set" is not a failure of `pbd_rig_set_root` (void; an invalid index there is a sticky `PBD_ERROR_INDEX`,
  `PBD_KIND_RIG`), so `pbd_rig_error` reports the sticky error if any, else live-checks that the root was set
  (`PBD_ERROR_VALUE`, `PBD_KIND_RIG`). One query answers both "is my build clean" and "is my rig complete".

### Memory
The library owns no memory: no scratch, no growth, nothing hidden. The user allocates two kinds of flat blocks
(malloc, arena, static array, pool...) and frees them; the library lays out flat arrays inside.
- **Rig:** `pbd_rig_size(&capacity)` → user allocates → `pbd_rig_init(buffer, &capacity)` returns `pbd_rig*` = the buffer.
  The buffer starts with a header (counts, capacities, array byte offsets, instance layout, error), then one flat array per
  kind. Each `add` fills the next slot; unused capacity is wasted, not an error.
- **Instance:** `pbd_instance_size(rig)` (actual counts, rounded to 64) → user allocates → `pbd_instance_init` returns
  `pbd_instance*` = the buffer. Opaque; its array offsets are stored once in the rig header, so the instance holds no
  layout data.
- **No internal pointers, only offsets:** both blocks are position-independent. A pool of instances with swap-to-last
  delete is a `memcpy`; instances never reference each other, so moving one breaks nothing (game handles are the game's
  business). A rig can be copied, or saved and reloaded as raw bytes (possible, not a promised format).
- One layout function serves both size and init, so they can't disagree.
- Alignment: 4 bytes required (every stored field is 4 bytes, no padding); 64-byte-aligned pool base recommended.
- Per-call buffers are the caller's: footfall events, skin points (`pbd_skin_num_points`).

### Particles and constraints
`pbd_particle` (position, inv_mass). Pinned particles (`inv_mass = 0`) are hard drivers written by the
game or the gait; soft targets use the `pose` constraint.

### Root frame (instancing reference)
The 2D equivalent of the pelvis: `root = {particle, forward}` (lizard: shoulder girdle → neck; door: hinge → wall reference).
- Rest pose is authored in rig-local space (root at origin, facing +x).
- Instancing applies a transform (position, rotation) to the rest pose. No scale in V1: every rig length is shared and
  read-only, so another size is another rig.
- At runtime the root frame is rebuilt from the two particles; it is the space for pose targets, clip keys and gait rest offsets.
  For a mechanism both root particles are pinned, so the root frame is its fixed world placement.

### Instances and parallelism
- An instance holds everything that changes per instance: particles and their previous positions, pose targets and their previous values,
  motor targets and current angles, gait state, previous root frame.
- `pbd_instance_init` places the rest pose at a transform. Sizes are rounded to 64 bytes so instances packed in one
  array never share a cache line.
- Every function takes `const pbd_rig*` + one `pbd_instance*`, no global or shared scratch state, events go to caller buffers.
  Two instances can therefore be updated on two threads with no synchronization — the natural unit of parallelism.
- Instances never reference each other. Interactions (a lizard pushing a door, an object stuck to another) go through
  the game: read one instance, write a particle or target of the other, or use the iteration hook (see below).
- **Not planned: parallel solve inside one rig** (graph coloring of constraints with no particle in common). A creature
  is ~50 particles / ~100 constraints, far below threading overhead, and coloring replaces the sequential head → tail
  Gauss-Seidel order with red/black passes, so corrections propagate fewer links per iteration and the follow look
  changes (more iterations needed). If ever needed, coloring is a build-time reordering of the rig's constraint arrays,
  with no API change.

### Pose constraint (new)
`{particle, local_target, stiffness}`: pulls a particle toward a root-local position. The rest pose is the default
pose. Stiffness is the blend weight between authored (1) and procedural (0) motion; on a mechanism it is the return
spring (self-closing door). At most one pose constraint per particle (`PBD_ERROR_VALUE`), so `set_target` /
`set_stiffness` map one-to-one with particles.

### Mechanisms
Motion without keyframes comes from constraints plus runtime inputs:
- **Angle limits:** existing signed angle constraint against a pinned reference particle (door opening range).
- **Return spring:** pose constraint toward the rest pose.
- **Motor (new):** `{p0, p1, p2, speed}` rotates p2 around p1 toward a target angle between p1→p0 and p1→p2 (same
  convention as the angle constraint, 0 = rest along the reference), at most `speed` rad/s.
  The target is per-instance state set at runtime (`pbd_instance_set_motor`); continuous rotation (windmill, gear) = the game
  advances the target. The instance keeps the motor's current angle, advanced toward the target by at most `speed * dt`
  once per (sub)step; inside the iterations the motor is a hard angle constraint at that angle, so speed doesn't depend
  on the iteration count and never overshoots. Use cases: automatic door, drawbridge, lever.
- **Slider (new):** `{p0, p1, p2, min, max}` keeps p2 on the line p0→p1 at parameter `t ∈ [min, max]`.
  Use cases: sliding door, piston, elevator.
- **Rigid parts:** distance constraints with `min = max`.
- **External push:** the game writes a particle (pinned) or a pose target; the limits keep the result valid.

Example swing door: `wall_ref` and `hinge` pinned, `tip` free; distance `hinge–tip` rigid, angle `[0°, 100°]`, pose spring on `tip`.

### Iteration hook
The library does no collision detection and has no cross-instance constraints; it offers one hook instead, because
contacts and links must be resolved inside the solver loop.
- `pbd_instance_solve` takes an optional `pbd_iterate_fn`, called at the start of each iteration (before the constraints,
  so bone lengths and limits keep the last word). It receives the instance particles and the rig's particle radii.
  The user code must respect `inv_mass`.
- **Collisions:** resolved with whatever the user likes (box2d, cute_c2, custom). Two-way contact (lizard pushes door)
  comes from the solve order the game picks: solve the door with the lizard's circles as colliders, then the lizard
  with the door panel.
- **Cross-instance links, two-way** (two creatures tied by a rope): the hook projects a distance between one of its
  particles and the other instance's current position, taken as a fixed point; the game solves the other instance with
  the mirror hook. ~5 lines of user code.
- **Cross-instance links, one-way** ("stuck to": arrow in the lizard, carried object): no hook needed. The game solves A,
  then pins B's particle on one of A's points (particle or attachment hook point; two pinned particles also carry the
  rotation), then solves B.
- Threads: a hook reading only its own instance and read-only data keeps instances parallel. Linked instances read each
  other, so the game solves them sequentially: the unit of parallelism becomes a group of linked instances.

### Skinning
The library exports points; what to draw with them is the renderer's business.
1. **Particles** are points, with their rig radius.
2. **Attachments** are derived hook points on a bone (particle pair `a, b`): `lerp(a, b, t) + normal(a→b) * offset`.
3. Evaluation is one linear pass: `points[0..num_particles)` = particles, `points[num_particles + i]` = attachment `i`.

Drawing primitives and weighted vertex skinning (meshes/sprites) are out of scope.

### Animation clips
- Rig storage: `clips[] {id, duration, loop, first_channel, num_channels}`, `channels[] {pose, first_key, num_keys}`,
  `keys[] {time, pbd_vec2 value}`, values root-local like the rest pose.
- `pbd_rig_add_clip` appends a clip with no channel; `pbd_rig_add_channel` adds a channel to the last added clip (keeps
  channels contiguous), resolves the particle's pose constraint and copies the keys. No pose constraint on the particle
  is `PBD_ERROR_INDEX`; no key, decreasing times or times outside `[0, duration]` is `PBD_ERROR_VALUE`.
- Time belongs to the caller: no playback state in the library. Looping clips wrap `t`, others clamp to their ends.
- Clips only move pose targets. Stiffness and constraint parameter channels (distance length, skin radius) are V2.
- Catmull-Rom interpolation only (smooth without tangents).
- Sampling is a pure function; blending is `target = lerp(target, sampled, weight)` into the instance's pose targets,
  so layering order is the call order (crossfade A → B: A at weight 1, then B at weight `s`).
- No additive clips, state machines, blend trees or tangent editing in the library.

### Gait
Per leg: hip, knee, foot particles, rest foot offset (root-local), step threshold, step duration, gait group.
- Foot stays planted (pinned) until its ideal position drifts beyond the threshold, then steps along an interpolated path.
- The step aims ahead of the motion: `ideal + root_velocity * duration`, root velocity derived from the previous root
  frame (no inertia needed). Otherwise feet trail behind a moving body.
- Legs in the same group step together: when ANY leg's drift in a group exceeds its threshold, all legs of the group
  step at once, each to its own predicted target. Only one group steps at a time: a ready group defers its step while
  another group is mid-step, so groups alternate (lizard: diagonal pairs FL+RR / FR+RL).
- The gait is the only writer of a foot's `inv_mass`: 0 while planted or stepping, rest mass restored otherwise.
- IK places the knee.
- **Animated foot** (threat display, swipe, scratching, digging): feet are authored with pose stiffness 0. When the game
  raises a foot's pose stiffness above 0 (`pbd_instance_set_stiffness`), the gait releases it (unpinned, rest mass) and
  a clip or the game moves its pose target. When the stiffness is back to 0 (reset every frame), the gait plants the
  foot where it is and resumes stepping past the threshold.
- Emits footfall events (on landing, when a step completes) into a caller-provided buffer.

## Per-frame pipeline

```
1. reset    : pbd_instance_reset_pose (pose targets and stiffness back to rest)
2. game     : set pose targets (head, pushed door tip) and stiffness (animated foot), pinned drivers, motor targets, read root frame
3. anim     : sample/blend clips into pose targets
4. gait     : advance feet (planted / stepping path), set foot mass, emit footfall events
5. solve    : per substep: interpolate pinned particles and pose targets, advance motors,
              then per iteration: iteration hook → pose → motor → distance → slider → angle → elbow → ik
6. skin     : evaluate points; renderer consumes points + radii
```
Steps 3 and 4 are skipped for rigs without clips or legs.

## API sketch (to be approved)

A complete example exercising every feature (lizards, doors, motor, clips, gait, hooks, links, pool, skinning) is in
[USAGE.md](USAGE.md).

Public types:

```c
typedef struct pbd_vec2 { float x, y; } pbd_vec2;
typedef struct pbd_particle { pbd_vec2 position; float inv_mass; } pbd_particle;
typedef struct pbd_transform { pbd_vec2 position; float rotation; } pbd_transform;     // instancing placement
typedef struct pbd_frame { pbd_vec2 position, forward; } pbd_frame;                   // root frame, forward normalized
typedef struct pbd_key { float time; pbd_vec2 value; } pbd_key;                       // value root-local
typedef struct pbd_footfall { uint32_t leg; pbd_vec2 position; } pbd_footfall;
typedef enum pbd_error_code { PBD_OK, PBD_ERROR_CAPACITY, PBD_ERROR_INDEX, PBD_ERROR_DUPLICATE_ID, PBD_ERROR_VALUE } pbd_error_code;
typedef enum pbd_kind { PBD_KIND_PARTICLE, PBD_KIND_DISTANCE, PBD_KIND_ANGLE, PBD_KIND_ELBOW, PBD_KIND_IK, PBD_KIND_POSE, PBD_KIND_MOTOR,
                        PBD_KIND_SLIDER, PBD_KIND_LEG, PBD_KIND_ATTACHMENT, PBD_KIND_CLIP, PBD_KIND_CHANNEL, PBD_KIND_RIG } pbd_kind;
typedef struct pbd_error { pbd_error_code code; pbd_kind kind; uint32_t ordinal; } pbd_error;   // PBD_KIND_RIG: root/solver
typedef struct pbd_rig pbd_rig;             // opaque, = start of the user's buffer
typedef struct pbd_instance pbd_instance;   // same
```

Rig building. Add functions take plain parameters, so the storage structs stay private; each returns the new entry's index.

```c
typedef struct pbd_rig_capacity { uint32_t particles, distance, angle, elbow, ik, pose, motor, slider, legs, attachments, clips, channels, keys; } pbd_rig_capacity;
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
uint32_t pbd_rig_add_motor(pbd_rig* rig, uint32_t id, uint32_t p0, uint32_t p1, uint32_t p2, float speed);
uint32_t pbd_rig_add_slider(pbd_rig* rig, uint32_t p0, uint32_t p1, uint32_t p2, float min, float max);
uint32_t pbd_rig_add_leg(pbd_rig* rig, uint32_t hip, uint32_t knee, uint32_t foot, float threshold, float duration, uint32_t group);
uint32_t pbd_rig_add_attachment(pbd_rig* rig, uint32_t id, uint32_t a, uint32_t b, float t, float offset);
uint32_t pbd_rig_add_clip(pbd_rig* rig, uint32_t id, float duration, bool loop);
uint32_t pbd_rig_add_channel(pbd_rig* rig, uint32_t particle, const pbd_key* keys, uint32_t num_keys);  // to the last added clip, keys copied
pbd_error pbd_rig_error(const pbd_rig* rig);    // {code, kind, ordinal} of the first failed call, code PBD_OK if none
```

Runtime:

```c
uint32_t pbd_instance_size(const pbd_rig* rig);
pbd_instance* pbd_instance_init(const pbd_rig* rig, pbd_transform transform, void* buffer);    // the instance lives in buffer
pbd_particle* pbd_instance_particles(const pbd_rig* rig, pbd_instance* instance);             // game writes drivers here
pbd_frame pbd_instance_root(const pbd_rig* rig, const pbd_instance* instance);
void     pbd_instance_reset_pose(const pbd_rig* rig, pbd_instance* instance);
void     pbd_instance_set_motor(const pbd_rig* rig, pbd_instance* instance, uint32_t motor, float target_angle);
void     pbd_instance_set_target(const pbd_rig* rig, pbd_instance* instance, uint32_t particle, pbd_vec2 world_position);  // particle must have a pose constraint
void     pbd_instance_set_stiffness(const pbd_rig* rig, pbd_instance* instance, uint32_t particle, float stiffness);    // same
void     pbd_clip_sample(const pbd_rig* rig, uint32_t clip, float time, float weight, pbd_instance* instance);
uint32_t pbd_gait_update(const pbd_rig* rig, pbd_instance* instance, float dt, pbd_footfall* events, uint32_t max_events);
typedef void (*pbd_iterate_fn)(void* user, pbd_particle* particles, const float* radii, uint32_t num_particles);
void     pbd_instance_solve(const pbd_rig* rig, pbd_instance* instance, float dt, pbd_iterate_fn iterate, void* user);  // iterate may be NULL
uint32_t pbd_skin_num_points(const pbd_rig* rig);                // particles + attachments
void     pbd_skin_evaluate(const pbd_rig* rig, const pbd_instance* instance, pbd_vec2* points);
uint32_t pbd_id(const char* name);                              // FNV-1a 32-bit
uint32_t pbd_rig_find(const pbd_rig* rig, uint32_t id);         // particle / attachment / motor / clip lookup; index into that kind's array
uint32_t pbd_rig_num_particles(const pbd_rig* rig);
const float* pbd_rig_radii(const pbd_rig* rig);                 // per particle, for renderers and other instances' hooks
```

Example: swing door.

```c
pbd_rig_capacity capacity = {.particles = 3, .distance = 1, .angle = 1, .pose = 1};
pbd_rig* door = pbd_rig_init(malloc(pbd_rig_size(&capacity)), &capacity);
uint32_t hinge = pbd_rig_add_particle(door, 0, (pbd_vec2){0.f, 0.f}, 0.f, 0.f);
uint32_t wall  = pbd_rig_add_particle(door, 0, (pbd_vec2){10.f, 0.f}, 0.f, 0.f);
uint32_t tip   = pbd_rig_add_particle(door, pbd_id("tip"), (pbd_vec2){80.f, 0.f}, 1.f, 4.f);
pbd_rig_set_root(door, hinge, wall);
pbd_rig_add_distance(door, hinge, tip, 80.f, 80.f, 1.f);
pbd_rig_add_angle(door, wall, hinge, tip, 0.f, 1.745f, 1.f, true);
pbd_rig_add_pose(door, tip, 0.1f);
assert(pbd_rig_error(door).code == PBD_OK);
```

## Milestones

Each milestone ships with behavior tests and passes under ASan.

| # | Milestone | Content | LoC | Benefit | Efficiency |
|---|---|---|---|---|---|
| 0 | Foundations | (CMake, greatest, ASan and constraint tests already exist; vec2 already merged into `pbd.h`.) Make solvers + constraint structs `static` in `pbd.c`; internal solvers take the converted stiffness as a parameter; internalize the vec2 subset, drop the C++ operator-overload block and `tests/test_vec2.c`; fix elbow wrong-winding (folds instead of straightening), signed angle ±π wrap, IK unreachable (straighten toward target); introduce version 0.1.0 (`PBD_VERSION` in `pbd.h`) | ~150 | correctness | required |
| 1 | Rig & instance | capacity/size, rig builder (particles, distance, angle, elbow, ik, pose), sticky build errors, ids + find, root frame, instancing transform, fixed-order solve, substepping, pose constraint (dt-converted), set_target / set_stiffness, iteration hook, rig accessors | ~162 | 30% | ~185 |
| 2 | Skinning | attachments, point evaluation | ~30 | 15% | ~500 |
| 3 | Mechanisms | motor, slider; swing and sliding door rigs + tests | ~60 | 20% | ~330 |
| 4 | Animation | clips and channels (pose targets only), Catmull-Rom sampling, blending, reset pose | ~105 | 20% | ~190 |
| 5 | Gait | legs, stepping, predictive step target, groups, foot mass ownership, footfall events | ~120 | 25% | ~210 |
| 6 | Lizard | lizard rig built in tests + end-to-end tests (feet planted while body moves, constraints hold, lunge clip) | tests | validation | required |

Total library code: ~475 LoC (excluding tests).

## Test strategy

V1 tests are **headless unit tests** written with greatest.h (single executable `unit_tests`, run under ASan): they
check numbers only, no window, renderer or image output.
V2 will add visual checks (render to images, video capture), since motion quality (natural gait, smooth follow, no
jitter) can't be fully judged from numbers; it comes with the viewer.

- Constraints: limits hold after solve, mass weighting, degenerate inputs (coincident particles) don't produce NaN.
- Memory: an instance copied with `memcpy` to another buffer (swap-to-last delete) gives the same results as the original.
- Builder: `pbd_rig_size` covers exactly what a full set of add calls uses (ASan catches overflow); ids resolve through
  `pbd_rig_find`, unknown ids don't. Each error code is reported with the right kind and ordinal, stays sticky,
  and later adds leave the rig unchanged.
- Instancing: rest pose transformed exactly; root frame recovered from particles; several instances of one rig
  updated interleaved give the same results as updated alone, and the rig bytes are unchanged after a full frame.
- Frame rate: a pose spring and a soft distance constraint reach the same state after 1 s at 30, 60 and 120 Hz,
  and with 2 or 8 iterations (within tolerance). A head target moved along the same path at 30, 60 and 120 Hz gives the same
  body shape (within tolerance), thanks to substepping.
- Mechanisms: pushed door never exceeds its angle range and returns to rest when released; motor reaches its target
  at the configured speed and never overshoots; slider stays on its line within `[min, max]`.
- Motor: reaches its target in the same time with 2 or 8 iterations.
- Iteration hook: a test callback pushing particles out of a disk; a chain dragged across it wraps around with no
  penetration beyond tolerance while its lengths hold. A NULL callback changes nothing. Two instances linked by a
  two-way hook distance converge to that distance, both having moved.
- Skinning: attachment positions follow bone rotation and stretching.
- Animation: exact values at keys, loop wrap, weight 0 / 1 blending.
- Gait: planted foot doesn't move while under threshold; groups never step simultaneously; footfall emitted once per step;
  at constant speed a foot lands ahead of its rest position; a foot with raised stiffness follows its clip while the
  other legs keep stepping, and is planted again where it stands once the stiffness is back to 0.
- End-to-end lizard: steer the head target along a path, all constraints satisfied within tolerance every frame;
  a lunge played while steering moves the head forward in the root frame and back.

## Out of scope

Renderer, drawing primitives, windowing, editor/viewer, file formats (JSON loading belongs to the future viewer, with sj.h),
threading code, parallel solve inside one rig, cross-instance constraints, weighted mesh skinning, additive clips,
animation state machines / blend trees, bezier tangent editing, collision detection (hook only).
V2 candidates: side view (gravity, inertia, mirroring), stiffness and parameter clip channels, per-instance scale,
batched collision, visual tests (render, video capture).

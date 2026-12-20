# pbd

Point-based dynamics in 2D. A small, allocation-free, single-header C11 library
for position-based physics: particles, distance/angle/IK constraints, rigs,
keyframe clips, and collision queries.

## Quick start

```c
// In exactly one .c/.cpp file:
#define PBD_IMPLEMENTATION
#include "pbd.h"

// Everywhere else:
#include "pbd.h"
```

Link with `-lm`. All public symbols have the `pbd_` prefix. Nothing allocates:
you own every array, the library only stores pointers and mutates in place.

## The step loop

![Step loop](docs/step-loop.svg)

```c
#define DT (1.f / 60.f)

pbd_particle particles[3] = {
    {.position = {0, 5}, .previous_position = {0, 5}, .inv_mass = 0.f}, // pinned
    {.position = {0, 4}, .previous_position = {0, 4}, .inv_mass = 1.f},
    {.position = {0, 3}, .previous_position = {0, 3}, .inv_mass = 1.f},
};

pbd_distance_constraint links[2] = {
    {.p0 = 0, .p1 = 1, .min_distance = 1.f, .max_distance = 1.f, .stiffness = 1.f},
    {.p0 = 1, .p1 = 2, .min_distance = 1.f, .max_distance = 1.f, .stiffness = 1.f},
};

pbd_vec2 gravity = {.x = 0.f, .y = -10.f};
for (;;)
{
    particles[2].force = (pbd_vec2) {0.1f, 0.f}; // per-particle force, cleared by integrate

    pbd_integrate(particles, 3, gravity, DT, 0.01f /* damping in [0, 1] */);

    for (uint32_t i = 0; i < 4; ++i)
    {
        pbd_solve_distance_constraint(&links[0], particles, 3);
        pbd_solve_distance_constraint(&links[1], particles, 3);
    }
}
```

Notes:

- `inv_mass == 0` pins a particle. If you unpin one, set
  `previous_position = position` first, or its held position becomes velocity.
- `force` is cleared by `pbd_integrate`, pinned particles included.
- `damping` scales velocity per step (it depends on `dt`).
- Fixed `dt` gives deterministic results on the same binary/platform.
- Constraint corrections write `position` only, never `previous_position`.

## Constraints

All constraints correct particle positions weighted by `inv_mass` and scaled by
`stiffness` in `[0, 1]`. Indices are asserted in debug builds; a bad index is UB
in release.

### Distance

![Distance constraint](docs/constraint-distance.svg)

Keeps `|p0 - p1|` within `[min_distance, max_distance]`. Inside the range there
is no correction; outside, the error is split between the particles by their
inverse masses (`p0` moves less when it is heavier/pinned).

### Angle

![Angle constraint](docs/constraint-angle.svg)

Joint at `p1`, with `p0` and `p2` as the two limbs.

- `signed_angle = true`: clamps the directed angle from `v0 = p0 - p1` to
  `v2 = p2 - p1` to `[min_angle, max_angle]`. `unfold` picks the bound on the
  angle's side of zero, for joint limits near `±π`.
- `signed_angle = false`: unsigned dot-product angle; it only relaxes angles
  above `max_angle` toward `max_angle` (`min_angle` is ignored).
- The correction rotates `p0` and `p2` around `p1`, split by `inv_mass`; `p1`
  itself is not moved.

### IK

![IK constraint](docs/constraint-ik.svg)

Two-bone IK. `radius0 = |p0 - p1|`, `radius1 = |p1 - p2|`. The solver places
`p1` directly (a hard constraint that ignores `inv_mass`) where the two radius
circles around `p0` and `p2` intersect. `direction` (`-1` or `+1`) selects the
elbow solution. If the target is out of reach, `p1` is placed along `p0 -> p2`
at `radius0`, straightening the limb. `p0` and `p2` are expected to be pinned.

## Rigs

A `pbd_rig` is a shared, read-only constraint set solved on any particle array
with the same layout. Use it to run many instances of a skeleton (e.g. ragdolls)
with no per-instance overhead beyond the particles.

```c
pbd_rig rig = {
    .distances = links, .num_distances = 2,
    .angles = joints,   .num_angles = 1,
    .num_particles = 3,
};

pbd_integrate(particles, rig.num_particles, gravity, DT, damping);
pbd_rig_solve(&rig, particles, rig.num_particles, 10 /* iterations */);
```

`pbd_rig_solve` runs distances, then angles, then IK each iteration. Constraints
are solved in array order, so sort them root-to-tip for faster Gauss-Seidel
convergence. The rig stores pointers; the arrays must outlive it.

## Animation clips

A `pbd_clip` drives keyed particles relative to a root particle, so one clip
works for every rig instance wherever it is placed. Keys are sorted by
`particle`, then `time`; the root is not keyed.

```c
pbd_key keys[] = {
    {.particle = 1, .time = 0.f, .offset = {0, -1}},
    {.particle = 1, .time = 0.5f, .offset = {1, 0}},
    {.particle = 2, .time = 0.f, .offset = {0, -2}},
};
pbd_clip clip = {.root = 0, .keys = keys, .num_keys = 3};

pbd_clip_apply(&clip, particles, 3, t, DT);
```

This sets each keyed particle to `root.position + offset(t)` and its previous
position to `root.position + offset(t - DT)`, encoding the clip's velocity.
Keyed particles move even if pinned. Times outside a particle's keys hold the
end key — wrap `t` yourself to loop. Unkeyed particles are untouched.

## Collisions

![Collision queries](docs/collisions.svg)

Collision functions are pure queries. Each returns a `pbd_penetration` whose
`normal * depth` pushes the first shape out of the second; `depth <= 0` means no
contact. Shapes are `pbd_disc`, `pbd_aabb`, and uneven `pbd_capsule`
(`radius0` at `p0`, `radius1` at `p1`, linearly interpolated; `p0 == p1` is a
disc).

```c
pbd_penetration hit = pbd_capsule_vs_aabb(body, ground);
if (hit.depth > 0.f)
{
    // move every particle of the moving shape by hit.normal * hit.depth
    // (scale by the particle's inv_mass for soft contact resolution)
}
```

- `pbd_disc_vs_aabb`: exact.
- `pbd_capsule_vs_aabb`: exact push-out along face normals; `point` is approximate.
- `pbd_capsule_vs_capsule`: exact for uniform capsules; approximate for uneven
  ones, and crossing axes resolve over repeated solver passes.

Typical use: build the capsule from two constrained particles and push the
particles by a mass-weighted share of `normal * depth` during each solver
iteration.

## API at a glance

| Function | Purpose |
|---|---|
| `pbd_integrate` | Advance particles with position Verlet. |
| `pbd_solve_distance_constraint` | Solve one distance constraint. |
| `pbd_solve_angle_constraint` | Solve one angle constraint. |
| `pbd_solve_ik_constraint` | Solve one two-bone IK constraint. |
| `pbd_rig_solve` | Solve a rig on one particle instance. |
| `pbd_clip_apply` | Pose keyed particles from a clip at time `t`. |
| `pbd_disc_vs_aabb`, `pbd_capsule_vs_aabb`, `pbd_capsule_vs_capsule` | Collision queries. |

See `pbd.h` for full documentation on every field and precondition. Version:
`PBD_VERSION` in `pbd.h`.

## Build & test

```sh
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/unit_tests
```

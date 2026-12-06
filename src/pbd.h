#ifndef PBD_H
#define PBD_H

#include "vec2.h"
#include <stdbool.h>
#include <stdint.h>

//-----------------------------------------------------------------------------
#define PBD_VERSION "0.1.0"

//-----------------------------------------------------------------------------------------------------------------------------
// Position-based dynamics
//
// * instant constraint enforcement
//-----------------------------------------------------------------------------------------------------------------------------

typedef struct angle_constraint
{
    uint16_t p0, p1, p2;
    float min_angle;
    float max_angle;
    float stiffness;
    bool signed_angle;
    // signed only; when out of range, pick min_angle if the angle is >= 0, otherwise
    // max_angle. Intended for joint limits where one bound is +-pi ([m, pi] or [-pi, -m]):
    // a joint bent the wrong way is straightened instead of folded.
    bool unfold;
} angle_constraint;

typedef struct distance_constraint
{
    uint16_t p0, p1;
    float min_distance, max_distance;
    float stiffness;
} distance_constraint;

typedef struct ik_constraint
{
    uint16_t p0, p1, p2;
    float radius0;  // between h0 and h1
    float radius1;  // between h1 and h2
    float direction; // -1.f or 1.f, the solver gives two solutions, you have to choose
} ik_constraint;

typedef struct pbd_particle
{
    vec2 position;
    vec2 previous_position;   // set equal to position at init (zero velocity)
    vec2 force;               // accumulated by the caller, applied and cleared by pbd_integrate
    float inv_mass;           // 0 = pinned
} pbd_particle;

// A shared, read-only set of constraints, solved on any particle array that matches
// its layout. The caller owns every array and fills the rig with a designated
// initializer; the rig keeps the pointers, so the arrays must outlive it. Nothing is
// allocated or copied.
typedef struct pbd_rig
{
    const distance_constraint* distances; uint32_t num_distances;
    const angle_constraint* angles;       uint32_t num_angles;
    const ik_constraint* iks;             uint32_t num_iks;
    uint32_t num_particles;               // layout every instance must match
} pbd_rig;

// Advance every particle one fixed step of position Verlet:
//     x += (x - x_prev) * (1 - damping) + (acceleration + force * inv_mass) * dt * dt
//
// A fixed dt gives deterministic results on the same binary and platform. damping, in
// [0, 1], scales the velocity per step, so it depends on dt. acceleration is uniform
// and does not depend on mass (e.g. gravity); each particle's accumulated force does.
//
// force is cleared on every particle after the call, pinned ones included, so forces
// must be added again before each call (a pinned particle can't build up a force that
// kicks it when it is later unpinned). Pinned particles (inv_mass == 0) are not moved:
// neither position nor previous_position is touched. If you unpin a particle, set
// previous_position = position first, otherwise any kinematic move made while pinned
// becomes a velocity kick.
void pbd_integrate(pbd_particle* particles, uint32_t num_particles, vec2 acceleration, float dt, float damping);

void solve_distance_constraint(const distance_constraint* c, pbd_particle* particles, uint32_t num_particles);
void solve_angle_constraint(const angle_constraint* c, pbd_particle* particles, uint32_t num_particles);
void solve_ik_constraint(const ik_constraint* c, pbd_particle* particles, uint32_t num_particles);

// Solve the rig's constraints on one instance. num_particles must equal
// rig->num_particles (asserted). Each iteration solves distances, then angles, then IK:
// IK is a hard constraint that places p1 directly, so it goes last. Within each array
// the constraints are solved in array order, so sort them root to tip: Gauss-Seidel
// converges faster on hierarchies that way.
void pbd_rig_solve(const pbd_rig* rig, pbd_particle* particles, uint32_t num_particles, uint32_t iterations);

#endif

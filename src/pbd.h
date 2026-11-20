#ifndef PBD_H
#define PBD_H

#include "vec2.h"
#include <stdint.h>

//-----------------------------------------------------------------------------------------------------------------------------
// Position-based dynamics
//
// * instant constraint enforcement
// * no inertia, momentum, or acceleration effects.
//-----------------------------------------------------------------------------------------------------------------------------

typedef struct angle_constraint
{
    uint16_t p0, p1, p2;
    float min_angle;
    float max_angle;
    float stiffness;
    bool signed_angle;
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

typedef struct elbow_constraint
{
    uint16_t p0, p1, p2;
    float rest_winding;     // -1 or 1
    float min_angle;
    float stiffness;
} elbow_constraint;

typedef struct pbd_particle
{
    vec2 position;
    float inv_mass;
} pbd_particle;

void solve_distance_constraint(const distance_constraint* c, pbd_particle* particles, uint32_t num_particles);
void solve_angle_constraint(const angle_constraint* c, pbd_particle* particles, uint32_t num_particles);
void solve_ik_constraint(const ik_constraint* c, pbd_particle* particles, uint32_t num_particles);
void solve_elbow_constraint(const elbow_constraint* c, pbd_particle* particles, uint32_t num_particles);

#endif


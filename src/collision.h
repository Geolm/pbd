#ifndef COLLISION_H
#define COLLISION_H

#include "aabb.h"
#include "vec2.h"

typedef struct {vec2 center; float radius;} pbd_disc;

// Uneven capsule: radius0 at p0, radius1 at p1, lerped linearly along the axis.
// The solid is the union of discs swept along the segment, so it is convex.
// radius0 == radius1 is a uniform capsule; p0 == p1 degenerates to a disc.
typedef struct {vec2 p0, p1; float radius0, radius1;} pbd_capsule;

// Push-out of the first shape out of the second. Translate the first shape by
// normal * depth and the two shapes are separated. When depth == 0 the shapes are
// separated (touching counts as 0) and normal/point are zero.
// Preconditions: box non-degenerate (aabb_is_valid), radii >= 0.
typedef struct
{
    float depth;    // > 0 = penetrating
    vec2 normal;    // unit push-out direction, valid when depth > 0
    vec2 point;     // midpoint of the closest-approach pair, or an approximation where noted
} pbd_penetration;

pbd_penetration pbd_disc_vs_aabb(pbd_disc d, aabb box);

// Approximate, and exact for uniform capsules: the closest pair on the two axes fixes
// both contact points, but the swept radius at that pair is used as if it were the
// radius of the whole solid, so an uneven capsule's true deepest pair can be deeper.
// When the axes cross the push-out walks one axis off the other's end, so it clears
// the overlap over repeated solves (which is what the position solver does per pass).
pbd_penetration pbd_capsule_vs_capsule(pbd_capsule a, pbd_capsule b);

// Exact minimum translation against the box's face normals: the solid's extent along
// such an axis is reached at an axis endpoint, so projecting the endpoint discs gives
// the interval to clear. Unlike pbd_disc_vs_aabb, a corner contact is resolved along
// a face normal rather than the corner diagonal: the diagonal push only clears the
// contacting disc, not the rest of the swept axis. point is approximate here: the
// capsule's axis midpoint and its clamp onto the box.
pbd_penetration pbd_capsule_vs_aabb(pbd_capsule c, aabb box);

#endif

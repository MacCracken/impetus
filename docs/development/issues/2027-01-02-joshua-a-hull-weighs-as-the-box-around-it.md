# A convex hull weighs as much as the box around it, and rays go through it (3D)

**Status:** OPEN
**From**: joshua, while it was putting its bodies on impetus (its phase 7.1)
**Version**: 2.1.2, `dist/impetus-3d.cyr`, cyrius 6.7.24
**Kind**: two gaps with one cause. Nothing crashes, and nobody is held up

## What happens

`ImCollider3d.compute_mass` takes the volume of the box around a hull's points, and 1 m³ when they lie in a plane. Its centre of mass and its inertia are that box's as well. The comments say so, and
Rust 1.4.0 does the same ("an upper bound on the true hull volume"). For a crate it is exact. For others, at a density of 1:

| Hull | Volume | `world.body_mass` | times too heavy |
|---|---|---|---|
| a box of 1 × 0.6 × 0.8 | 0.48 | 0.48 | 1 |
| a corner: (0, 0, 0), (3, 0, 0), (0, 3, 0), (0, 0, 3) | 4.5 | 27 | 6 |
| a cylinder with many corners | | | 1.27 |
| a ball with many corners | | | 1.91 |
| four points in a plane, 2 × 2 | 0 | 1 | |

The corner's middle is at (0.75, 0.75, 0.75) and is taken to be at (1.5, 1.5, 1.5), which is outside of it. So it tips over to the wrong side.

And a ray goes through every hull (on the roadmap as "ConvexHull raycast (3D)").

## Why it matters

Who makes a rock out of points and gives a density gets a rock that is twice as heavy, pushes harder, and is harder to push. And what an NPC looks at, or a player shoots at, can't be found by a ray when it is a
hull.

## What would help

Both need the same: the faces of the hull. With them the volume, the middle and the inertia are sums over its triangles, and a ray is cut by its planes. `local_centroid`, `compute_mass` and `compute_inertia` could then
take those. hisab has no 3D hull yet (H6 on the roadmap), and `orient3d_sign` since 3.7.2, which decides exactly on which side of a plane a point is.

## What joshua does meanwhile

It hands impetus the points and the density, and says in its documentation what a hull weighs. Nothing in it has to change when this does.

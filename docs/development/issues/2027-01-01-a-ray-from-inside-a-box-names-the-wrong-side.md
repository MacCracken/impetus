# A ray that begins inside a box comes back with the side it would have come in by

**Status:** repaired in impetus 2.1.2 (2027-01-02): the normal of the side where the ray goes out, (0, 0, 1) in the example,
as for every other shape, in 2D and 3D. The comment of `ImRayHit` says it.
**Filed:** 2027-01-01, by kiran, which has a way around it and waits for nothing.
**Severity:** Low. The distance is right, the normal is not what the comment says.

## What happens

`_im_b3_ray_aabb_3d` (`src/b3_raycast.cyr`) says "with the entry face's normal (zero for an origin inside)". From inside it returns the
distance to the side where the ray goes out, and the normal of the one behind the origin:

```cyrius
var t, c = w.add_collider(b, ImColliderDesc_new(ImColliderShape_box(1.0, 1.0, 1.0)));      # a static body at 0, 0, 0
w.raycast(ImVec3_new(0.0, 0.0, 0.0), ImVec3_new(0.0, 0.0, 1.0), 10.0, &hit);
# hit.distance is 1, and hit.normal (0, 0, -1)
```

Tried with 2.1.1 on x86_64. So whoever tells going in from going out by the sign of `normal · direction` takes the far side for a wall.

## What would be right

Zero, as the comment has it, or the normal of the side where the ray goes out, (0, 0, 1), as a ball gives it. Which of the two is
impetus's to say; the comment of `ImRayHit` could then say it for all shapes.

## What kiran does

It casts the ray backwards as well (`src/motion_3d.cyr`, `_kiran_motion_free`): all three shapes are convex, so one that is hit both ways
has the origin in it. That stays right either way.

# Without memory `add_collider` crashes over a hull, or leaves a collider that nobody owns

**Status:** repaired in impetus 2.1.1 (2026-12-31), for every call that adds something and for the step, in 2D and 3D.
A call without memory leaves the world as it was and says so: `add_collider`, `add_joint` and `ImPhysicsWorld_try_new`
with `Err(IM_ERR_PHYSICS)`, `add_body`, `spawn_particle` and `add_emitter` with −1, `add_force_field` and `step` with
`IM_ERR_PHYSICS`. `world.is_ready()` tells whether `ImPhysicsWorld_new` had memory. How much a step needs shows only
half way through it, so a step takes back what it has done instead of asking for everything at the beginning.
`tests/no_memory_cases.cyr` refuses each request in turn.
**Placement:** unpinned.
**Discovered:** 2026-12-29, bodies in kiran (phase 6.1), refusing one allocation after the other (`fl_fail_after`).
**Severity:** Low: it takes a machine without memory.
**Affects:** impetus 2.1.0 (tag `2.1.0`, also `main`).
**Needed by:** kiran 2.0.0. It has a stand-in (`src/physics.cyr`, `_kiran_physics_room`).

## Summary

With one of its allocations refused, `add_collider`

- crashes over a hull, or takes it without its points,
- or keeps the collider in the world while its body doesn't know of it, so that it is never removed;

and `ImPhysicsWorld_new` doesn't say when it had none.

kiran asks for all the room that is going to be needed before it calls, and looks afterwards whether all is there.

**A step crashes as well, in 2D** (found 2026-12-30, kiran's phase 10.1): two balls that begin to touch, with `fl_fail_after(n)` right before `step()`, end the program with a SIGSEGV for each n from 0 to 11; with 12 it goes on. The same program with `impetus-3d.cyr` goes on for every n.

```cyrius
var b = 0;
for (var i = 0; i < 2; i += 1) {                           # 1.5 m apart, each with a radius of 1 m
    var d: ImBodyDesc = ImBodyDesc_default();
    d.body_type = IM_BODY_DYNAMIC;
    d.position = ImVec3_new(1.5 * f64_from(i), 0.0, 0.0);
    b = w.add_body(d);
    t, v = w.add_collider(b, ImColliderDesc_new(ImColliderShape_ball(1.0)));
}
fl_fail_after(0);
w.step();                                                  # crashes
```

kiran has no stand-in for that: nobody outside can know what a step is going to need.

## What would do

For the step: what it needs for its contacts asked for at the beginning, and a step that says that it had none.


Reserve first, then change: the list of the body, the collider's slot and the hull's points, and `Err` before anything has changed when one of them is refused. `tests/` can try each allocation in turn with `fl_fail_after(n)`.

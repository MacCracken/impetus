# A call that reads a collider back, and one that says how heavy a body is

**Status:** repaired in impetus 2.1.1 (2026-12-31): `world.get_collider(handle, &desc)`, a Result, fills the descriptor
that would make another collider like it; `world.collider_body(handle)` and `world.body_mass(handle)`. 2D and 3D.
**Placement:** unpinned.
**Discovered:** 2026-12-29, outlines and floating bodies in kiran (phases 6.1 and 6.3).
**Severity:** Low.
**Affects:** impetus 2.1.0 (tag `2.1.0`, also `main`), 2D and 3D.
**Needed by:** nobody urgently: kiran reads them by private names, which a release may rename.

## Summary

A collider can be added and removed, but not asked for: neither its shape nor its offset, nor what it is made of. And nothing tells what a body weighs, as its mass follows from its colliders.

kiran needs both. Its outlines are to show what the engine really has and not what the game once asked for, and what floats depends on a body's mass. It calls `world.backend._colliders().get(collider)` (`src/physics.cyr`, `_kiran_physics_collider`) and `world.backend._body(body).inv_mass` (`src/fluid_bodies.cyr`).

## What would do

`world.collider(handle)`, a copy of its description or a pointer that is good until the next change, and `world.body_mass(handle)`. The roadmap's "Typed accessors for record lists" is the same kind of thing.

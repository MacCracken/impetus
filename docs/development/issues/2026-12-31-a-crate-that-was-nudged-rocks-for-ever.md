# A crate that was nudged rocks for ever (3D)

**Status:** repaired in impetus 2.1.2 (2027-01-02), [ADR 0015](../../adr/0015-contacts-by-whole-sides.md). A crate had one
contact point, on which nothing can stand; it has up to four now. The program below prints 1: the crate sleeps after less
than two seconds, also when it was nudged with 0.001 or 1 rad/s, and as a hull.

**From**: tawami, for its 0.7.0 (cloth in kiran)
**Version**: 2.1.1, `dist/impetus-3d.cyr`, cyrius 6.7.24, x86_64
**Kind**: behaviour. Nothing crashes

## What happens

A box of 5 kg and 0.6 m stands on a static box. It is given a spin of 0.1 rad/s about z, once. It never comes to rest: after 30 seconds it still rocks as much as in the beginning, and it never falls asleep. With a spin of 0.001 rad/s it does.

| nudged with | after 5 s | after 30 s |
|---|---|---|
| 0 | asleep | asleep |
| 0.001 rad/s | asleep | asleep |
| 0.1 rad/s | vx 0.027 m/s, spin -0.092 rad/s | vx -0.029 m/s, spin 0.097 rad/s |
| 1.0 rad/s | vx -0.039 m/s, spin 0.132 rad/s | vx -0.033 m/s, spin 0.112 rad/s |

Seen step by step the spin grows by some 10 % in each step, until the box jumps (`vy` up to -0.035 m/s, `y` by 0.1 to 0.3 mm) and it begins anew the other way round. The same happens without any nudge when a constant force of 2.3 N presses straight down on it in every step and it is kept awake: `y` jumps by 0.3 mm every few steps.

## Why it matters

Whatever presses on a body keeps it awake and nudges it: a cloth that lies on a crate, a figure that stands on it. Then the crate trembles for ever, and so does what lies on it. tawami's component for kiran leaves a body alone that stands firmly, as long as the cloth can't lift, push or tip it, so that it falls asleep. That hides it for light cloth on a crate which had come to rest before, and not for the others.

## To see it

```cyrius
include "lib/hisab.cyr"
include "lib/impetus-3d.cyr"

fn main(): i64 {
    alloc_init();
    var w: ImPhysicsWorld;
    var t, v = ImPhysicsWorld_try_new(ImWorldConfig_default(), &w);
    var d: ImBodyDesc = ImBodyDesc_default();
    d.body_type = IM_BODY_STATIC;
    d.position = ImVec3_new(0.0, -0.5, 0.0);
    var floor = w.add_body(d);
    t, v = w.add_collider(floor, ImColliderDesc_new(ImColliderShape_box(10.0, 0.5, 10.0)));
    d = ImBodyDesc_default();
    d.body_type = IM_BODY_DYNAMIC;
    d.position = ImVec3_new(0.0, 0.3, 0.0);
    var crate = w.add_body(d);
    var s: ImColliderDesc = ImColliderDesc_new(ImColliderShape_box(0.3, 0.3, 0.3));
    s.has_mass = 1;
    s.mass = 5.0;
    t, v = w.add_collider(crate, s);
    var b: ImBodyState;
    t, v = w.get_body_state(crate, &b);
    b.angular_velocity = ImVec3_new(0.0, 0.0, 0.1);
    t, v = w.set_body_state(crate, b);
    for (var i = 0; i < 1800; i += 1) { w.step(); }
    t, v = w.get_body_state(crate, &b);
    print_num(b.is_sleeping);                        # 0, and it should be 1
    println("");
    return 0;
}

var r = main();
sys_exit_group(r);
```

(The measurements were made with `collision_layer` and `collision_mask` of both colliders at 0xFFFFFFFF, as kiran sets them.)

## What would help

That a box which rocks by less than it could tip comes to rest within a second or so. Where it comes from wasn't looked into. What it looks like: the corners that touch change from step to step, so that their pushes don't balance.

# Benchmarks — Rust 1.4.0 vs the Cyrius port

Each row times one benchmark body: the same work in Rust (`rust-old/`, release build, criterion) and
in Cyrius (`tests/impetus.bcyr`, `cyrius bench`). Port milestones append rows as their modules land.
Numbers are host-specific, so compare within a column set, never across hosts.

Speed is measured, not gated (port plan §0): these are first numbers on a young language with no
speed work yet, recorded so the compiler, ganita and hisab can see where impetus's workload spends its
time. A slow row is a finding to file, with its numbers, not a reason to change the port.

## Method

- **Rust, criterion:** the latest `rust-old/bench-history.csv` run (2026-11-09T09:49Z, `af59838`),
  median of criterion's estimate.
- **Cyrius:** `cyrius bench tests/impetus.bcyr`, average of the batch. `lib/bench.cyr` measures its
  clock-read floor and subtracts it from every sample (about 1.3 µs per read on this host). 1,000,000
  iterations per body.
- **Host:** x86_64 Linux. Toolchains: rustc 1.99.1 (release); Cyrius 6.7.18 (ganita 1.2.15). The last section compares
  cyrius 6.7.24 with it; the sections before that stand as they were recorded, with what they say of upstream findings
  (S2, S5) that have since been fixed.

## M1a Foundation: forces, materials, units (2026-11-09)

| Bench | Body | Rust | Cyrius | Cyrius / Rust |
|---|---|---|---|---|
| `forces/force_magnitude` | \|(3, 4, 0)\| | 2.10 ns | 13 ns | 6.2× |
| `forces/gravity_force` | the weight of 10 kg at 9.81 m/s² (builds a force) | 1.27 ns | 39 ns | 31× |
| `materials/preset_steel` | build the steel preset | 1.32 ns | 21 ns | 16× |
| `materials/preset_rubber` | build the rubber preset | 1.30 ns | 21 ns | 16× |
| `materials/degrees_to_radians` | 180° to radians | 1.06 ns | 6 ns | 5.7× |
| `materials/quantity_new` | 42 N | 1.04 ns | 5 ns | 4.8× |
| `materials/quantity_display` | format 9.81 N | 81.3 ns | — | waits for S2 (port plan §8) |

**Reading the gap.** Rust inlines each body into a few instructions. Cyrius compiles every call as a
call, and the rows that build struct values pay most:
- `gravity_force` makes two struct-returning calls (`ImVec3_new` inside `ImForce_new`), each through
  the hidden return pointer, then copies the nested vectors into the force;
- the material presets build an 8-field struct through `_im_material` and return it the same way.

That is the cost probe 2 measured (`port-parity.md` §4.2: struct values 2.5× the same arithmetic on
`f64` locals), filed as a compiler finding in the port plan §8. The pure-arithmetic rows (magnitude,
to_radians) are 5–6×.

## M1b Foundation: springs, Display, serde (2026-11-09)

Two runs each; the Cyrius column is their mean. The serde and Display bodies build a fresh document per
iteration, as Rust's `to_string` and `format!` allocate a fresh `String`, and run 10,000 iterations (the
builder grows the global heap).

| Bench | Body | Rust | Cyrius | Cyrius / Rust |
|---|---|---|---|---|
| `springs/spring_1d_step` | one cached step at 60 fps | 4.98 ns | 28.5 ns | 5.7× |
| `springs/spring_2d_step` | both axes, cached | 6.04 ns | 59.5 ns | 9.9× |
| `springs/spring_settle_frames` | a critically damped spring from rest until settled | 1.47 µs | 1.80 µs → 1.86 µs (ADR 0011) | 1.2× → 1.26× |
| `materials/quantity_display` | format 9.81 N | 81.3 ns | 830 ns | 10× |
| `serde/serialize_body_desc` | a dynamic body to JSON | 252 ns | 3.48 µs | 14× |
| `serde/deserialize_body_desc` | the default body from JSON | 276 ns | 7.19 µs | 26× |
| `serde/serialize_config` | the default world config to JSON | 422 ns | 8.94 µs | 21× |
| `serde/roundtrip_collider_desc` | a rubber ball to JSON and back | 892 ns | 16.1 µs | 18× |

**Reading the gap.**
- **The spring step** is six f64 loads, four multiplies, four adds and two `is_finite` checks. Rust keeps
  them in registers; Cyrius moves every operand through memory and xmm0/xmm1 (the compiler finding in port
  plan §8). The 2D step is two 1D steps through nested struct fields.
- **`spring_settle_frames` is the near-tie (1.2×)**: one transition (exp, sqrt), then 52 cached steps and
  53 `is_settled` checks, a fresh spring per iteration. Per frame that is 28 ns in Rust and 35 ns in
  Cyrius. Rust's frame here costs over five times its tight `spring_1d_step` iteration; why is not
  measured yet.
- **The float text is the cost in Display and serde.** `src/fmtf.cyr` finds the shortest digits with
  Burger & Dybvig's algorithm on a 40-limb bignum (ADR 0010 chose it for size and provability, not speed),
  about 0.8 µs per number, against Rust's table-driven Ryu/zmij at tens of nanoseconds. A body descriptor
  has 10 floats and a config 9, which is most of their time. A stdlib Ryu or Schubfach (S2, port plan §8)
  would close most of it.
- **Decoding** builds bayan's value tree on the decode arena, then looks each field up by name; serde_json
  streams into the struct. The tree costs allocation and a second pass.

## M1b part 3: correctly rounded exp, sin and cos (2026-11-09, ADR 0011)

The spring's transition now calls the correctly rounded primitives (`src/crmath.cyr`). Cyrius-only rows: Rust's
std calls glibc, about 5 ns. The polyfills they replaced are given for scale (scratch bench, 200,000 iterations).

| Body | First version (phases 2 and 3) | With phase 1 | The polyfill it replaced |
|---|---|---|---|
| `math/exp_cr`: exp(−0.3) | 2.61 µs | 97 ns | 48–64 ns (`_f64_exp_polyfill`) |
| `math/sin_cos_cr`: sin and cos of 2.5 | 3.29 µs | 187 ns | 75–83 ns (`f64_sin` + `f64_cos`) |
| `springs/spring_settle_frames` (Rust 1.47 µs) | 4.44 µs | 1.86 µs (1.26×) | 1.80 µs |
| exp, the slow path (forced) | 26.6 µs | 24.6 µs | — |
| sin of ~2^996, the slow path (Payne–Hanek) | 18.1 µs | 16.6 µs | — |

**Reading it.**
- **The first version** went straight to phase 2. That is about 80 double-double operations (27 Taylor terms for exp,
  16 per series for sin and cos), each a multi-return call through memory.
- **Phase 1** replaces them in about 99.7 % of calls:
  - a table lookup (2^(j/64); sin and cos of i/64);
  - a short polynomial in plain double;
  - one or two inline TwoProducts.

  That puts the correctly rounded functions at about 2× the polyfills, which are not correctly rounded.
- **Steady spring state is unaffected.** The spring caches its transition, so `spring_1d_step` and `spring_2d_step`
  don't change.
- **A fresh spring** pays one transition: 1.86 µs to settle, against 1.80 µs on the polyfills.

## M2 part 1: the broadphase (2026-11-09)

Cyrius-only rows. Rust's only broadphase bench, `broadphase/aabb_tree_1000_row`, times a whole world step
(505.76 µs), so its comparison waits for M3. The layout is the same: 1,000 unit boxes 1.5 apart, rebuilt and
queried with the storage kept, as a step does. 100 iterations, two runs.

| Bench | Body | Cyrius |
|---|---|---|
| `broadphase/aabb_tree_1000_row` | clear, 1,000 inserts, query the pairs | 4.70 ms |
| `broadphase/spatial_hash_1000_row` | the automatic cell size, reset, 1,000 inserts, query the pairs | 1.95 ms |

**Reading it.** The tree's broadphase alone takes about 9× Rust's whole step, so this is a finding to profile before
M3.
- Each insert walks about 10 levels. At every level it merges three boxes, which is six Rust-semantics min/max calls
  per box, and every node field is a load or store through a method call.
- The query does the same per leaf.
- The hash is 2.4× faster than the tree on this layout, which is what the structures predict for uniform boxes.


## M2 part 2: the 2D backend's types (2026-11-09)

Cyrius-only rows, 100,000 iterations each, x86_64 ELF. Rust has no bench for these alone. Its nearest row,
`bodies/add_body_with_collider`, also covers the world's arena and map inserts, so the like-for-like comparison waits
for M3; it was measured today for context: **253 ns** (criterion, 250.2–257.0).

| Bench | Body | Cyrius |
|---|---|---|
| `b2/add_collider_mass_ball` | a body and a ball collider from their descriptors, the mass added | 545 ns |
| `b2/hull16_mass_properties` | mass, inertia and centroid of a 16-vertex hull (14 triangles) | 578 ns |
| `b2/world_aabb_box_rotated` | a box's world AABB at a rotation (one correctly rounded sin_cos) | 261 ns |

**Reading it.** The mass half alone takes 2.2× Rust's whole insert. A scratch split shows where the time goes:

| Step | Cyrius |
|---|---|
| `ImRigidBody2d_from_desc` | 58 ns |
| `ImCollider2d_from_desc` | 405 ns |
| of which `ImColliderShape::clone`, a ball (no arrays) | 349 ns |
| `_im_b2_add_collider_mass` | 82 ns |
| of which `mass_properties` | 46 ns |

The shape copy's 349 ns is mostly one `memcpy` of the 184-byte `ColliderShape` record, and the stdlib's
`memcpy` copies a byte at a time. 8-byte chunks with a byte tail, in plain Cyrius, are 4–7× faster (the repro filed
upstream, two runs):

| Bytes | What it is | `memcpy` (byte loop) | 8-byte chunks + byte tail |
|---|---|---|---|
| 24 | a spatial hash record | 42–44 ns | 11 ns |
| 184 | a `ColliderShape` | 287–296 ns | 43–45 ns |
| 224 | an `ImRigidBody2d` | 341–361 ns | 51–54 ns |
| 4,096 | a page | 6.08–6.45 µs | 0.86–0.91 µs |

That is upstream finding **S5** (port plan §8). It was filed as an addition to ranga's open issue, which measured the
same ratio on 8 MB frames. The port also calls `memcpy`:
- for every arena insert and get (M3's body records are 224 B);
- for the spatial hash's 24-byte record moves, once per record per merge pass. How much of the M2a hash row that
  costs is to measure in the profiling before M3;
- in every JSON reader.

The port isn't changed for speed. The world AABB's 261 ns is mostly its `sin_cos` (209 ns in `math/sin_cos_cr`).

## M2 part 3: the 2D narrowphase (2026-11-09)

Cyrius-only rows, 100,000 calls of `generate_contacts_multi` on a touching pair, x86_64 ELF. Rust times its
narrowphase only inside the step benches, so the comparison waits for M3.

| Bench | Pair | First port | One `sin_cos` per polygon and contact |
|---|---|---|---|
| `b2/contacts_ball_box` | a ball on a box (one round test) | 169 ns | 132 ns |
| `b2/contacts_box_box_rotated` | two boxes, one at 0.3 rad (clipping, two points) | 1.98 µs | 1.28 µs |
| `b2/contacts_capsule_box_lying` | a capsule lying on a box (two end caps) | 560 ns | 506 ns |
| `b2/contacts_hull8_hull8` | two 8-vertex hulls | 3.29 µs | 3.18 µs |

**Reading it.**
- **The correctly rounded `sin_cos` dominates the small pairs.** It costs about 200 ns (`math/sin_cos_cr`), against
  roughly 15 ns for glibc's.
- **The box paths called it more than they needed to.** Rust's box `polygon_vertices` calls `local_to_world` once
  per vertex, and `box_to_world` rotates and translates separately: four and two calls of one angle. The port now
  takes each once. The bits are the same because `sin_cos` is pure, and all 16,133 contact rows still match. That
  is the 0.7 µs off the rotated box pair.
- **The hull pair is arithmetic.** It runs about 2 × 8 × 8 dot products for the separations and 16 edge-normal
  square roots per call, on the compiler's xmm0/xmm1 code (port plan §8).

## M2 part 4: correctly rounded hypot, and the 2D queries (2026-11-09)

Cyrius-only rows, x86_64 ELF. Rust has no bench for `hypot` or the queries alone.

| Bench | Body | Cyrius |
|---|---|---|
| `math/hypot_cr` | the correctly rounded `hypot` (ADR 0011 amendment), on (0.6, 0.8 + a step) | 168 ns |
| `math/hypot_ganita` | ganita's `hypot`, which it replaced (a shadow line now) | 33 ns |
| `b2/raycast_ball` | a ray on a ball collider of a rotated body | 389 ns |
| `b2/raycast_box_rotated` | a ray on a box at 0.4 rad (slabs in the box's frame) | 433 ns |
| `b2/raycast_capsule` | a ray on a capsule (two discs and the shaft, unioned) | 667 ns |
| `b2/raycast_hull8` | a ray on an 8-vertex hull (Cyrus–Beck) | 2.11 µs |
| `b2/overlap_sphere_box` | a sphere probe on a box (world AABB, then the contact test) | 872 ns |

**Reading it.**
- **Exact `hypot` costs 5× ganita's.** It sits between exp (104 ns) and sin_cos (201 ns), and every call is
  correctly rounded. ganita's is 1 to 2 ulp off on 24 % of the golden rows.
- **The correctly rounded primitives dominate the queries.**
  - The ball ray pays one `sin_cos` (the collider's world position) and one `hypot` (the normal).
  - The hull ray pays one `hypot` per edge, as Rust's does.
  - The sphere overlap pays four `sin_cos` of one angle: `world_aabb`, `world_pos`, and `circle_obb`'s two
    transforms. Rust takes four as well. Sharing them, as the narrowphase's box paths now do, is open for M3's
    profiling.

## M3 part 1: the 2D state (2026-11-09)

The Rust benches' own loops, on ImPhysicsState2d (PhysicsWorld's 2D calls are the backend's). Rust 1.4.0 is from
`rust-old/bench-history.csv` (criterion); Cyrius is 100,000 iterations on x86_64 ELF. As in Rust, `add_body` and
`add_joint` grow one world.

| Bench | Rust 1.4.0 | Cyrius | Ratio |
|---|---|---|---|
| `bodies/add_body` | 81.7 ns | 1.20 µs | 15× |
| `bodies/add_remove_body` | 60.9 ns | 618 ns | 10× |
| `bodies/add_body_with_collider` | 213 ns | 3.23 µs | 15× |
| `bodies/add_joint` | 23.4 ns | 1.22 µs | 52× |
| `forces/apply_force` | 3.31 ns | 45 ns | 14× |
| `forces/apply_impulse` | 1.69 ns | 41 ns | 24× |

**Reading it.**
- **The arenas copy their records with `memcpy`, which moves a byte at a time (S5).** A body is 224 B and a
  collider 320 B. A grown arena copies all its records again, and a struct returned by value is copied once more.
  `add_body_with_collider` also pays the shape clone and the mass properties (M2b).
- **`add_joint` is the worst ratio.** Rust's is a small move. The port builds the joint record by value, then
  copies it into the arena: two byte-loop copies of the `ImJointType` payload.
- **The force calls build their sums through `ImVec2_new`** and read three words through a typed pointer.

These are first numbers: correctness first, then profiling, which the M2a broadphase finding already asks for
before M3's step. A word-at-a-time `memcpy` upstream (S5) would cut most of the gap.

## M3 part 2: joints (2026-11-09)

Cyrius-only rows, 2,000 iterations, x86_64 ELF. Rust times joints only inside its world step, which M3c brings.

| Bench | Body | Cyrius |
|---|---|---|
| `b2/joints_chain20_prepare_solve` | a 20-link revolute chain: prepare its joints, 4 velocity iterations | 22.5 µs |
| `b2/joints_chain20_frame` | the same chain's whole frame without contacts (integration, joints, islands, sleep) | 54.7 µs |

**Reading it.**
- **Correctly rounded primitives again.** Each revolute joint pays two rotations (`sin_cos`, about 200 ns each) to
  prepare, and a `hypot` (168 ns) on every point-block solve. That is about 1.1 µs a joint a sub-step.
- **The rest of the frame is integration and the islands.** The island pass takes five freelist buffers a step and
  frees them, which keeps the heap flat.

## M3 part 3: the 2D step with contacts (2026-11-09)

Rust's `world/step_*` rows (criterion, the latest `rust-old/bench-history.csv` run) against the same scenes through the
backend's `step` and `finish_step`. `PhysicsWorld` itself waits for M3 part 4, but its step adds only a frame counter
and an empty particle pass. The balls sit in rows 1 apart (touching) and 2 apart vertically, and fall together; both
sides time a world that has already stepped (criterion's warm-up; 20–100 frames here). x86_64 ELF.

| Bench | Body | Rust | Cyrius | Cyrius / Rust |
|---|---|---|---|---|
| `b2/step_empty` | an empty world's frame (Rust: `world/step_empty`) | 115 ns | 438 ns | 3.8× |
| `b2/step_10_bodies` | 10 balls in rows of 5 (`world/step_10_bodies`) | 4.31 µs | 29.0 µs | 6.7× |
| `b2/step_100_bodies` | 100 balls in rows of 10 (`world/step_100_bodies`) | 101 µs | 374 µs | 3.7× |
| `b2/step_1000_bodies` | 1,000 balls in rows of 32 (`world/step_1000_bodies`) | 853 µs | 4.07 ms | 4.8× |
| `b2/step_stack5_resting` | a settled stack of five boxes, kept awake: two-point manifolds, block solver, warm start | — | 51.5 µs | — |
| `b2/joints_chain20_frame` | the 20-link chain's frame, now through `step` (broadphase included; 54.7 µs before) | — | 88.2 µs | — |

**Reading it.**
- **The whole step is closer to Rust than its parts.** These ratios (3.7–6.7×) are well below the state benches'
  10–52×. Rust's step allocates every frame (BTreeMaps for the AABBs, levels, islands and manifolds, a Vec of
  contacts), while the port's scratch is reused, so its heap stays flat.
- **Where the time goes.** The correctly rounded `sin_cos` (about 200 ns) runs in every AABB, narrowphase pair and
  manifold, and `hypot` (168 ns) in the circle contacts. The 10-ball scene pays the most for both, relative to its
  size.
- **Not acted on.** Speed is measured, not gated. These are first numbers.

## M3 part 4: the world, its particles, and a correctly rounded pow (2026-11-09)

Rust's `world/*` and `particles/*` rows (criterion, the latest `rust-old/bench-history.csv` run) against the same
scenes through `ImPhysicsWorld`. x86_64 ELF. The two `step_N_particles` rows time one step of a fresh world per sample,
as Rust's `iter_custom` does. The others step one world on and on, as criterion does: the floor scene's particles have
expired before most of its 100,000 iterations, and the emitter scene holds about 50 live particles.

| Bench | Body | Rust | Cyrius | Cyrius / Rust |
|---|---|---|---|---|
| `world/step_empty` | an empty world's step | 115 ns | 403 ns | 3.5× |
| `world/step_10_bodies` | 10 balls in rows of 5 | 4.31 µs | 28.1 µs | 6.5× |
| `world/step_100_bodies` | 100 balls in rows of 10 | 101 µs | 355 µs | 3.5× |
| `world/step_1000_bodies` | 1,000 balls in rows of 32 | 853 µs | 3.81 ms | 4.5× |
| `particles/step_100_particles` | a fresh world's first step, 100 particles | 1.95 µs | 9.92 µs | 5.1× |
| `particles/step_1000_particles` | the same with 1,000 | 5.49 µs | 93.0 µs | 17× |
| `particles/step_100_particles_with_floor` | a floor and 100 falling particles, stepped on | 444 ns | 1.89 µs | 4.3× |
| `particles/spawn_particle` | spawn one particle | 20.1 ns | 694 ns | 35× |
| `particles/emitter_step` | an emitter at 100/s, lifetime 0.5 | 493 ns | 18.5 µs | 37× |
| `math/pow_cr` | the correctly rounded pow, at the force field's form (x ≈ 4, y = 0.75) | — | 755 ns | — |
| `math/pow_ganita` | ganita's pow, the same arguments | — | 200 ns | — |

**Reading it.**
- **The world adds nothing measurable to the backend.** Its rows are within 5 % of the `b2/step_*` rows: the frame
  counter, an empty particle pass and the event copy are small.
- **The slow particle rows are S5 again.** A particle is a 136-byte record:
  - `spawn_particle` copies it three times, by the stdlib's byte-loop `memcpy` (the value parameter, the local, the
    push);
  - `emitter_step` removes one expired particle from the front about every frame, and Rust's `retain` order means
    every later record moves.

  The 1,000-particle step is one integration per particle. Most of it is the record's field traffic.
- **pow costs 3.8× ganita's.** Phase 1 decides over 99 % of arguments with a double-double log, whose series runs 4
  terms in double-double and 11 more in double, and exp's table phase. The first design ran the full double-double
  series and exp's phase 2 on every call: 5.4 µs.
- **Not acted on.** Speed is measured, not gated: S5 is filed with the cyrius memcpy issue, and pow is a first number.

## M4 part 1: glam's 3D math and the 3D backend's types (2026-11-09)

Cyrius-only rows (`tests/impetus_3d.bcyr`, the 3D profile), x86_64 ELF. Rust's `simulation.rs` times the 3D backend
only through its world, which ports in M5. The hisab rows are its allocating forms of the same operation, for ADR
0012's trade. Each hisab call leaks 24 B (rotation) or 72 B (product) of global heap.

| Bench | Body | First form | Now |
|---|---|---|---|
| `b3/math_quat_mul_vec3` | glam's `DQuat * DVec3` | 128 ns | **41 ns** |
| `b3/hisab_hquat_rotate_vec3` | hisab's rotation (divides by \|q\|² unless it is 1) | 51 ns | 51 ns |
| `b3/math_mat3_mul_mat3` | glam's `DMat3 * DMat3` | 297 ns | **86 ns** |
| `b3/hisab_m3_mul` | hisab's product | 90 ns | 89 ns |
| `b3/math_mat3_inverse` | glam's adjugate inverse | 213 ns | **50 ns** |
| `b3/gyroscopic_step` | one implicit Newton step with the energy projection | 1.28 µs | 742 ns |
| `b3/integrate_velocities` | gravity, force, the body-frame gyroscopic step and torque, damping, the speed cap | 1.95 µs | 1.10 µs |
| `b3/integrate_positions` | position and quaternion integration, renormalised; R·I⁻¹·Rᵀ | 952 ns | 523 ns |
| `b3/body_mass_box_offset` | the mass recompute for one offset box | 1.68 µs | 1.07 µs |
| `b3/world_aabb_box_rotated` | a rotated box's world AABB (eight rotated corners) | 2.04 µs | 1.23 µs |

**Reading it.** A struct passed by value is copied on entry, and its result comes back through the hidden pointer. The
first `ImQuat_mul_vec3` chained nine helpers (dots, scales, a cross, adds), each copying 24 to 48 bytes in and 24
out. Written with f64 locals in glam's operation order it does the same arithmetic in one frame, with identical bits:
the `b3_math` digest and all 7,321 rows are unchanged. The same rewrite went into the 3×3 product, the inverse and the
determinant. The value forms are now faster than hisab's and allocate nothing.

The body rows still chain helpers (`gyroscopic_step` builds and multiplies four matrices). M5's solver loops are where
to take the same step next, measured there.

## M4 part 2: the 3D narrowphase (2026-11-09)

One pair per row through `generate_contact_3d`, a reused GJK scratch, x86_64 ELF. Rust benches its narrowphase only
inside its step (M5), so the Rust column is a scratch timing for context: the same pairs through the oracle's
`contact_3d` hook, release build, best of five batches of 200,000 (`rust-old/` untouched). Cyrius is
`tests/impetus_3d.bcyr`, one batch of 100,000 (10,000 for the EPA cap row).

| Bench | Path | Rust | Cyrius, first | Cyrius, now |
|---|---|---|---|---|
| `b3/contact_ball_ball` | closed form | 41 ns | 240 ns | 237–247 ns |
| `b3/contact_ball_box_rotated` | ball against OBB | 75 ns | 747 ns | 753–776 ns |
| `b3/contact_box_box_aabb` | the AABB fast path | 49 ns | 607 ns | 602–639 ns |
| `b3/contact_box_box_obb_face` | SAT, a face contact (clipping) | 579 ns | 14.6 µs | **8.3–8.5 µs** |
| `b3/contact_box_box_obb_edge` | SAT, an edge pair | 465 ns | 12.6 µs | **6.3–8.0 µs** |
| `b3/contact_capsule_box` | five ball-against-box candidates | 451 ns | 8.2 µs | 6.2–8.2 µs |
| `b3/contact_capsule_capsule` | segment closest points | 123 ns | 2.45 µs | 2.45–2.50 µs |
| `b3/contact_hull_ball_gjk` | GJK + EPA, hull against ball | 5.50 µs | 44 µs | 54–56 µs |
| `b3/contact_hull_box_gjk` | GJK + EPA, hull against box | 4.82 µs | 49 µs | 30–49 µs |
| `b3/gjk_epa_ball_ball` | two balls through GJK, EPA to its 64-iteration cap | — | 663 µs | 684–738 µs |

The Rust hull pair `hull_hull` (two cubes 0.8 apart) took 3.41 µs. Two balls never reach GJK through
`generate_contact_3d`, so the EPA-cap row has no Rust twin.

**Reading it.** The closed forms are 6–20× Rust. Each step is a struct-valued helper call that copies its arguments,
where Rust's are inlined into registers.
- The SAT was the outlier at 25–27×: 15 overlap tests, each building six vectors to take six dot products. Reading
  the axes and half extents as f64 words in the same operation order took it to 14–17×. The polygon clip and the
  hull support got the same rewrite, and all 16,340 rows keep their bits.
- GJK + EPA is 6–11×; most of it is the EPA loop's face scan, retain and horizon.
- The GJK rows move by up to 1.6× between runs: each is one long batch (3–5 s). The ranges above are three runs.

Not pursued further here. Speed is measured, not gated, and M5's step is where the pair costs add up and get profiled.

## M4 part 3: the 3D raycast (2026-11-09)

x86_64 ELF, `tests/impetus_3d.bcyr`. Rust's `queries/raycast_100_bodies` was run on the 3D build for this row
(criterion, `cargo bench --all-features -- queries/raycast_100_bodies`, median 2,277 ns, interval 2,274–2,279). The
bench history holds only the default 2D build.

| Bench | Body | Rust | Cyrius |
|---|---|---|---|
| `queries/raycast_100_bodies` (3D) | 100 unit balls on a 10 × 10 grid 3 apart, one ray along +x | 2.28 µs | 21.1 µs (9.3×) |
| `b3/ray_sphere` | a hit, normal included | — | 220 ns |
| `b3/ray_aabb_3d` | a slab hit | — | 141 ns |
| `b3/ray_capsule` | six candidates, a side hit | — | 630 ns |

**Reading it.** Per collider, the loop rotates the offset into the world (a quaternion rotation), adds the body
position and runs the ray test. Ninety of the hundred balls are rejected at the discriminant. As in the narrowphase,
the cost is struct-valued helper calls copying their arguments. Not pursued here: M5's step is where the queries
meet the rest of the pipeline.

## M5 part 1: correctly rounded atan2 and the 3D state (2026-11-09)

x86_64 ELF; `tests/impetus.bcyr` for atan2, `tests/impetus_3d.bcyr` for the state. Rust's `bodies/*` and
`forces/apply_*` were run on the 3D build for these rows (criterion, `cargo bench --all-features -- 'bodies/|forces/apply'`,
medians). The bench history holds only the default 2D build. Cyrius is 100,000 iterations of the Rust benches' own
loops on `ImPhysicsState3d`; as in Rust, `add_body` and `add_joint` grow one world.

| Bench | Body | Rust (3D build) | Cyrius | Ratio |
|---|---|---|---|---|
| `bodies/add_body` (3D) | a default body | 113 ns | 2.42 µs | 21× |
| `bodies/add_remove_body` (3D) | add, then remove | 66.5 ns | 1.20 µs | 18× |
| `bodies/add_body_with_collider` (3D) | a body and a ball, the mass recompute | 309 ns | 5.56 µs | 18× |
| `bodies/add_joint` (3D) | a spring between two bodies | 32.4 ns | 1.56 µs | 48× |
| `forces/apply_force` (3D) | no point | 7.48 ns | 57 ns | 7.6× |
| `forces/apply_impulse` (3D) | no point | 2.34 ns | 40 ns | 17× |
| `b3/get_body_state` | a body rotated 0.7 about z, its rotation through atan2 | — | 338 ns | — |
| `math/atan2_cr` | the correctly rounded atan2, y in [0.3, 2.0), x = −0.8 (a quadrant move) | — | 634 ns | — |
| `math/atan2_ganita` | `ganita_f64_atan2`, the same arguments | — | 62 ns | — |

**Reading it.**
- **The 3D records are bigger, and the arenas copy them a byte at a time (S5).** A 3D body is 496 B against the 2D
  body's 224 B, which is most of why `add_body` is twice the 2D row (1.20 µs) while Rust's grows only from 81.7 to
  113 ns. A collider is 328 B and a joint 280 B.
- **`add_joint` is again the worst ratio.** Its reference rotation is one quaternion inverse, product and normalize,
  but the record is built by value and copied twice, as in 2D (1.22 µs).
- **`apply_force` and `apply_impulse` are within a few ns of the 2D rows** (45 and 41 ns): three words read through a
  typed pointer, the sums built by value.
- **atan2 costs 10× ganita's** (627–634 ns across runs), for 0 ulp where ganita's misrounds about a quarter of
  ordinary arguments. It is off the step path: only `get_body_state` and, in M6, the snapshot call it. Its double-double
  phase 1 decides 99.9 % of calls; where that time goes is not profiled yet.

These are first numbers, measured and not gated. S5 (a word-at-a-time `memcpy`) would cut most of the state's gap.

## M5 part 2: the 3D joints and the step when nothing touches (2026-11-09)

x86_64 ELF, `tests/impetus_3d.bcyr`, Cyrius only. Rust times its 3D step only whole, through `world/step_*`, and
that includes the broadphase, which this part doesn't have; the Rust comparison comes with part 3's `step`. The
frame is `tests/step3.cyr`'s contact-free composition with its test guard off.

| Bench | Body | Cyrius |
|---|---|---|
| `b3/integrate_velocities_tumble` | an asymmetric box spinning off its principal axes: the gyroscopic Newton step, its 3×3 inverse and the energy rescale | 1.21 µs |
| `b3/joints_chain20` | one sub-step's joint work on a 20-link chain (Fixed, Distance, Rope and Spring joints in turn): forces and rows, 4 velocity passes, breaking, 1 position pass | 59.9 µs |
| `b3/frame_chain20 (no contacts)` | the same chain's whole frame: integration, the joints, positions, sleep, `finish_step` | 97.4 µs |

**Reading it.** Measured once the machine was quiet. M4's `b3/integrate_velocities` read 1.07 µs in the same run,
against its recorded 1.10 µs, and a second run agreed within 2 %.
- **The frame adds up.** 21 bodies at about 1.6 µs each for the two integrations (M4's rows, 1.07 µs and 502 ns) is
  33 µs. With the joint work's 60 µs, that is 93 µs of the frame's 97 µs.
- **The joint work is 3 µs a joint a sub-step.** 2D's revolute chain takes 1.1 µs a joint (22.5 µs for 20, M3 part 2),
  without the breaking and position passes this row includes. Not profiled yet. A Fixed joint builds its blocks from by-value 3×3 products and two inverses. Each joint's
  constraint record carries two inverse-inertia matrices that every `axial_mass` call copies on entry
  (`port-parity.md` §4.2).
- **The gyroscopic step costs 1.21 µs** for a tumbling box, against 1.07 µs for M4's simpler spin.

First numbers, measured and not gated.

## M5 part 3: the 3D step with contacts, and a faster broadphase (2026-11-09)

x86_64 ELF, measured with no other process above half a core. Rust's rows are criterion on the 3D build
(`cargo bench --all-features -- 'world/step|substep/'`, medians, run on the same quiet machine). The bench history
holds only the default 2D build. Cyrius runs the same scenes through the backend's `step` and `finish_step`, after
20–100 warm-up frames.

| Bench | Body | Rust (3D build) | Cyrius | Ratio |
|---|---|---|---|---|
| `b3/step_empty` | an empty world's frame (Rust: `world/step_empty`) | 68.7 ns | 389 ns | 5.7× |
| `b3/step_10_bodies` | 10 balls in rows of 5 (`world/step_10_bodies`) | 4.97 µs | 54.6 µs | 11× |
| `b3/step_100_bodies` | 100 balls in rows of 10 (`world/step_100_bodies`) | 116 µs | 649 µs | 5.6× |
| `b3/step_1000_bodies` | 1,000 balls in rows of 32 (`world/step_1000_bodies`) | 1.07 ms | 5.84 ms | 5.4× |
| `b3/step_100_bodies_substep4` | 100 balls on a floor, 4 sub-steps (`substep/step_100_bodies_substep4`) | 554 µs | 6.27 ms | 11× |
| `b3/step_stack5_resting` | a settled stack of five boxes, kept awake: OBB face contacts | — | 82.2 µs | — |
| `b3/frame_chain20 (no contacts)` | part 2's 20-link chain, now through `step`, broadphase included (97.4 µs without) | — | 175 µs | — |

**The broadphase, before and after.** A stage-by-stage timing of `b3/step_100_bodies` put 72 % of the frame in the
broadphase, two-thirds of that in the spatial hash's `query_pairs`. In 3D a ball covers up to 8 hash cells, so the 100
balls make 392 (cell, key) records and 1,000 raw pairs, which sort down to 90. Two changes:
- The record sort moves its 24-byte records with three word copies, not the stdlib's byte-loop `memcpy` (S5).
- The pair sort inlines the unsigned pair comparison, which had been two levels of calls per compare.

Neither changes an order, and the 2D and 3D corpora pass unchanged on all three targets. Both profiles share the
broadphase, so 2D gains too. Same quiet machine, `HEAD` against the change:

| Bench | Before | After |
|---|---|---|
| `broadphase/spatial_hash_1000_row` | 1.98 ms | 588 µs |
| `broadphase/aabb_tree_1000_row` | 4.69 ms | 4.65 ms |
| `b3/step_10_bodies` | 70.7 µs | 54.6 µs |
| `b3/step_100_bodies` | 921 µs | 649 µs |
| `b3/step_1000_bodies` | 9.07 ms | 5.84 ms |
| `b3/step_100_bodies_substep4` | 7.58 ms | 6.27 ms |
| `b2/step_10_bodies` | 28.5 µs | 21.9 µs |
| `b2/step_100_bodies` | 348 µs | 253 µs |
| `b2/step_1000_bodies` | 3.76 ms | 2.33 ms |
| `world/step_1000_bodies` (2D) | 3.89 ms | 2.48 ms |

**Reading it.**
- **The large scenes are near the 2D ratios** (5.4–5.6× in 3D). 2D's `world/step_*` are now 5.3× (10 bodies), 2.7×
  (100) and 2.9× (1,000) against the bench history. After the change, the hash's sorts of 1,000 pairs and 392 records, with one method call per element, are
  most of the rest of the broadphase. That is codegen, not an algorithm.
- **The small and sub-stepped scenes are the outliers** (11×). A frame pays fixed costs per body slot (the level array,
  the box array) and per sub-step. The four sub-steps of a resting floor pile solve many contacts each. Not profiled
  yet.
- **The AABB tree didn't move**: its cost is elsewhere (M2a's finding stands).
- **A loaded machine misleads.** While other benchmark runs held several cores, `b3/step_100_bodies` read 3.07 ms. Quiet,
  the same code reads 921 µs. These rows were taken only when nothing else ran above half a core.

## M5 part 4: the 3D world and its particles (2026-11-10)

x86_64 ELF, measured with nothing else above half a core. Rust's rows are criterion on the 3D build (`cargo bench
--all-features -- 'world/step|substep/|particles/'`, medians, rerun in the same quiet session). The `b3/step_*` rows
now run through `ImPhysicsWorld`, as Rust's do; part 3 ran them through the backend's `step` and `finish_step`. The
`b3/particles/*` rows are M3 part 4's scenes on the 3D world.

| Bench | Body | Rust (3D build) | Cyrius | Ratio |
|---|---|---|---|---|
| `b3/step_empty` | an empty world's step (`world/step_empty`) | 70.5 ns | 424 ns | 6.0× |
| `b3/step_10_bodies` | 10 balls in rows of 5 (`world/step_10_bodies`) | 4.96 µs | 56.3 µs | 11× |
| `b3/step_100_bodies` | 100 balls in rows of 10 (`world/step_100_bodies`) | 115 µs | 663 µs | 5.7× |
| `b3/step_1000_bodies` | 1,000 balls in rows of 32 (`world/step_1000_bodies`) | 1.08 ms | 6.00 ms | 5.6× |
| `b3/step_100_bodies_substep4` | 100 balls on a floor, 4 sub-steps (`substep/step_100_bodies_substep4`) | 550 µs | 6.17 ms | 11× |
| `b3/step_stack5_resting` | a settled stack of five boxes, kept awake | — | 82.2 µs | — |
| `b3/particles/step_100_particles` | a fresh world's first step, 100 particles (`particles/step_100_particles`) | 1.90 µs | 9.90 µs | 5.2× |
| `b3/particles/step_1000_particles` | the same with 1,000 | 6.39 µs | 94.0 µs | 15× |
| `b3/particles/step_100_particles_with_floor` | a floor and 100 falling particles, stepped on | 338 ns | 2.85 µs | 8.4× |
| `b3/particles/spawn_particle` | spawn one particle | 19.9 ns | 714 ns | 36× |
| `b3/particles/emitter_step` | an emitter at 100/s, lifetime 0.5 | 505 ns | 18.5 µs | 37× |

**Reading it.**
- **The world costs about 35 ns a frame over the backend.** `b3/step_empty` went from 389 ns (part 3, the backend) to
  424 ns: the frame counter and an empty particle pass. The body scenes are within 3 % of part 3's.
- **The particle rows match 2D's** (M3 part 4: 9.92 µs, 93.0 µs, 694 ns, 18.5 µs). The particle code is shared, and
  its slow rows are S5's record copies, as recorded there.
- **The floor row is a broadphase finding.** Its particles expire after 600 of its 100,000 frames, so it times a
  world with one static box. A one-off probe split that frame: 2.42 µs is the backend's sub-step, 1.84 µs of it the
  broadphase's rebuild for that one box; the world adds 0.28 µs. Rust's whole frame takes 338 ns. That fixed cost is
  a small part of the 10-body frame's 56 µs, so part 3's 11× rows are still unexplained. Recorded as a finding, not
  acted on (speed is measured, not gated).

## ADR 0008 #4: the full 3D body state (2026-11-10)

x86_64 ELF, quiet machine. Rust's rows are criterion on the 3D build (`cargo bench --all-features --
'mutation/get_body_state|mutation/set_body_state'`, medians). Cyrius runs the same scenes through the 3D world.

| Bench | Body | Rust (3D build) | Cyrius | Ratio |
|---|---|---|---|---|
| `b3/mutation/get_body_state` | a ball's state read (`mutation/get_body_state`) | 11.5 ns | 40 ns | 3.5× |
| `b3/mutation/set_body_state` | a state written (`mutation/set_body_state`) | 26.9 ns | 379 ns | 14× |
| `b3/get_body_state` | part 1's row: a state read on the 3D state | — | 40 ns | — |

**Reading it.**
- **A get is now a copy.** Part 1's `b3/get_body_state` took 338 ns, nearly all of it the correctly rounded `atan2`
  of 2·atan2(q.z, q.w). The 2.0 state copies the quaternion instead, and Rust, which still computes its `atan2`, is
  3.5× faster.
- **A set is mostly the inertia refresh.** Rust's set computes a `sin_cos` for its angle; the 2.0 set stores the
  quaternion. Both then refresh R·I⁻¹·Rᵀ: a quaternion-to-matrix conversion and two 3×3 products. A one-off probe
  timed the port's refresh alone at 304 ns of the 379. Its chain of by-value struct calls is the cost, as in M4's math
  rows. Recorded, not acted on.

## M6 part 1: snapshots at the struct (2026-11-10)

x86_64 ELF, quiet machine. Cyrius only: Rust's `snapshot/*` rows serialize to bitcode bytes, and the port's bytes come
with part 2. These rows run Rust's scenes at the struct (ADR 0013): a capture into an `ImWorldSnapshot` and its
`free`, and a restore into a fresh world and its `free`.

| Bench | Body | Cyrius |
|---|---|---|
| `snapshot/capture_empty (struct)` | an empty world (Rust's `serialize_empty` scene) | 1.39 µs |
| `snapshot/capture_100_bodies (struct)` | 100 balls in rows of 10 (Rust's `serialize_100_bodies` scene) | 208 µs |
| `snapshot/restore_100_bodies (struct)` | those 100 restored into a fresh world (Rust's `roundtrip_100_bodies` scene) | 234 µs |

About 2 µs a body each way. Each body copies its record (224 B), its collider's record (320 B) with the shape, and
allocates its collider list; how the 2 µs splits between them is not profiled yet. Part 2 sets Rust's byte rows beside
these.

## M6 part 2: the binary form against Rust (2026-11-10)

x86_64 ELF, quiet machine. Rust's rows are criterion on the default 2D build with `serialize` (`cargo bench --features
serialize -- snapshot/`, medians), which writes bitcode. Cyrius writes ADR 0013's binary form into a reused buffer.

| Bench | Body | Rust | Cyrius | Ratio |
|---|---|---|---|---|
| `snapshot/serialize_empty` | an empty world's bytes | 1.35 µs | 2.24 µs | 1.7× |
| `snapshot/serialize_100_bodies` | 100 balls in rows of 10 | 14.5 µs | 282 µs | 19× |
| `snapshot/roundtrip_100_bodies` | those bytes into a fresh world | 33.6 µs | 357 µs | 11× |

**Reading it.**
- **The two snapshots hold different amounts.** Rust 1.4.0 writes descriptors and the kinematic state. The port
  writes the whole state: mass properties, accumulators, sleep timers, arena slots, collider lists, manifolds and
  the tracker. In the port a body with one collider is 30 words, and a ball collider another 19.
- **The capture dominates.** `serialize_100_bodies` is a capture (208 µs, part 1's struct row) plus 74 µs of encoding
  and frees. The capture copies whole records and allocates a list per body. Part 1 left its 2 µs a body
  unprofiled, and it still is.
- **Recorded, not acted on**: speed is measured, not gated. Part 5 (benches and the close) is the place to profile
  the capture.

## M6 part 3: the JSON form (2026-11-10)

x86_64 ELF, quiet machine. Cyrius only: Rust has no bench for a snapshot's JSON. The scene is Rust's 100 balls.

| Bench | Body | Cyrius |
|---|---|---|
| `snapshot/to_json_100_bodies` | the snapshot written as JSON | 2.31 ms |
| `snapshot/json_roundtrip_100_bodies` | that text read and restored into a fresh world | 3.70 ms |

A ball writes 29 floats (22 in its body record, 7 in its collider), so about 2,900 in all, each in serde_json's shortest
form. That is about 0.8 µs a float, near the printer's cost in the M1b serde rows (`serialize_config` 8.9 µs). The binary form is 8× faster to write (282 µs) and 10× faster
to read back (354 µs).

## M6 part 4: 3D snapshots against Rust (2026-11-10)

x86_64 ELF, quiet machine. Rust's rows are criterion on the 3D build (`cargo bench --all-features -- snapshot/`,
medians, bitcode). Cyrius writes ADR 0013's binary form for the 3D world into a reused buffer.

| Bench | Body | Rust (3D build) | Cyrius | Ratio |
|---|---|---|---|---|
| `b3/snapshot/serialize_empty` | an empty world's bytes | 1.23 µs | 2.13 µs | 1.7× |
| `b3/snapshot/serialize_100_bodies` | 100 balls in rows of 10 | 13.7 µs | 396 µs | 29× |
| `b3/snapshot/roundtrip_100_bodies` | those bytes into a fresh world | 37.2 µs | 478 µs | 13× |

The 3D body record is 496 B against 2D's 224 B: the full orientation, the angular-velocity vector and three inertia
tensors. Rust's 3D snapshot writes the body's descriptor and the angle and spin about z only. The 2D rows' reading
holds (§M6 part 2): the struct capture dominates and is not profiled yet.

## M6 part 5: the capture profiled (2026-11-10)

x86_64 ELF, quiet machine. A temporary probe split the 2D struct capture of Rust's 100-ball scene (205 µs that run):

| Piece | Time |
|---|---|
| 100 body records (224 B) and collider records (320 B) through the stdlib's byte-loop `memcpy` | 87 µs |
| the same as 8-byte word copies (S5) | 12 µs |
| 100 shape clones | 63 µs |
| the body and collider arenas' slots (byte loop) | 7 µs |
| 100 collider lists (reserve, push, free) | 4 µs |
| freeing the snapshot | 12 µs |

A ball owns no arrays. The collider's record copy had already copied its shape whole, and the clone copied the shape's
184 bytes two or three more times: in `clone`, out of it, and into the record. Capture and load now skip the clone for a
shape whose array counts and pointers are all 0. Before and after, on the same quiet machine:

| Bench | Rust | Before | After | Change | Ratio after |
|---|---|---|---|---|---|
| `snapshot/capture_100_bodies (struct)` | — | 209.7 µs | 144.8 µs | −31% | — |
| `snapshot/restore_100_bodies (struct)` | — | 234.7 µs | 165.6 µs | −29% | — |
| `snapshot/serialize_100_bodies` | 14.5 µs | 282.8 µs | 220.7 µs | −22% | 15× |
| `snapshot/roundtrip_100_bodies` | 33.6 µs | 359.3 µs | 286.0 µs | −20% | 8.5× |
| `b3/snapshot/serialize_100_bodies` | 13.7 µs | 389.9 µs | 329.7 µs | −15% | 24× |
| `b3/snapshot/roundtrip_100_bodies` | 37.2 µs | 481.1 µs | 415.5 µs | −14% | 11× |

The empty-world and JSON rows are unchanged within noise (`to_json_100_bodies` 2.30 → 2.31 ms,
`json_roundtrip_100_bodies` 3.75 → 3.63 ms; formatting dominates them).

Of the 145 µs capture that remains, 87 µs is the byte-loop copies: S5 upstream, whose numbers now include this row.
Speed is measured, not gated, so the port keeps the stdlib's `memcpy`.

## M7 part 2: every Rust benchmark beside its twin (2026-11-10)

All 41 benches of `rust-old/benches/simulation.rs` with their Cyrius twins, on both profiles. The port plan counted 38:
the three `snapshot/*` benches are behind Rust's `serialize` feature. Every run was on a quiet machine. Rust's numbers
are criterion medians from its 2D build (`cargo bench --features serialize --bench simulation`) and its 3D build
(`--all-features`), on rustc 1.99.1. Cyrius's numbers are `cyrius bench` averages over `tests/impetus.bcyr` and
`tests/impetus_3d.bcyr`, on cyrius 6.7.18. `python3 -I scripts/bench_record.py . <rust 2D log> <rust 3D log>
<cyrius 2D log> <cyrius 3D log>` regenerates the table, and `--check` fails when a Rust bench has no twin.

| Rust bench | Rust 2D | Cyrius 2D | Ratio | Rust 3D | Cyrius 3D | Ratio |
|---|---:|---:|---:|---:|---:|---:|
| `world/step_empty` | 112 ns | 419 ns | 3.7× | 68.7 ns | 444 ns | 6.5× |
| `world/step_10_bodies` | 4.45 µs | 22.6 µs | 5.1× | 5.01 µs | 56.7 µs | 11× |
| `world/step_100_bodies` | 101 µs | 266 µs | 2.6× | 115 µs | 663 µs | 5.7× |
| `world/step_1000_bodies` | 861 µs | 2.44 ms | 2.8× | 1.08 ms | 6.27 ms | 5.8× |
| `bodies/add_body` | 83 ns | 1.12 µs | 13× | 112 ns | 2.26 µs | 20× |
| `bodies/add_remove_body` | 63.7 ns | 580 ns | 9.1× | 63.7 ns | 1.13 µs | 18× |
| `bodies/add_body_with_collider` | 222 ns | 3.02 µs | 14× | 293 ns | 5.24 µs | 18× |
| `bodies/add_joint` | 24.4 ns | 1.14 µs | 47× | 29.7 ns | 1.55 µs | 52× |
| `forces/apply_force` | 2.92 ns | 42 ns | 14× | 7.03 ns | 57 ns | 8.1× |
| `forces/apply_impulse` | 1.95 ns | 38 ns | 19× | 2.19 ns | 40 ns | 18× |
| `forces/force_magnitude` | 2.15 ns | 12 ns | 5.6× | — | as 2D | — |
| `forces/gravity_force` | 1.33 ns | 37 ns | 28× | — | as 2D | — |
| `materials/preset_steel` | 1.33 ns | 20 ns | 15× | — | as 2D | — |
| `materials/preset_rubber` | 1.33 ns | 20 ns | 15× | — | as 2D | — |
| `materials/quantity_display` | 81.7 ns | 804 ns | 9.8× | — | as 2D | — |
| `materials/degrees_to_radians` | 1.07 ns | 6 ns | 5.6× | — | as 2D | — |
| `materials/quantity_new` | 1.07 ns | 5 ns | 4.7× | — | as 2D | — |
| `serde/serialize_body_desc` | 256 ns | 3.45 µs | 13× | — | as 2D | — |
| `serde/deserialize_body_desc` | 282 ns | 6.99 µs | 25× | — | as 2D | — |
| `serde/serialize_config` | 432 ns | 8.78 µs | 20× | — | as 2D | — |
| `serde/roundtrip_collider_desc` | 895 ns | 15.9 µs | 18× | — | as 2D | — |
| `particles/step_100_particles` | 1.86 µs | 9.96 µs | 5.3× | 1.89 µs | 10 µs | 5.3× |
| `particles/step_1000_particles` | 5.69 µs | 98.2 µs | 17× | 6.42 µs | 95.4 µs | 15× |
| `particles/step_100_particles_with_floor` | 457 ns | 1.59 µs | 3.5× | 335 ns | 2.86 µs | 8.5× |
| `particles/spawn_particle` | 19.8 ns | 711 ns | 36× | 19.9 ns | 715 ns | 36× |
| `particles/emitter_step` | 492 ns | 18.7 µs | 38× | 525 ns | 18.7 µs | 36× |
| `snapshot/serialize_empty` | 1.24 µs | 2.23 µs | 1.8× | 1.21 µs | 2.18 µs | 1.8× |
| `snapshot/serialize_100_bodies` | 15 µs | 219 µs | 15× | 14.5 µs | 336 µs | 23× |
| `snapshot/roundtrip_100_bodies` | 33.4 µs | 286 µs | 8.6× | 37.7 µs | 421 µs | 11× |
| `queries/raycast_100_bodies` | 975 ns | 9.97 µs | 10× | 1.06 µs | 17 µs | 16× |
| `queries/overlap_sphere_100_bodies` | 1.36 µs | 13.9 µs | 10× | 0.97 ns | 7 ns | 7.2× |
| `mutation/get_body_state` | 8.43 ns | 60 ns | 7.1× | 11.6 ns | 41 ns | 3.5× |
| `mutation/set_body_state` | 3.41 ns | 63 ns | 18× | 26.8 ns | 376 ns | 14× |
| `mutation/set_body_type` | 13.8 ns | 175 ns | 13× | 29.1 ns | 1.01 µs | 35× |
| `springs/spring_1d_step` | 5.08 ns | 29 ns | 5.7× | — | as 2D | — |
| `springs/spring_2d_step` | 6.11 ns | 59 ns | 9.7× | — | as 2D | — |
| `springs/spring_settle_frames` | 1.43 µs | 1.87 µs | 1.3× | — | as 2D | — |
| `substep/step_100_bodies_substep4` | 625 µs | 2.37 ms | 3.8× | 548 µs | 6.22 ms | 11× |
| `stacking/box_stack_10` | 10.6 µs | 70.1 µs | 6.6× | 10.4 µs | 129 µs | 12× |
| `joints/revolute_chain_20` | 14.5 µs | 107 µs | 7.4× | 10.6 µs | n/a (ADR 0008 #5) | — |
| `broadphase/aabb_tree_1000_row` | 517 µs | 5.69 ms | 11× | 438 µs | 7.44 ms | 17× |

"as 2D" marks a profile-free row (forces, materials, serde, springs): the same code on both profiles, timed once.
Rust's 3D world has no overlap query, so `queries/overlap_sphere_100_bodies` returns nothing on either side in 3D.
`joints/revolute_chain_20` has no 3D twin, because the 3D profile refuses Revolute (ADR 0008 #5) while Rust's 3D build
steps the links unjoined.

**Reading it.**
- **The overall gap.** 2D's median ratio is 10× (geometric mean 9.4×) over 41 rows, ranging from 1.3×
  (`spring_settle_frames`) to 47× (`add_joint`). 3D's median is 13× (geometric mean 12×) over 26 rows, ranging from
  1.8× to 52×.
- **The frame is closest.** Rust's whole-step rows (`world/step_*`, `substep`, `stacking`, `joints`, `broadphase`)
  run at 2.6–11× in 2D (geometric mean 4.8×) and 5.7–17× in 3D (9.1×). A frame does enough arithmetic per call that
  call overhead matters less.
- **The widest gaps are the smallest bodies.** Rust's `add_joint` (24 ns), `apply_impulse` (2 ns) and
  `spawn_particle` (20 ns) are a few instructions inlined. The port makes calls and copies records with the
  byte-loop `memcpy` (S5, port plan §8), as the earlier milestones measured.
- **The AABB-tree step** (`broadphase/aabb_tree_1000_row`, 11× in 2D) is mostly the tree. The Cyrius-only
  `broadphase/aabb_tree_1000_row (rebuild only)` row rebuilds and queries the same 1,000 AABBs in 4.73 ms, of the
  step's 5.69 ms. This is M2's finding, still open. The spatial hash, the default broadphase, rebuilds the same row
  in 588 µs.
- **New rows**, none profiled yet:
  - the 2D queries, 10×;
  - `set_body_type`, 13× in 2D and 35× in 3D (1.01 µs);
  - the box stack, 6.6× and 12×;
  - the revolute chain in 2D, 7.4×.

  Speed is measured, not gated.

**Renamed.** M2's Cyrius-only tree row was `broadphase/aabb_tree_1000_row`. It is now `broadphase/aabb_tree_1000_row
(rebuild only)`, and Rust's name belongs to the world-step twin. Its numbers in the M2 and M5 sections above are
that rebuild-only row.

## 2.1.0 (2026-12-24): cyrius 6.7.24 against 6.7.18

Every row of both suites, 2.0.0 on cyrius 6.7.18 and hisab 3.4.1 beside 2.1.0 on cyrius 6.7.24 and hisab 3.6.0.

**Method.** The host was busy with other work, so wall time was useless. Both binaries came from a copy of the bench
sources that reads the process's CPU time and runs fewer iterations, the same in both; they ran alternately, eight times
each, and a cell is the least of the eight. A busy core is a slow one: the 6.7.18 column is about twice the quiet
machine's in the table above. Only the last column says anything, and Rust was not run again.

| Bench | 2.0.0, cyrius 6.7.18 | 2.1.0, cyrius 6.7.24 | New / old |
|---|---:|---:|---:|
| `world/step_100_bodies` | 479 µs | 346 µs | 0.72 |
| `world/step_1000_bodies` | 5.06 ms | 3.45 ms | 0.68 |
| `stacking/box_stack_10` | 199 µs | 127 µs | 0.64 |
| `joints/revolute_chain_20` | 240 µs | 142 µs | 0.59 |
| `broadphase/aabb_tree_1000_row` | 12.0 ms | 7.47 ms | 0.62 |
| `queries/raycast_100_bodies` | 22.8 µs | 16.1 µs | 0.71 |
| `b3/step_100_bodies` | 1.35 ms | 977 µs | 0.73 |
| `b3/step_1000_bodies` | 13.4 ms | 10.2 ms | 0.76 |
| `b3/stacking/box_stack_10` | 288 µs | 209 µs | 0.73 |
| `bodies/add_body` | 3.21 µs | 1.04 µs | 0.32 |
| `bodies/add_joint` | 3.26 µs | 980 ns | 0.30 |
| `particles/emitter_step` | 37.9 µs | 12.3 µs | 0.32 |
| `snapshot/roundtrip_100_bodies` | 635 µs | 169 µs | 0.27 |
| `b3/snapshot/roundtrip_100_bodies` | 944 µs | 299 µs | 0.32 |
| `snapshot/to_json_100_bodies` | 5.33 ms | 2.09 ms | 0.39 |
| `snapshot/json_roundtrip_100_bodies` | 8.98 ms | 5.54 ms | 0.62 |
| `serde/serialize_config` | 19.2 µs | 7.26 µs | 0.38 |
| `serde/deserialize_body_desc` | 16.1 µs | 10.2 µs | 0.63 |
| `materials/quantity_display` | 1.95 µs | 810 ns | 0.42 |
| `math/exp_cr` | 205 ns | 65 ns | 0.32 |
| `math/sin_cos_cr` | 381 ns | 148 ns | 0.39 |
| `math/hypot_cr` | 336 ns | 218 ns | 0.65 |
| `math/pow_cr` | 1.48 µs | 154 ns | 0.10 |
| `math/atan2_cr` | 1.73 µs | 134 ns | 0.08 |

**Reading it.**
- **Nothing is slower.** Over the rows with a Rust twin (M7 part 2), 2.1.0 takes a geometric mean of 0.57 of 2.0.0's time
  in 2D (41 rows) and 0.58 in 3D (26). The whole-frame rows take 0.67 (0.59 to 0.74) and 0.77 (0.72 to 0.86). The
  slowest of all 129 rows is `materials/preset_steel`, at 0.99.
- **The record copies.** The rows that add a body, a joint or a particle, or capture and restore a world, take 0.15 to
  0.39 of their time: `memcpy` moves a word at a time from cyrius 6.7.19 (S5).
- **The transcendentals** are ganita's correctly rounded functions, which replace impetus's own. They are 1.5 to 13 times
  as fast, for the same bits.
- **The JSON writers** take the stdlib's float digits (`lib/float_text.cyr`), which replace impetus's bignum printer, and
  take half their time or less. The readers gain less: they now count a field's keys before they read it, to refuse a
  repeated one.
- **The rest is the compiler's.** The struct-value kernel of port plan §8 takes 283 ns a call on cyrius 6.7.24, and
  329 ns on 6.7.18; the same arithmetic on f64 locals takes 80 and 139.

## 2.1.2 (2027-01-02): what contacts by whole sides cost in 3D

**Method.** Instructions, not time, because the host was busy: `perf stat -e instructions:u` of a program that lets 100
bodies settle for 60 steps, and of the same program with 60 steps more; a cell is a sixtieth of the difference. The default
config, a floor of 30 m, bodies 0.6 m high. "Kept awake" means that each body gets a force of 0 in each step. cyrius 6.7.24
on x86_64. Rust was not run again.

| 100 bodies, one step | 2.1.1 | 2.1.2 | New / old |
|---|---:|---:|---:|
| crates in towers of five, kept awake | 13.1 M | 29.7 M | 2.26 |
| the same, left alone | 13.1 M | 14.9 M | 1.14 |
| crates one by one, kept awake | 11.2 M | 23.1 M | 2.07 |
| hulls in towers of five, kept awake | 42.0 M | 40.5 M | 0.96 |
| hulls one by one, kept awake | 21.6 M | 30.4 M | 1.41 |
| balls in towers of five, kept awake | 12.0 M | 13.3 M | 1.10 |
| balls one by one, kept awake | 10.2 M | 11.3 M | 1.11 |

A crate had one contact point and has four, so about twice the work is what it takes for it to lie still. In 2.1.1 the crates
never slept, so leaving them alone saved nothing.

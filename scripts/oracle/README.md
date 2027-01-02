# scripts/oracle: what the port derives from the Rust oracle

`oracle` drives the frozen Rust impetus 1.4.0 in [`rust-old/`](../../rust-old/), with its hidden
`oracle` hooks (port plan §4 step 0), and writes two kinds of output:
- **The golden corpus, `tests/golden/<module>.tsv`** (port plan §4 step 5). It has one row per
  call, with every float as its IEEE-754 bit pattern. The Cyrius parity harnesses
  (`tests/parity_2d.tcyr`, and `tests/parity_3d.tcyr` from M4) replay every row against the
  port and check it within its tolerance class.
- **The generated Cyrius sources**: `src/constants.cyr` (the public constants), `src/constants_private.cyr` (the
  ported modules' private ones), and data modules as milestones need them (step 6). No value the port reads is
  typed by hand.

```sh
cargo run --release --locked --manifest-path scripts/oracle/Cargo.toml                   # 2D + shared: write
cargo run --release --locked --manifest-path scripts/oracle/Cargo.toml -- --check        # verify; exit 1 on any difference
cargo run --release --locked --manifest-path scripts/oracle/Cargo.toml \
    --no-default-features --features b3 [-- --check]                                     # 3D
python3 -I scripts/oracle/validate.py .                                                  # independent re-check
```

The format, the comparison rules and the generator's structure are kimiya's
(its `scripts/oracle/README.md`), which are tanmatra's: every port's
harness reads the same files. This README records what is specific to impetus.

## Rules

- **`rust-old/` is never built in place or edited.** This crate depends on it by path.
  `Cargo.lock` was seeded from `rust-old/Cargo.lock`, so every shared dependency is the version
  the oracle was tested with (hisab 1.4.0, which links glam 0.29.3).
- **Two builds.** The oracle's `2d` and `3d` features are exclusive, so the crate is built with
  `b2` (default) or `b3`. Each build **owns** its files: `b3` every `b3_*.tsv`; `b2` everything
  else (the shared modules, `b2_*.tsv` and the generated `.cyr` files). `modules.txt` lists the
  union, so either build keeps it current; the stale and platform checks look only at owned files.
- **The output is deterministic.** Two runs give byte-identical files, and `--check` passes on
  any machine with the recorded glibc. Grids use only + − × ÷, `floor`, decimal parsing, bit
  construction and seeded xorshift; never a transcendental std method, never a timestamp or a
  hash-map order.
- **glibc, not the `libm` crate.** impetus calls the std f64 methods, so `sin_cos`, `atan2`,
  `hypot`, `exp` and `powf` are the host glibc's bits (`src/glibc.rs`). Every TSV header records
  the glibc and the CPU class (`glibc 2.44 x86_64 fma`), and `--check` refuses a corpus from
  another one.
- **The corpus is regenerated only from the oracle.** A wrong oracle value is fixed in Rust as
  1.4.x, then regenerated. It is never patched in a `.tsv`.
- **Modules arrive with their milestone.** Each one starts by adding its golden emitter
  (`src/m_<module>.rs`, the grid from the port plan §6) and, where it has data, its Cyrius
  emitter (`src/t_<module>.rs`), registered in `src/main.rs`.

| Module | Build | Milestone | Golden rows | Golden emitter | Generated Cyrius |
|---|---|---|---|---|---|
| `constants` | b2 | M0 | 3 | `src/m_constants.rs` | `src/constants.cyr` (`src/t_constants.rs`, with the completeness proof) |
| `math` | b2 | M0 (+ `f64::signum`, M4) | 19,491 (+ 22 corrected) | `src/m_math.rs` | — |
| `config`, `material`, `units`, `force` | b2 | M1a | 293, 2,046, 2,236, 1,308 | `src/m_<module>.rs` | — |
| `fmtf`, `json` | b2 | M1b (json: + the particle types, M3) | 37,576, 1,127 | `src/m_fmtf.rs`, `src/m_json.rs` | — |
| `spring`, `types` | b2 | M1b | 1,000, 1 | `src/m_spring.rs`, `src/m_types.rs` | — |
| `broadphase` | b2 | M2 | 76 | `src/m_broadphase.rs` | — |
| `b2_mass` | b2 | M2 | 75 | `src/m_b2_mass.rs` | — |
| `b2_narrow` | b2 | M2 | 17,854 (+ 3 corrected) | `src/m_b2_narrow.rs` | — |
| `b2_ray` | b2 | M2 | 14,754 (+ 39 corrected) | `src/m_b2_ray.rs` | — |
| `b2_state` | b2 | M3 | 411 | `src/m_b2_state.rs` | — |
| `b2_contact` | b2 | M3 | 418 (+ 28 corrected) | `src/m_b2_contact.rs` | — |
| `b2_step` | b2 | M3 | 214 (+ 4 corrected) | `src/m_b2_step.rs` | — |
| `world_step` | b2 | M3 | 198 | `src/m_world.rs` | — |
| `b3_math` | b3 | M4 | 7,316 | `src/m_b3_math.rs` | — |
| `b3_narrow` | b3 | M4 | 16,340 (+ 52 corrected) | `src/m_b3_narrow.rs` | — |
| `b3_ray` | b3 | M4 | 4,138 (+ 28 corrected) | `src/m_b3_ray.rs` | — |
| `b3_body` | b3 | M4 | 234 | `src/m_b3_body.rs` | — |
| `b3_state` | b3 | M5 | 414 (+ 2 corrected) | `src/m_b3_state.rs` | — |
| `b3_step` | b3 | M5 | 333 (+ 250 corrected) | `src/m_b3_step.rs` | — |
| `b3_contact` | b3 | M5 | 450 (+ 330 corrected) | `src/m_b3_contact.rs` | — |
| `b3_world` | b3 | M5 | 190 (+ 85 corrected) | `src/m_b3_world.rs` | — |
| `b3_frames` | b3 | 2.1.2 | 85 | `validate.py`, not the oracle (below) | — |
| (private constants) | b2 | M2 | — | — | `src/constants_private.cyr` (`src/t_private.rs`: every library `const` of `aabb_tree.rs`, `spatial_hash.rs`, `backend_2d/joints.rs`, `backend_2d/solver.rs`, `backend_2d/types.rs`, `backend_3d/narrowphase.rs`, `backend_3d/types.rs` and `world.rs`, emitted or excused (a
function's local `const` counts, as `obb_obb_3d`'s `REL_TOL`); a `[f64; N]` array, which may span lines, becomes N globals `_0` … `_{N-1}`) |

## Format 1

As kimiya's README, *Format 1* and *Comparison*: five header lines, then one row per call,

```text
fn <TAB> class <TAB> inputs <TAB> outputs <TAB> note
```

with typed tokens (`f:` bits, `i:`, `e:`, `s:`, `n:`, `E:`, `v:`) and classes A (exact),
B (≤ 2 ulp, expected 0), C (≤ K ulp, K per function from step 8) and D (relative 1e-12).
impetus adds two classes at M3 (port plan §5), as new row shapes rather than new tokens:
**S** single-step rows (a state dump in, a state dump out) and **R** reference scenarios, whose
format is specified when M3 adds the first emitter.

impetus specifics:
- `const` rows hold integers (`i:`): every public constant is a `u32` limit.
- `f64::sin_cos` has two outputs, sin then cos. `validate.py` checks they equal the separate
  `f64::sin` and `f64::cos` rows.
- `f64::powi2` and `f64::powi3` are `x.powi(2)` and `x.powi(3)` with **literal** exponents, as
  impetus writes them: LLVM expands them to products, which is what the port must reproduce.
- A handle is `i:` of its word: two's complement above `i64::MAX`, the port's own representation.
  A payload enum (`ColliderShape`, `JointType`, `CollisionEvent`) is `e:<Enum>.<Variant>` then the
  variant's fields; a `Vec` is `v:<len>` then its elements (`flat.rs`).
- Broadphase rows (`broadphase.tsv`) give the boxes in insertion order (`v:N`, then min and max per box; the hash
  rows start with the cell size) and the sorted candidate pair set (`v:P`, then the two input indices per pair).
  The structures are shared by both backends, so the 2D build emits the 3D rows too.
- Mass rows (`b2_mass.tsv`, the 2D build only) come from a world dump. Each row builds a `PhysicsWorld` with one
  body (`e:BodyType`, `fixed_rotation`), adds its colliders through the public `add_collider`, and reads the body
  back from `oracle_dump()`. Inputs: `v:<colliders>`, then per collider its shape (`flat::shape`), offset x and y,
  density, and `n:` or the explicit mass. Outputs: mass, inertia (about the body origin), inv_mass, inv_inertia.
- glam rows (`b3_math.tsv`, the 3D build only) call glam 0.29.3's `DVec3`, `DQuat` and `DMat3` through hisab 1.4.0's
  re-export (an optional dependency of the `b3` build, already in the lock). A vector is 3 f64 tokens, a quaternion 4
  (x, y, z, w), a matrix 9 by columns. Class A for one IEEE operation per output, B for compositions, C for the
  rotations built on `sin_cos` (ADR 0012).
- 3D narrowphase rows (`b3_narrow.tsv`, the 3D build only) go through the hook `contact_3d`. Inputs: shape A
  (`flat::shape`), A's position x, y, z and rotation x, y, z, w, then shape B and its pose. `b3::contact` outputs `n:` or
  the normal x, y, z (A to B), the depth and the point x, y, z. Class A: the 3D narrowphase has no transcendental. Its
  input rotations are normalized from rational components (a square root, no sin or cos), so no row depends on the
  host's libm.
- 3D ray rows (`b3_ray.tsv`, the 3D build only) build a 3D world of static bodies, one collider each, through the
  public API. Inputs: `v:<bodies>`, then per body its position x, y, z, rotation about z, shape, collider offset x, y,
  z and layer (`i:`); then the ray's origin, direction, max distance, and the layer mask (`raycast_filtered`) or `n:`
  (`raycast`). Output: `n:`, or the hit's collider handle, point x, y, z, normal x, y, z and distance. Class C (the
  rotation's `sin_cos`). Rust's 3D world has no overlap queries, so there are no 3D overlap rows.
- 3D body rows (`b3_body.tsv`, the 3D build only) come from a world dump, as the 2D mass rows do, with a full
  `BodyDesc` (`flat::body_desc`) and per collider its shape, offset x, y and z, density, and `n:` or the explicit mass.
  Outputs: every stored body field but the handle and type (`Body3dDump`), matrices by columns. Class C (the z
  rotation's `sin_cos`).
- Narrowphase rows (`b2_narrow.tsv`, the 2D build only) go through the hooks `contacts_2d` and `shapes_touch_2d`.
  Inputs: shape A (`flat::shape`), A's x, y and rotation, then shape B and its pose. `b2::contacts` (class C)
  outputs `v:N` and each contact's normal x, y (A to B), depth and world point x, y, in generation order;
  `b2::shapes_touch` (class A) outputs `i:0` or `i:1`. Every box has finite, non-negative half extents, because a
  round shape against a box reaches Rust's `f64::clamp(-h, h)`, which panics on an inverted range.
- Query rows (`b2_ray.tsv`, the 2D build only) build a world of static bodies, one collider each, through the public
  API. Inputs: `v:<bodies>`, then per body its x, y, rotation, shape, collider offset x, y and layer (`i:`); then the
  query. `b2::raycast` (class C) takes origin x, y, direction x, y, max distance and layer mask
  (`raycast_filtered`), and outputs `n:` or the hit's collider handle, point x, y, normal x, y and distance.
  `b2::overlap_sphere` (centre, radius) and `b2::overlap_aabb` (min, max), class A, output `v:N` and the handles found.
  The emitters share their shape builders (`src/shapes.rs`).
- State rows (`b2_state.tsv`, the 2D build only) are scripts. Inputs: `v:<ops>`, then each op as `e:Op.<Name>` and its
  arguments (descriptors as `flat.rs` writes them, handles as `i:` words). Outputs: each op's result (a handle, `i:0`,
  an error `E:`, a `BodyState`, a count), then the backend dump, `src/dump2d.rs`. The dump gives the three arenas'
  slots (occupied, generation, next free), free-list heads and staleness, every body, collider and joint field,
  `body_colliders` in handle order, the manifolds in key order and the tracker. `b2::state_script_orphan` rows add a
  collider or joint for a missing body (ADR 0008 #1).
- 3D state rows (`b3_state.tsv`, the 3D build only) are the same scripts on `PhysicsState3d`, with 3D shapes,
  positions, offsets and impulse points, and the backend dump of `src/dump3d.rs` (full quaternions, angular velocity
  vectors and inertia tensors; no manifolds, which the 3D backend doesn't keep). A state read or written is the 2.0 3D
  `BodyState` (ADR 0008 #4, 16 tokens with the quaternion and the angular-velocity vector): a get's is the body's full
  state from the dump, and a set's is the state Rust stores for its angle and spin, `DQuat::from_rotation_z(θ)` and
  (0, 0, ω), which the generator checks against the dump after the call. Class C: a body added turned about z goes
  through `sin_cos`. The arena, pair-list and tracker tokens
  both dumps write are `src/dumpcore.rs`'s. `b3::state_script_orphan` scripts add a collider or joint for a missing
  body (ADR 0008 #1), and `b3::state_script_unsupported` ones a Revolute or Prismatic joint or a motor, which the 3D
  port refuses (ADR 0008 #5); no other script adds one.
- Single-step rows (`b2_step.tsv`, class S at class C, the 2D build only): inputs are the world config (`flat::config`,
  its `step` the frame index) and the backend dump at frame k, taken after that frame's forces; outputs are the dump at
  k + 1 and the frame's events. M3b's scenes give every collider collision mask 0, so nothing pairs and the contact
  stages are empty. `b2_contact.tsv` (M3c) has the same format, with scenes whose colliders touch.
- 3D single-step rows (`b3_step.tsv`, class S at class C, the 3D build only) have `b2_step.tsv`'s format with the
  3D dump: the config, then the dump at frame k after that frame's forces; out, the dump at k + 1 and the events. M5
  part 2's scenes give every collider mask 0, so the contact stages are empty: integration with the gyroscopic step
  (spins from off-centre impulses, torques and forces at points), the speed cap, every 3D joint path (Fixed with and
  without the angular lock, Distance, Rope, Wheel, Spring, Mouse, the Revolute and Prismatic no-ops with damping),
  breaking, kinematic drivers, sleep, the solver settings, and 50 seeded scenes. `b3_contact.tsv` (M5 part 3) has the
  same format, with scenes whose colliders touch: every shape family on the ground under both broadphases, stacks and a
  pyramid, restitution and the combine rules, friction on slopes and flat ground, rolling resistance, sensors and
  layers, a kinematic paddle, sleep and wake, the position solver's settings, fast bodies, joints with contacts, and
  40 seeded scenes in a walled box.
- World steps (`world_step.tsv`, class S at class C, the 2D build only): the config, then the world's own state
  (`dumpcore::world`: the particle and emitter counters, the particles, the emitters with their spawn accumulator, read
  through `serde_json` since the field is crate-private, and the force fields), then the backend dump; outputs are the
  same three after `step()`, then the frame's events. `b3_world.tsv` (M5 part 4, the 3D build only) has the same
  format with the 3D dump. Rust's 3D world turns bodies about z only, so its scenes reach other orientations by
  spinning weightless dynamic bodies with an off-centre impulse before the first frame.
- `Spring::step` rows (`spring.tsv`) carry a note `[<regime> S=<n>]`: the regime the transition took
  and its **sensitivity**, the most the two outputs move, in ulps, when one exp, sin or cos result
  on the path moves by one ulp. `m_spring.rs` computes it from a transcription of `transition` and
  `step` that it checks bit for bit against the oracle on every row, so the class-C bound comes from
  the port-parity rule (`docs/development/port-parity.md` §2) rather than from the port's results.

## The corrected oracle (ADR 0011)

exp, sin, cos, hypot, pow and atan2 are correctly rounded in the port (ganita's `_cr` functions), and glibc 2.44 is not
(it misrounds about 0.1–0.6 % of their arguments). A class-C row's reference is therefore the **corrected oracle**: the
oracle's own operations with every exp, sin, cos, hypot, pow and atan2 result correctly rounded. Where glibc rounded every call correctly, that is
the golden row and nothing is written. Where it didn't, `tests/golden/<module>.cr.tsv` holds the corrected outputs
(kimiya's format, its ADR 0006):

```text
fn <TAB> inputs <TAB> corrected outputs <TAB> note
```

after five `#` header lines. The fn and inputs fields are the golden row's, byte for byte (the key). The note gives
the oracle's outputs, then each call glibc misrounded with both values. The harness compares such a row against the
corrected outputs only (accepted under ADR 11). A correction that matches no golden row fails its module.

In the three modules that step a 3D world the corrected oracle also turns the bodies by the exact rotation of a step,
where the oracle takes its first term ([ADR 0014](../../docs/adr/0014-exact-rotation-of-a-step.md)). A row that this
changes says `exact rotation (ADR 0014)` in its note and is accepted under ADR 14.

Where the port goes its own way on purpose ([ADR 0015](../../docs/adr/0015-contacts-by-whole-sides.md): 3D contacts by
whole sides, sleep by groups, who wakes whom, a ray from inside a box, EPA's inside-out faces), the corrected oracle has what
the same transcription gives with those rules. Such a row says `ADR 0015` in its note and is accepted under ADR 15.

`b3_frames.tsv` is a module that Rust has no part in. Its rows are scenes of `b3_contact` and `b3_step`, and two discs with
many corners, which run for 5, 12, 30 or 40 frames in that transcription: what one step leaves for the next, and who falls
asleep with whom, shows only there. `validate.py` writes the file and checks that it is current; the generator leaves it
alone.

`validate.py` builds the corrected oracle with MPFR 4.x (`mpfr_ref.py`, ctypes on `libmpfr.so.6`, no Python
package; copied from kimiya).

```sh
python3 -I scripts/oracle/validate.py .           # checks it is current
python3 -I scripts/oracle/validate.py . --write   # rewrites it
```

The generator doesn't own these files. Its `--check` treats a `<module>.cr.tsv` as part of its module (stale only if the
module has no emitter) and never lists it in `modules.txt`.

## `validate.py`

Standard-library Python, run with `-I`. It never calls the oracle:
- every file parses (header, row count, fields, classes, tokens), and `modules.txt` lists
  exactly the files present;
- `constants.tsv` equals the `pub const` literals in `rust-old/src`;
- every class-A and class-B `math` row is recomputed in Python in Rust's operation order (7,197
  rows at M0): sqrt, abs, floor, ceil, min/max (NaN-ignoring; the second operand when equal,
  as rustc 1.99.1 lowers them), clamp, is_nan, is_finite, to_radians, powi2, powi3;
- class-C rows are checked for consistency: `sin_cos` equals `sin` and `cos`, and hypot of a
  Pythagorean triple is exact;
- the M1a value rows (config verdicts, combine rules, `effective_static_friction`, `to_radians`,
  magnitudes, gravity) are recomputed;
- every `fmtf` string reads back to its bits, and serde_json's digits are Python's `repr`;
- every JSON document the oracle reads or writes is read by Python's `json`, and its floats equal
  the oracle's fields (any JSON value: serde reads structs from arrays and unit variants from
  strings too), or are past the largest double, which serde skips in an unknown field. `-0` is a float, as in serde_json;
- every `spring` row is recomputed: the constructors, `is_settled`, and `step` through a Python
  transcription. Python's `math` calls the same glibc `exp`, `sin` and `cos` as Rust's f64 methods,
  so the step rows match bit for bit;
- every `broadphase` row is recomputed: the tree's pairs by brute force on the fattened boxes, the hash's by an
  independent rasterisation, the automatic cell size;
- every `b2_narrow` row is recomputed by a Python transcription of the narrowphase on Python's libm (glibc, as the
  oracle's), bit for bit. The same transcription on MPFR's sin and cos writes `b2_narrow.cr.tsv`. Its folds are
  explicit loops, because Python 3.12's `sum()` of floats is compensated;
- every `b2_ray` row is recomputed by the same transcription extended with the ray tests, `world_aabb` and the overlap
  loop, on glibc's sin, cos and hypot (hypot through ctypes: CPython's `math.hypot` is its own implementation). On
  MPFR's it writes `b2_ray.cr.tsv`;
- every `b2_step` and `b2_contact` row is recomputed by a transcription of the sequential-impulse step on glibc's sin,
  cos and hypot. The transcription covers sub-steps, integration, the broadphase (brute force: both kinds return a
  superset of the overlapping pairs), the narrowphase and manifolds, warm starting, the contact, joint and position
  solvers, islands and sleep, and the contact tracker's events. The same on MPFR's writes the `.cr.tsv` files. It asserts
  every `b2_step` collider's mask is 0;
- every `world_step` row is recomputed: the backend frame as above, then the particles (spawns with the R3 spread and
  the cap, gravity, fields through pow, drag, damping, collisions, sub-emitters, removal) on glibc's sin, cos and pow
  (ctypes; MPFR's for the corrected oracle). Every `b3_world` row is recomputed the same way over the 3D frame below,
  with the 3D particle collisions (`particle_vs_collider_3d`: every non-sensor collider, no bounding-box pre-check);
- every `b2_state` script is replayed on a Python model of the arenas (Rust's free list and generations) and the
  state, rebuilding every result and dump token;
- every `b2_mass` body is recomputed: its own `shape_props` and `polygon_mass_props` in Rust's operation order,
  the floors, the parallel-axis sum and `refresh_inverse_mass`;
- every `b3_math` row is recomputed from glam's formulas in their operation order, the rotations on glibc's sin and
  cos (MPFR's for the corrected oracle);
- every `b3_narrow` row is recomputed by a Python transcription of the 3D narrowphase (GJK and EPA with Rust's `Vec`
  order semantics), bit for bit;
- every `b3_ray` row is recomputed by a transcription of `raycast_impl` and its ray tests on glibc's sin and cos;
  the same on MPFR's writes `b3_ray.cr.tsv`;
- every `b3_body` body is recomputed: `from_desc`, each collider's mass, inertia and centroid, the parallel-axis sum
  of `recompute_mass_properties`, the inverses and R·I⁻¹·Rᵀ;
- every `b3_step` and `b3_contact` row is recomputed by a transcription of the 3D sub-step (integration and the
  gyroscopic step, the joints' forces, rows, velocity and position passes and breaking, the broadphase by brute force
  as for `b2_contact`, the narrowphase transcription above, wake on contact, the shock-propagation order, the contact
  solver with friction and rolling resistance, the contact position pass, sleep, the tracker), bit for bit. It asserts
  every `b3_step` collider's mask is 0. That is Rust's step, its first-order rotation included. On MPFR's functions and
  with the exact rotation (ADR 0014) and contacts by whole sides (ADR 0015) the same writes `b3_step.cr.tsv`,
  `b3_contact.cr.tsv`, `b3_world.cr.tsv` and `b3_frames.tsv`;
- every `b3_state` script is replayed on a Python model of the 3D state (the arenas, the mass recompute, the joints'
  reference rotation, forces and impulses through R·I⁻¹·Rᵀ, the full body state read and written, ADR 0008 #4),
  rebuilding every result and dump token; the same on MPFR's writes `b3_state.cr.tsv`;
- `src/constants_private.cyr` holds every library `const` of the ported modules, each equal to Python's parse of
  the Rust literal;
- the corrected oracle is current (above).

A tampered row makes it exit 1.

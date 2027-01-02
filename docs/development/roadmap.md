# Roadmap

Planned work for impetus. Done work is recorded in the [CHANGELOG](../../CHANGELOG.md), and the current state in
[`state.md`](state.md). Version numbers are assigned when work is scheduled.

Two rules shape every item:
- **Ported code keeps parity.** A change to behavior that `rust-old/` defines diverges from the oracle, so it needs
  an ADR first.
- **New physics has no oracle.** It lands with reference tests (analytic cases, conservation, published results)
  rather than golden rows.

## Correctness and API

- [ ] **Validate shapes and materials at `add_collider`:** negative extents, non-finite values, empty hulls. It
  diverges from Rust 1.4.0, which accepts them, so it needs an ADR.
- [ ] **Typed accessors for record lists.** `collision_events`, `particles` and `force_fields` return a pointer and
  a count, so a consumer needs its own cast function to read a record (the migration guide shows it). An accessor
  per list, like `world.collision_event(i)`, would remove that.
- [ ] **A snapshot checksum that sees every sign bit.** A change of a word's top bit reaches only the checksum's top bit,
  so two such changes cancel: bytes whose 3.0 and 10.0 became −3.0 and −10.0 are read and restored. A change of any one
  word is caught. The repair is a new version of the binary format (ADR 0013), which must still read version 1.

## Bridges

The Rust crate's `bridge.rs` (17 functions; its 27 tests are deferred in the [ledger](rust-test-ledger.md)), ported
as `src/bridge.cyr` one partner at a time, each when a Cyrius consumer needs it. Parity comes from the Rust bridge
tests in `rust-old/`.

- [ ] **dravya:** impact force and contact area → stress at the collision point; deformation velocity → strain
  rate.
- [ ] **sharira:** joint torques and angular velocities → locomotion forces; body mass → inertia tensor; muscle
  torque, cylinder inertia, gait ground-reaction force, centre-of-mass gravity.
- [ ] **ushma:** friction coefficient and sliding velocity → heat generation rate; collision energy → temperature
  change.

## 3D completeness

What the 3D profile still lacks against 2D.

- [x] **3D islands and island sleep.** Done in 2.1.2 ([ADR 0015](../adr/0015-contacts-by-whole-sides.md)): who touches
  sleeps and wakes together, and neighbours wake on removal, as in 2D.
- [ ] **Cheaper 3D contacts.** A crate that is awake costs about twice what it did with one point (2.1.2).
- [ ] **3D revolute, prismatic and motors.** The 3D `add_joint` refuses them with `IM_ERR_UNSUPPORTED` (ADR 0008
  #5); implementing them lifts the refusal, in `add_joint` and in `restore`.
- [ ] **Consistent joint frames:** the prismatic and wheel axis in body A's frame in 3D, as in 2D.
- [ ] **3D overlap queries.** `overlap_sphere` and `overlap_aabb` return no colliders in 3D.
- [ ] **ConvexHull raycast (3D).** It needs hull faces; 3D hulls are point clouds (a 3D convex hull, hisab H6: hisab
  3.7.2 has only the 2D one).

## Collision completeness

Handle every geometry a game throws at you.

- [ ] **Conservative advancement CCD:** exact time of impact for fast convex pairs, alongside speculative contacts
  for bullet-through-paper cases. hisab 3.7.2 has `time_of_impact` and `swept_aabb`, and a step can call them without
  growing the heap (below, "hisab on the step path").
- [ ] **Compound shapes:** several colliders fused into one rigid shape for mass and inertia; faster than
  multi-collider bodies for complex objects.
- [ ] **Shape casting:** sweep a shape along a direction and return the first hit with its normal and time of
  impact; character controllers, projectile prediction.
- [ ] **Heightfield and trimesh contacts (2D and 3D).** Both are accepted as colliders and generate no contacts.
  Heightfields want a grid-cell narrowphase.
- [ ] **Convex decomposition:** convex hull sets from concave meshes at load time. The Rust hisab has
  `convex_decompose()`; the Cyrius one has no such function yet (3.7.2).
- [ ] **Point-in-shape queries:** an inside/outside test for every shape type; picking, spawn validation, triggers.

## Joints and constraints

Every mechanical connection a game or sim needs.

- [ ] **XPBD**, if a consumer asks. 2.0 refuses `IM_SOLVER_XPBD` (ADR 0008 #6). A port needs what Rust's XPBD
  lacked: prismatic, wheel and mouse joints, motors, limits and `break_force`; per-point contact projection;
  restitution from the pre-solve velocity.
- [ ] **Cone-twist joint:** a 3D ball-socket with angular limits; ragdoll shoulders and hips.
- [ ] **Weld joint:** a zero-DOF rigid connection; breakable structures, compound objects.
- [ ] **Gear joint:** couples two revolute joints at a ratio; gearboxes, clock mechanisms.
- [ ] **Pulley joint:** two anchors with a shared rope length; elevators, counterweights.
- [ ] **Slider-crank:** prismatic and revolute combined; engine pistons, linkages.
- [ ] **Joint soft limits:** spring-damper resistance at angular and linear limits instead of hard stops.

## Forces and environment

Rich environmental effects without leaving the physics engine.

- [ ] **Buoyancy volumes:** AABB regions with an upward force proportional to the submerged volume; water, lava,
  mud.
- [ ] **Conveyor surfaces:** surface velocity on static bodies; belts, moving floors, escalators.
- [ ] **Anisotropic friction:** direction-dependent friction; ice rinks, brushed surfaces, rails.
- [ ] **Vortex force fields:** rotational force with configurable falloff; tornadoes, whirlpools, fans.
- [ ] **Turbulence fields:** noise-driven force perturbation; wind gusts.
- [ ] **Particle-particle interaction:** N-body forces between particles; flocking, magnetic dust, swarms.

## Performance and scalability

Make 10k+ body scenes real-time, and close the gap to Rust 1.4.0. At 2.0.0 the median benchmark was 10× Rust's in 2D
and 13× in 3D, and a whole step 2.6–11× and 5.7–17×. 2.1.0 takes 0.57 of 2.0.0's time in 2D and 0.58 in 3D (geometric
means), and a whole step 0.67 and 0.77; Rust was not run again ([the record](../benchmarks-rust-v-cyrius.md)).

- [ ] **Speed work with the ecosystem.** Once kiran and soorat are in Cyrius, the benchmark record and the open
  compiler findings (port plan §8) are the input to compiler, ganita and hisab tuning. The widest one: a struct-value
  kernel costs 3.5× the same arithmetic on `f64` locals.
- [ ] **Incremental broadphase:** keep the AABB tree across frames and update only moved bodies. The rebuild
  was 4.73 ms of the 1,000-body tree step's 5.69 ms at 2.0.0.
- [ ] **hisab on the step path:** hisab's 3D math, GJK/EPA and `detect_islands` in place of impetus's own
  ([ADR 0012](../adr/0012-impetus-owned-3d-math-stopgap.md)), with `[deps.hisab]` back in production scope
  ([ADR 0007](../adr/0007-cyrius-port-hisab-first.md)). Nothing upstream blocks it: a step's hisab calls can allocate
  in the step arena (`hisab_alloc_scope`, hisab 3.4.2), and hisab 3.6.0's `glam_quatd_*` and `glam_mat3d_*` give glam's
  bits without allocating. What is left is the choice, one path at a time (ADR 0012's amendment): the value math can
  switch at the same bits, but every consumer then vendors hisab; GJK/EPA would change 3D contacts, since hisab's is
  another algorithm, and move their golden rows to class D.
- [ ] **GJK simplex caching:** keep each contact pair's simplex between frames to skip the GJK warm-up.
- [ ] **Contact cache compaction:** manifold points stored contiguously, for cache-friendly solver loops.
- [ ] **Parallel island solving:** independent islands on worker threads, with results merged in island order so
  stepping stays deterministic.
- [ ] **Multi-level spatial hash:** two or three cell sizes, so a large object in a small-cell grid needs no AABB
  tree.
- [ ] **Velocity Verlet integration:** a symplectic integrator with better energy conservation than semi-implicit
  Euler, chosen per world.

## Developer experience

Make impetus the obvious choice for anyone writing a game or sim in Cyrius.

- [ ] **Profiling spans:** sakshi spans on broadphase, narrowphase, solver, integration and sleep, behind a level.
  No module logs yet.
- [ ] **Debug stats API:** per-frame counters for broadphase pairs, narrowphase tests, solver iterations, active and
  sleeping bodies, and islands.
- [ ] **Debug wireframe data:** AABBs, contact points and normals, and joint anchors for an external renderer, with
  no rendering dependency.
- [ ] **Deterministic replay:** record each frame's forces and impulses, then replay them to the same bits; network
  sync, testing, bug reports. A replay can start from a snapshot, which restores exactly.
- [ ] **Migration guides** from other engines (rapier, nphysics): API mapping docs.
- [ ] **Cookbook examples:** platformer, top-down, billiards, ragdoll, stacking, breakable, vehicle, chain, in
  `docs/guides/`, where `scripts/doc_examples.py` runs their code.

## Upstream

Every issue impetus filed is closed, and what each one held back is done (the [CHANGELOG](../../CHANGELOG.md), 2.1.0)
or is an item above. What impetus could still use and has not filed:

- [ ] **hisab** (port plan §8): the rest of H2 (`normalize_or`, `any_orthogonal`, `any_orthonormal_pair`,
  `m3_from_diagonal`, `m3_sub`, `m3_neg`), contact points and a distance query from GJK (H3), segment–segment closest
  points (H4), inertia for capsules, cylinders and hulls (H5), the 3D convex hull (H6), a BVH self-pair query with refit
  (H7) and 2D ray tests (H8).
- [ ] **Derives for serde-shaped JSON.** A derive writes variant names, externally tagged payload enums and serde_json's
  float text since cyrius 6.7.23. `src/json.cyr` could move to it once a field can be an `Option` (written as `null`) and
  a reader can refuse a document that lacks a required field, which a derived one fills with 0.
- [ ] **bayan:** an unpaired surrogate escape (`"\ud800"`) in a field the reader skips refuses the document, where
  serde_json skips it (ADR 0010).
- [ ] **cyrius:** a public way to ask a `str_builder` for its allocator. `src/fmtf.cyr` reads the private `_sb_owner`, so
  that a builder made with `str_builder_new_a` grows where it was made.

## Retiring `rust-old/`

- [ ] Once the bridges are ported or dropped: archive the golden corpus and its generators, close the Rust-test
  ledger, and remove `rust-old/`, as tanmatra did.

## Out of scope (separate AGNOS libraries)

- Fluid simulation (SPH, Navier-Stokes) → fluidity
- Soft bodies and deformable meshes → a separate library
- Cloth and rope as mass-spring networks → a separate library
- Electromagnetism, optics, quantum → the science libraries

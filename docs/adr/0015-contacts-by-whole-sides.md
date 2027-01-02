# 0015 — 3D contacts by whole sides, sleep by groups, and a call that says where two touch

**Status**: Accepted
**Date**: 2027-01-02

## Context

Four issues were open against 2.1.1, two of them about the same cause:

- **A hull sinks** (joshua, 2027-01-01). A hull of a box's eight corners came to rest 3.2 cm deep in the floor, where
  the box lies 1 cm deep, and wandered off by half a metre.
- **A crate that was nudged rocks for ever** (tawami, 2026-12-31). It never fell asleep.
- **Nothing says where two bodies touch** (joshua, 2027-01-01). kiran reads the contact solver's own list.
- **A ray from inside a box** comes back with the normal of the side behind it (kiran, 2027-01-01).

Rust 1.4.0's 3D backend, which 2.1.1 follows to the bit, has one contact point for each pair of colliders. Nothing can
stand on one point: wherever it is, a body tips about it. So a crate or a hull is caught at one corner, tips, is caught
at another, and so on. Ten crates on each other fell, or were pressed 1.8 m into each other. 2D has had two points for a
side since ADRs 0001 and 0006, and everything else that follows here as well.

The rule for ported code is "matches what Rust did", and a divergence needs a decision. The maintainer asked for a
version that has these four behind it.

## Decision

**In 3D a pair of colliders touches in up to four points** (`src/b3_manifold.cyr`). Whether two shapes meet, in which
direction and how deep, is found as before. Then the sides that they turn to each other are found, and one clips the
other, as in 2D. What is left are the points, each with its own depth; of more than four those that span the most. Balls,
corners and edges that cross keep their one point, and its bits.

- **Near points count.** One up to 1 cm above the other side is a contact that is not there yet: it only keeps the body
  from coming down by more than that in the step. A body that lies flat has all its corners down then.
- **Balanced together.** The impulses at the points of a pair are found at once, in up to 16 rounds, so that a flat
  landing gives no spin.
- **Friction once for a side,** in its middle and with all its weight, and one against turning on the spot. Point by
  point it gave way too early.
- **Remembered.** Each step begins with the impulses of the one before (warm starting, as in 2D). Without this a tower
  needs many more rounds than the four that are the default.

**Who touches sleeps together** and wakes together, in 3D as in 2D (islands). One by one, a pile shook itself awake.

**Who rests on something wakes** when that is removed, or is put elsewhere with `set_body_state`, or moves as a kinematic
body. In 3D sleepers stayed in the air, and in 2D a lift went through them. **A sensor wakes nobody** and ties nobody
together, for it pushes nobody. The last three hold in 2D as well, and are all that changes there.

**`world.contact(a, b, &touch)`** says how two colliders touched in the last step: the normal from a to b, the middle of
their points, the depth and how many points there are. `contact_count()` and `contact_at(i, &touch)` go through all
pairs. It has every pair for which `collision_events` says Started, also one that has parted again in the same step.

**A ray from inside** gives the side where it goes out, for a box as for a ball and a capsule before.

**EPA's answer is checked.** For hulls that lie flush on each other Rust's search for the depth takes faces that are
inside out for the nearest. It returned wrong depths (52 of 16,340 recorded pairs, 0.06 for 0.33 and 0 for 0.92 among
them), and over two hulls that rest on each other, as they now can, it ran until the memory was gone. Such faces are skipped, a point that the polytope has
already ends the search there, and it has at most 512 faces. Where none of this happens the bits are Rust's.

**Snapshots.** What is remembered belongs to a world's state, so 3D snapshots have a version 2 with it, in both forms.
Those of version 1 (2.0.0 to 2.1.1) are still read. 2D stays at version 1. (ADR 0013's amendment.)

**The golden comparison.** `scripts/oracle/validate.py` transcribes both steps a second time, in Python. With Rust's rules
it reproduces all rows bit for bit, which it checks on every run. With these it writes the port's expected outputs into
the corrected oracle for the rows whose outputs change: 370, whose note says `ADR 0015`, 26 of them in 2D. The harness
compares at 0 ulp and counts a pass as *accepted (ADR 15)*. Those rows are single steps, and most of what is new shows
over several. So `tests/golden/b3_frames.tsv` has 85 scenes that run for 5 to 40 frames in the transcription, and the port
equals them at 0 ulp as well.

## What it does

| | 2.1.1 | 2.1.2 |
|---|---|---|
| a box and a hull at rest on a floor | 1 cm and 3.2 cm deep, the hull never asleep | both 1 cm deep, both asleep |
| a crate nudged with 0.001, 0.1 or 1 rad/s | rocks for ever | asleep within 2 s |
| ten crates on each other | fall, or are pressed into each other by 1.8 m | stand, and sleep |
| the push that a crate holds against (friction 0.5, so 0.75 of its weight) | 0.33 | 0.70; 0.75 from 8 velocity iterations |
| sliding for 2 s down a slope of 0.4 with friction 0.1 | | as fast as g·(sin − 0.1·cos)·2 says, within 1 mm/s |
| 100 crates in towers, a step | 13.1 million instructions | 29.7 million awake, 14.9 million left alone |
| 100 hulls in towers, a step | 42.0 million | 40.5 million |
| 100 balls, a step | 10.2 million | 11.3 million |

## Consequences

- **Positive**
  - The four issues are closed, and what a game builds out of crates stands.
  - A hull behaves like the box that it describes.
  - No consumer needs the solver's own lists any more.
- **Negative**
  - A 3D world in which two bodies touch leaves the course that 2.1.1 gave it. So does a world in which a lift, a
    removal or a sensor meets a sleeper, in 2D too. All other 2D worlds keep their bits.
  - A crate that is awake costs about twice as much.
  - A tower may lean: each crate may lie askew by what `position_slop` lets its corners sink in. Ten of them were 9 cm
    off at a height of 5.6 m.
  - 370 rows are gated against the transcription's outputs, not Rust's own.
- **Neutral**
  - `position_slop` is how deep things lie at rest, 1 cm by default. That is unchanged.
  - A side with more than 32 corners is taken with every second of them, or every fourth, and so on.

## Alternatives considered

- **One better point** (the middle of the side). A body still tips about it, only more slowly, and cannot resist a push
  above its foot.
- **Collecting points over several steps.** 2D did that and gave it up (ADR 0006): old points go stale, and the first
  step has one.
- **More damping, or a laxer limit for sleep.** It hides the rocking of one crate and does nothing for the sinking or for
  a tower.
- **Four points for boxes only.** Hulls were one of the two issues.
- **The call alone, the rest later.** It would have given the place of the one point, which was arbitrary for a side.
- **A setting for the old way.** The golden rows would gate a path that nobody runs.

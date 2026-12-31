# 0014 — Turn 3D bodies by the exact rotation of a step

**Status**: Accepted
**Date**: 2026-12-30

## Context

Rust 1.4.0's 3D step turns a body by the first term of its rotation: with h = ω·dt/2, the orientation q becomes
q + (h, 0)·q, made 1 long again. That turns by 2·atan|h| where ω stands for 2·|h|, so a body that turns steadily is
always behind, by |ω·dt|³/12 a step. Stepped 600 times at 1/60 s, in radians off its direction after 10 s:

| ω | first term (2.1.0, and Rust 1.4.0) | the exact rotation |
|---|---|---|
| 1 rad/s | 2.3·10⁻⁴ | 1.1·10⁻¹⁵ |
| 3 rad/s | 6.2·10⁻³ | 3.7·10⁻¹⁵ |
| 10 rad/s | 0.23 | 2.0·10⁻¹⁴ |
| 100 rad/s (95° a step) | 1.99 (it has lost track) | 8.7·10⁻¹⁴ |

A game that writes down how fast its wheel, door or planet turns gets another place than the one it can work out. The
2D step has no such error: its rotation is an angle, and θ + ω·dt is exact.

kiran's port asked for this (issue 2026-12-30, turn-by-the-exact-rotation). The rule for ported code is "matches what
Rust did", and a divergence needs a decision, because it changes every 3D simulation in which something turns.

## Decision

`ImRigidBody3d.integrate_positions` turns by the rotation that ω makes in dt: q becomes (h·sin|h|/|h|, cos|h|)·q, made
1 long again. ω is what it was, the angular velocity plus the split impulse's pseudo-velocity, held for the step.

- **It is written as cos|h|·q + (sin|h|/|h|)·((h, 0)·q)**, Rust's sum with two factors (`_im_b3_turn`). For a body that
  doesn't turn both are exactly 1, and the bits are Rust's and those of 2.1.0. That holds up to |h| of about 10⁻⁸.
- **Both factors** come from their series up to |h| = 2⁻⁵ (3.75 rad/s at 60 steps a second), four terms each, and above
  that from the correctly rounded sin and cos (ADR 0011). So the bits are the same on every target.
- **Scope:** the orientation of 3D bodies, dynamic and kinematic. The velocity steps (forces, the gyroscopic term) stay
  Rust's. 2D doesn't change.

**The golden comparison.** `scripts/oracle/validate.py` transcribes the 3D step. With Rust's sum it reproduces all 973
rows of `b3_step`, `b3_contact` and `b3_world` bit for bit, which it checks on every run. With the exact rotation it
writes the port's expected outputs into the corrected oracle, `tests/golden/b3_*.cr.tsv`, for the rows whose outputs
change: 627, whose note says `exact rotation (ADR 0014)`. The harness compares the port against them at 0 ulp and counts
a pass as *accepted (ADR 14)*. The other 346 rows, in which nothing turns, are compared with Rust's own outputs as before.

## Consequences

- **Positive**
  - A steady turn is exact but for roundings, at any speed and any step. `tests/b3_types.tcyr` holds it to 10⁻¹³ rad
    after 10 s at 1 and 10 rad/s.
  - Nothing is lost of the comparison: every row is still gated at 0 ulp, on all three targets.
- **Negative**
  - A 3D world in which something turns leaves the course that 2.1.0 and Rust 1.4.0 gave it, from the first step on. A
    snapshot restores as before; what follows from it is 2.1.1's.
  - 627 rows are gated against the transcription's outputs, not Rust's own. The transcription is Rust's on every row
    but for the two factors.
  - The corrected oracle grows by 11.7 MB.
  - A body that turns faster than 3.75 rad/s costs a sine and a cosine a sub-step.
- **Neutral**
  - A dynamic body's speed still goes through its own frame and back in each step (the gyroscopic term), whose roundings
    leave a ball 7·10⁻¹² rad off after 10 s at 10 rad/s.

## Alternatives considered

- **Keep the first term.** It is Rust's, but the error is in the method, not in the last digits, and the accuracy of a
  step is what the port is for beyond parity (as with glibc's roundings, ADR 0011).
- **A second-order term** (q + (h, 0)·q − |h|²/2·q): half the error, the other way (0.12 rad after 10 s at 10 rad/s),
  for about the cost of the series, which has none.
- **Sine and cosine for every body.** The series gives them as exactly for the slow turns that most bodies make, without
  the call.
- **A switch in the library that turns Rust's sum on for the golden rows.** The rows would then gate a path that nobody
  runs, and the bundle would carry a hidden setting.
- **A setting in `ImWorldConfig`.** It would change the config's binary and JSON forms, to keep an error.

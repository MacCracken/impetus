# Turn bodies by the exact rotation of a step

**Status:** repaired in impetus 2.1.1 (2026-12-31), as described, by
[ADR 0014](../../adr/0014-exact-rotation-of-a-step.md). The error was 2.3·10⁻⁴ rad after 10 s at 1 rad/s and grew with
the cube of the speed, to 0.23 rad at 10 rad/s. It is below 10⁻¹³ rad now for a kinematic body, and 7·10⁻¹² for a ball at
10 rad/s, from the roundings of its speed. Bodies that don't turn give the bits of 2.1.0.
**Placement:** unpinned. It changes results, so it is a decision.
**Discovered:** 2026-12-28, planning kiran's port (its probes on 3D bodies).
**Severity:** Low.
**Affects:** impetus 2.1.0, bodies in 3D.
**Needed by:** nobody.

## Summary

A step turns a body by adding a small quaternion, `q + dt/2 · ω · q`, and then making it 1 long. That is the first term of the rotation that ω stands for. A body that turns steadily is off by up to 1e-4 in its direction after 10 s at 60 steps a second.

## What would do

The rotation itself: with a = |ω| dt, the quaternion (cos(a/2), sin(a/2) · ω/|ω|) times q, and for a small a the series of sin(a/2)/a. It costs one sine and one cosine for each body that turns, and is exact for a steady turn.

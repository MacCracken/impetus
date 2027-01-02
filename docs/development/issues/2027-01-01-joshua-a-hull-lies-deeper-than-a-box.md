# A convex hull sinks three times as deep into the floor as the same box (3D)

**Status:** repaired in impetus 2.1.2 (2027-01-02), [ADR 0015](../../adr/0015-contacts-by-whole-sides.md). The hull was
caught at one corner at a time. Now both lie at 0.29000 m after 4 and after 20 s, and turned by 0.5 rad at first both at
0.29498 m. All four sleep. (Rust 1.4.0 did the same as 2.1.1: its recorded steps are 2.1.1's to the bit.)

**From**: joshua, planning its port to Cyrius (its probe P4, `scripts/probes/p4_contacts.cyr` there)
**Version**: 2.1.1, `dist/impetus-3d.cyr`, cyrius 6.7.24. The same on x86_64, aarch64 and Windows
**Kind**: behaviour. Nothing crashes, and nobody is held up

## What happens

A body of 1 × 0.6 × 0.8 m falls from 2 m onto a static box, with the default config, material and mass and 60 steps a second. Once its collider is a box, and once a hull of the same eight corners.

| Collider | Middle after 4 s | after 20 s | so it lies in the floor |
|---|---|---|---|
| box | 0.29000 m | 0.29000 m | 10 mm, which is `position_slop` |
| hull of the same corners | 0.26923 m | 0.26798 m | **32 mm** |
| box, turned by 0.5 rad about x at first | 0.29427 m | 0.29473 m | |
| hull, turned the same way | 0.26927 m | 0.26811 m | |

0.3 m would be exact. The hull is still sinking a little between the two times.

Why was not looked into. Whether the Rust crate 1.4.0 does the same is not known either.

## Why it matters

What is made of hulls, such as a rock or a crate from a model, stands visibly in the ground beside a box that doesn't.

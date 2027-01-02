# A body that doesn't turn gets other last bits of its orientation in every step (3D)

**Status:** OPEN
**From**: joshua, while it was putting its bodies on impetus (its phase 7.1)
**Version**: 2.1.2, `dist/impetus-3d.cyr`, cyrius 6.7.24, x86_64
**Kind**: a small thing. Nothing is wrong by more than the last bits, and nobody is held up

## What happens

`integrate_positions` makes the orientation 1 long again in each step, also when the body has no spin at all. For some orientations the rounding of that never settles. Of 2,000 boxes that were turned at random and
then fell for 20 steps without touching anything and without a spin:

- 1,300 kept their bits,
- 399 got other ones once,
- 301 got other ones more than once, some of them in each of the 20 steps.

Bodies with `fixed_rotation` keep theirs, for the whole part is skipped.

## Why it matters

Who wants to know whether a body has turned can't compare its orientation with the one before. joshua gives an entity three angles, which a game has set to, say, 0.5 exactly, and wants to leave them alone for as long as
the body isn't turned. And a thing that lies still is a little different in each snapshot.

## What would help

To leave the orientation alone when the spin and the pseudo-spin are exactly 0. (ADR 0014 has that for the turn itself: "for a body that doesn't turn both are exactly 1". It is the renormalization behind it.)

## What joshua does meanwhile

It takes a body as not turned while each of the four numbers is within 2⁻⁵⁰ of what it was when joshua last looked, as its Rust version did with 10⁻¹² rad.

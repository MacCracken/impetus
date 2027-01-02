# There is no call that says where two bodies touch (3D)

**Status:** done in impetus 2.1.2 (2027-01-02), [ADR 0015](../../adr/0015-contacts-by-whole-sides.md):
`world.contact(a, b, &touch)` for the two colliders of an event, and `contact_count()` with `contact_at(i, &touch)` for
all pairs, in 2D and 3D. There is one `ImTouch` for a pair, with the middle of its points and how many they are. A pair that
began to touch is always in it, also when it parted again in the same step. Since 2.1.2 `ct_contacts` has several entries
for a pair.

**From**: joshua, planning its port to Cyrius (its probe P4, `docs/development/probes.md`)
**Version**: 2.1.1, `dist/impetus-3d.cyr`, cyrius 6.7.24
**Kind**: a request. Nothing is wrong, and nobody is held up

## What is missing

`collision_events()` says which two colliders begin to touch, and not where or in which direction. impetus knows both: in the step in which a collision begins, its list `backend.ct_contacts`
has the pair with a `point` and a `normal`. But that list is internal. Whoever needs it reads it through `_im_b3_as_contact`, as kiran does in `src/motion_3d.cyr` (`_kiran_im_contact`), and joshua
would have to.

Seven shapes that fall onto a floor were looked at (ball, box, capsule and hull, three of them turned as well). Each has exactly one contact in that step, its normal is straight, its
point is below the body, and all of it is the same on x86_64, aarch64 and Windows. So what is there is good to use.

## The ask

A public call for the contacts of the last step, for example `contact_count()` and `contact(i, out: *ImContactData)`, or one that takes the two colliders of an event. And a word in the
documents on what it holds: that a pair that has just stopped is no longer in it, and whether there can be several for one pair.

## What joshua does meanwhile

It reads the list as kiran does, in one place that is marked as a stand-in.

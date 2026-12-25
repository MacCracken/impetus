# 0010 — Serde-compatible JSON codecs on bayan, with a shortest-digit float printer

**Status**: Accepted
**Date**: 2026-11-09

## Context

Every public Rust type derives serde's `Serialize` / `Deserialize`, and the crate's tests round-trip
them through `serde_json` (the bitcode snapshot is separate: port plan M6). The first version of the
port plan, copying tanmatra and kimiya, said serde was "not carried over". That was wrong. The Cyrius
stdlib has:
- `#derive(Serialize/Deserialize)` (JSON through bayan);
- bayan's parsers (JSON, TOML, YAML, CSV);
- `lib/protobuf.cyr`.

The derive writes a different document from serde's, in three places:
- **Enums:** the Cyrius member name (`"IM_COMBINE_AVERAGE"`) where serde writes the Rust variant
  (`"Average"`).
- **`Option<T>`:** a flag plus a value where serde writes `null` or the value.
- **Payload enums** (`ColliderShape`, `JointType`): serde writes them externally tagged
  (`{"Ball":{"radius":0.5}}`), which the derive can't produce from a kind-plus-fields struct.

Its scanner decoder (`T_from_json_str`) also has two open defects on malformed input: it reads past
the terminating NUL, and it loops forever on a stray `}` in a `Vec<struct>`.

serde_json 1.0.154 prints an f64 with zmij (Schubfach): the shortest digits that round-trip, closest
to the exact value. Exponents from −5 to 15 print positionally, with `.0` on an integer; others print
as `d.ddde±x`. Non-finite values print as `null`. Rust's `Display`, which `Quantity` uses, prints the
same digits, always positionally. The stdlib has no such printer (port plan §8, S2). bayan's is
"shortest or near-shortest" and formats differently.

## Decision

The port reads and writes **the same JSON documents as the Rust crate's serde_json**, by hand-written
codecs:
- **Writers** on `str_builder`.
- **Readers** on `bayan_json_parse`'s tree, not the derive scanner, so malformed and untrusted input
  can't reach its open defects.
- **Serde's semantics:**
  - required fields, `#[serde(default)]` fields, and `Option` fields that may be absent;
  - unknown fields ignored, duplicate fields refused;
  - an integer accepted for an f64, a fraction refused for a `u32`;
  - `null` refused for an f64.

  A malformed document is `Err(IM_ERR_DESERIALIZE)`.
- **Floats** go through a ported shortest-digit algorithm (Burger & Dybvig's free-format algorithm on
  a small bignum, `src/fmtf.cyr`), formatted by zmij's rules for JSON and by Rust's rules for
  `Display`. It closes S2's 280 pending `Quantity::fmt` rows as well.

**Parity:**
- every serde_json document the oracle writes decodes to the oracle's values bit for bit (class A);
- the port's document for every golden value is serde_json's text, byte for byte (class A);
- `f64::fmt_display` and serde_json's f64 text are golden rows of their own.

## Consequences

- **Positive**
  - A Cyrius consumer reads the configs, scenes and descriptors a Rust consumer saved.
  - The serde round-trip tests port, rather than being dropped.
  - Display parity is reached too.
- **Negative**
  - impetus owns codecs and a float printer that the stdlib should provide.
  - Gaps to file upstream: S2 (the shortest printer), and derive variant renaming, `Option` as
    `null`, and externally tagged payload enums, so the codecs can move to the derive later.
- **Neutral**
  - The M6 snapshot is a separate decision; `lib/protobuf.cyr` is the candidate.

## Findings while implementing (2026-11-09)

- **The two Rust printers break exact ties differently**: core rounds up, zmij to the even digit (2^-25).
  `_im_shortest` takes the rule as a parameter; 300 ties are golden rows (`port-parity.md` §6).
- **serde_json's default float parse is best-effort** (1 ulp off on some long decimals), so the oracle
  uses its `float_roundtrip` feature, which matches the port's correctly rounded parse. Writing is the same
  in both modes.

### M1b part 2 (2026-11-09): serde_json probed for the descriptor types

- **A struct also reads from an array.** serde_json hands a derived struct a sequence when the
  document has `[` where `{` was expected, so `[0.016,[0,-9.81,0],4,1,true,0]` is a `WorldConfig`.
  Fields go by position. Trailing `#[serde(default)]` fields may be left off; an `Option` field without
  a default (`Force::point`, `JointType::Revolute::limits`) may not; extra elements are refused. The
  readers take both forms (`_im_jr_form` / `_im_jr_at`), the part-1 types included.
- **A unit variant also reads as a one-key object with a null value** (`{"Average":null}`,
  `{"Fixed":null}`), and a struct variant's payload in either struct form (`{"Ball":[0.5]}`).
- **Handles are u64.** serde_json writes and reads `BodyHandle(18446744073709551615)`. The writers
  print the word unsigned.
- **Two bayan policies are stricter than serde_json**, so a few documents serde_json reads, the port
  refuses. The golden rows are *pending* until the gaps close (port plan §8):
  - **S3:** an integer above `i64::MAX` is a parse error. That covers a handle at generation ≥ 2^31,
    which serde_json writes, `step` ≥ 2^63, and an integer beyond u64 that serde_json reads as an
    f64 (`1e20` written `100000000000000000000`).
  - **S4:** any duplicate key refuses the document, including one serde ignores: a repeated unknown
    field, or a duplicate inside an ignored value. A duplicate known field is refused by both.

  Both are filed in bayan's queue (2026-11-09). S4 is a request for an opt-in, not a defect: bayan's
  refusal is a deliberate security choice (1.11.1). If bayan declines it, impetus can accept the
  stricter behaviour by ADR instead of waiting.
- **The writers can abort on out-of-memory.** They use `str_builder`'s back-compat calls, which exit
  the process when a grow fails (the `_a` variants return -1). A malformed document never reaches
  that path; only a failed allocation does. Moving the writers to the `_a` calls, with an error
  return, is open (port plan §8).

## Alternatives considered

- **`#derive` now, file the gaps**: less code today, but no Rust-written document would load until
  the derive grows the three features. Rejected by the maintainer (2026-11-09).
- **bayan's f64 printer for the text**: round-trips, but isn't always shortest and formats
  differently, so the text wouldn't match serde_json's.
- **A Ryu or Schubfach port**: exact and fast, but needs 128-bit power-of-ten tables. The bignum
  algorithm is shorter, needs no tables, and printing isn't on the step path. A golden sweep against
  both Rust printers proves the digits.

## Amendment — 2.1.0 (2026-12-24): S2, S3 and S4 close, and the writers don't abort

**Context.** cyrius 6.7.24 answers what this ADR filed: `lib/float_text.cyr` prints an f64's shortest digits (S2), and
bayan 1.11.7 reads integers up to u64::MAX and keeps repeated keys when asked (S3, S4).

**Decision.** The 6 pending rows pass, and 35 more pin the edges.
- **The float text is the stdlib's.** `src/fmtf.cyr` calls `fmt_float_display_a` and `fmt_float_serde_a`; the
  Burger & Dybvig printer and its bignum are gone. All 37,576 golden texts are unchanged.
- **A handle and `step` read up to 18446744073709551615,** as serde reads a u64, and an f64 field takes an integer past
  64 bits.
- **Repeated keys follow serde.** The parse keeps them, and a reader refuses a repeat of a field it reads, nested structs
  and the snapshot's included; repeats of an unknown field, or inside one, are ignored. `tests/json_text.tcyr` repeats
  every member of each document that serde_json wrote into the golden rows and that reads back.
- **Some documents that 2.0.0 read are refused, or read to another value,** since bayan 1.11.2 reads numbers and strings by
  serde_json's rules:
  - a number past the largest double (`1e400`) in a field refuses the document, where it was read as an infinity; in an
    unknown field it is skipped, as before;
  - `-0` is −0.0 in an f64 field, where it was 0.0, and refuses the document in an integer field, where it was 0;
  - a raw control character in a string refuses the document, wherever the string stands, and so do bytes that are not
    UTF-8 (which a Rust `&str` can't hold). 2.0.0 took both.
- **The writers return 0, or −1** when the builder can't grow, through `str_builder`'s `_a` calls on the builder's own
  allocator. `ImWorldSnapshot.to_json` returns `Err(IM_ERR_SERIALIZE)`. Nothing in the library ends the process.
- **The decode memory is the reader's own:** freelist chunks that the next decode reuses. It was a block of the global
  heap, which a caller's `alloc_reset` handed out again under the parsed tree.

**What still differs.** bayan parses an ignored field too, so a document serde_json reads is refused when such a field
nests past 128 levels or holds half of a surrogate pair (`"\ud800"`). `tests/json_text.tcyr` pins both.

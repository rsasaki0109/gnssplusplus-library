# Interfaces

See [received-event RTK/IMU](online_rtk_imu.md) for the sequential native API
and stdin executable, including input availability and timestamp contracts.

See [runtime FIX recovery](fix_recovery_guard.md) for optional residual
containment, clean-candidate recovery and the off/on evaluation contract.

[Python satellite observation analysis](python_observation_analysis.md) provides
code residual, SNR and carrier-continuity diagnostics from the public bindings.

## CLI

The primary interface is the `gnss` dispatcher plus native command binaries.

Examples:

- `gnss doctor`
- `gnss ros2-doctor`
- `gnss ros2-bag-doctor`
- `gnss field-report`
- `gnss robotics-smoke`
- `gnss spp`
- `gnss solve` (`--pos-uncertainty` appends per-epoch sigma columns, see below)
- `gnss uncertainty-eval` (truth-based honesty check of those sigma columns)
- `gnss antenna-pointing` (steers a simulated vehicle antenna at a satellite with that attitude and scores the pointing error, see below)
- `gnss attitude-eval` (roll/pitch/heading from `gnss fuse --attitude-csv` against a reference, see below)
- `gnss ppp` (`--nav`, `--sp3`, `--clk`, `--ionex`, `--dcb`, `--ssr`, `--ssr-rtcm`)
- `gnss clas-ppp`
- `gnss qzss-l6-info` (`--compact-flush-policy <lag-tolerant-union|orbit-or-clock-only|orbit-and-clock-only>`, `--compact-atmos-merge-policy <stec-coeff-carry|no-carry|network-locked-stec-coeff-carry>`, `--compact-atmos-subtype-merge-policy <union|gridded-priority|combined-priority>`, `--compact-phase-bias-merge-policy <latest-union|message-reset|selected-mask-prune>`, `--compact-phase-bias-source-policy <arrival-order|subtype5-priority|subtype6-priority>`, `--compact-code-bias-composition-policy <direct-values|base-plus-network|base-only-if-present>`, `--compact-code-bias-bank-policy <pending-epoch|same-30s-bank|close-30s-bank|latest-preceding-bank|delayed-15s-bank>`, `--compact-phase-bias-composition-policy <direct-values|base-plus-network|base-only-if-present>`, `--compact-phase-bias-bank-policy <pending-epoch|same-30s-bank|close-30s-bank|latest-preceding-bank>`, `--compact-bias-row-materialization <overlap-only|selected-satellite-base-extend|all-base-satellite-extend>`, `--compact-row-construction-policy <independent|coupled-code-phase|row-first-value-second|network-row-driven>`)
- `gnss fetch-products`
- `gnss ppp-products-signoff`
- `gnss ionex-info`
- `gnss dcb-info`
- `gnss visibility`
- `gnss visibility-plot`
- `gnss moving-base-plot`
- `gnss moving-base-signoff`
- `gnss moving-base-prepare`
- `gnss scorpion-moving-base-signoff`
- `gnss stream`
- `gnss convert`
- `gnss live`
- `gnss realtime-stress` (recorded-data real-time stress harness, see [Real-time stress](realtime_stress.md))
- `gnss rtcm-encode`
- `gnss station` (`check|start|status|stop|restart`, with a station TOML)
- `gnss rcv`
- `gnss web`

For longer workflows, `gnss web`, `gnss live-signoff`,
`gnss moving-base-signoff`, `gnss scorpion-moving-base-signoff`,
`gnss ppc-rtk-signoff`, `gnss ppc-coverage-matrix`, and
`gnss ppp-products-signoff`
also accept `--config-toml <file>`. Templates are indexed in
`configs/README.md` and grouped by purpose.

For CLAS-oriented PPP experiments, `gnss ppp` also exposes the boundary and
selector knobs used by the experiment lane:

- `--clas-epoch-policy <strict-osr|hybrid-standard-ppp>`
- `--clas-osr-application <full-osr|orbit-clock-bias|orbit-clock-only>`
- `--clas-phase-continuity <full-repair|sis-continuity-only|repair-only|raw-phase-bias|no-phase-bias>`
- `--clas-phase-bias-values <full|phase-bias-only|compensation-only>`
- `--clas-phase-bias-reference-time <phase-bias-reference|clock-reference|observation-epoch>`
- `--clas-ssr-timing <lag-tolerant|clock-bound-phase-bias|clock-bound-atmos-and-phase-bias>`
- `--clas-expanded-values <full-composed|residual-only|polynomial-only>`
- `--clas-subtype12-values <full|planar|offset-only>`
- `--clas-residual-sampling <indexed-or-mean|indexed-only|mean-only>`
- `--clas-atmos-selection <grid-first|grid-guarded|balanced|freshness-first>`
- `--clas-atmos-stale-after-seconds <seconds>`

### Multi-constellation RTCM epoch assembly (`--no-rtcm-epoch-assembly`)

A receiver sends one MSM message per constellation with the same time tag and
sets the RTCM "multiple message" bit (legacy 1003/1004: synchronous GNSS flag)
on every message of the epoch except the last. `gnss live` (rover and base RTCM),
`gnss replay` (base RTCM) and `gnss convert` (RTCM to RINEX) merge those parts
into one epoch with one shared implementation
(`io::ObservationEpochAssembler`, fed by `RTCMStreamDecoder::Event::
observation_more_follows` or `RTCMProcessor::lastObservationMoreFollows()`):

- a part whose time differs from the pending epoch by more than 1 ms emits the
  pending epoch first (a lost last message cannot merge two epochs);
- otherwise it is merged; a (satellite, signal) already present is kept once;
- bit 0 emits the epoch immediately, so no latency is added;
- the pending epoch is flushed at end of stream.

A stream whose messages all carry bit 0 (every GPS-only stream) is unchanged.
It is on by default; `--no-rtcm-epoch-assembly` (in all three tools) restores
one epoch per observation message. `gnss rtcm-encode` sets the bit on every
observation message of an epoch except the last one emitted
(`RTCMProcessor::encodeObservations(..., more_follows)` defaults to `false`).
`gnss stream` only prints one diagnostic line per message and does not build
epochs, so it is not affected.

Parts can only be merged if their full GPST agrees, so `RTCMStreamDecoder`
keeps one GPST reference (`setReferenceTime`, `referenceTime`):

- non-GLONASS MSM messages carry only a time of week; the decoder gives such a
  part (week 0, or BeiDou's week-1 wrap) the week nearest to the reference, and
  the reference follows every resolved observation time (so a week rollover is
  followed);
- while a reference exists it is passed to the processor before every message,
  so GLONASS MSM epochs and 1020 ephemerides are dated from the stream and not
  from the host clock;
- the reference is seeded explicitly, otherwise from the toe of the first
  decoded GPS/Galileo/BeiDou/QZSS ephemeris. A time derived from the host clock
  (GLONASS MSM or 1020 decoded without a reference) never seeds or advances it;
- without a reference TOW-only parts stay week 0 and GLONASS uses the host
  clock, as before.

`gnss live` seeds both RTCM decoders from `--nav-rinex` (latest GPS toe); when
one decoder obtains a reference from stream ephemerides and the other has none
(a rover stream normally carries none) the other is seeded with it, and a
week-0 epoch from a UBX rover is given the week nearest to the newest decoder
reference. Without `--nav-rinex` and without any ephemeris in either stream the
head of the stream is not resolved (week 0, host-clock GLONASS).
`gnss convert` keeps its own `--gps-week` resolution. `gnss replay --base-rtcm`
decodes the base with the same `RTCMStreamDecoder` (and the same assembler): it
is seeded from `--nav-rinex` (latest GPS toe) when given, otherwise from the
first in-stream GPS/Galileo/BeiDou/QZSS ephemeris, so the base epochs get the
same GPST week as a rover RINEX and the result does not depend on the host
clock. Base epochs decoded before an in-stream seed existed (no `--nav-rinex`,
no early ephemeris) are resolved against that first reference after the pass.
Only a stream with neither a `--nav-rinex` nor any such ephemeris stays in
week 0 and cannot be aligned to a rover RINEX.

### RTCM ephemeris messages (`gnss rtcm-encode --eph-systems`)

`RTCMProcessor` decodes and encodes broadcast ephemeris messages for five
constellations:

| message | constellation | notes |
|---|---|---|
| 1019 | GPS | |
| 1020 | GLONASS | time tag resolved against the stream reference, not the host clock |
| 1042 | BeiDou | layout and scaling as RTKLIB 2.4.3 b34 `decode_type1042` |
| 1044 | QZSS | as `decode_type1044` |
| 1045 / 1046 | Galileo F/NAV / I/NAV | as `decode_type1045/1046` |

The decoded `Ephemeris` is the record the RINEX navigation reader produces for
the same broadcast:

- BeiDou: `toe` and `toc` are GPST (BDT week + 1356, + 14 s); `week` is the BDT
  week and `toes` the raw BDT toe seconds, which the satellite-position code
  uses. `tgd` is TGD1 (B1/B3), `tgd_secondary` is TGD2 (B2/B3), `iode` is AODE
  and `iodc` is AODC. GEO satellites (PRN 1 to 5 and 59 to 63) need nothing
  extra: the position code selects the GEO orbit model from the PRN.
- QZSS: the library stores PRNs as printed in RINEX (J01 is 1), and the 4-bit
  satellite field of 1044 is that number. The 10-bit week is resolved like
  1019: against the stream reference when one exists.
- Galileo: 1045 sets `data_source_code` to the F/NAV word (258) and 1046 to the
  I/NAV word (513), as before.
- In all three, `toc` is placed in the week nearest `toe`.

`isEphemerisMessage()` is true for all six types, so `RTCMStreamDecoder`
(`gnss live`, `gnss replay --base-rtcm`), `gnss convert --nav-out` and
`gnss stream --decode-navigation` decode them. Before this, 1045/1046 were decoded
only by `mergeRTCMEphemerides` (used by `gnss ppp --ssr-rtcm`), which is
unchanged and still merges GPS 1019 and Galileo 1045/1046 only. A decoded
GPS, Galileo, BeiDou or QZSS ephemeris can seed the stream reference (see
above).

`RTCMProcessor::encodeEphemeris` writes the same six messages. The Galileo
message follows the record's `navigation_message_type`, else its RINEX
data-source word; a record whose type cannot be determined is not encoded. A
value that does not fit its field (for example a BeiDou `af0` beyond 24 bits)
gives an invalid message, as for 1019. Not carried: the L2 code and fit
interval bits of 1044, and the Galileo reserved bits.

`gnss rtcm-encode --eph-systems <G,R,E,J,C>` selects the constellations that get
ephemeris messages: G 1019, R 1020, E 1045/1046, J 1044, C 1042. The default
is `G,R`, which gives the same bytes as before the option existed. Only
systems that are also in `--systems` are broadcast, because a consumer infers
the week from the first ephemeris it sees. Round-robin (`--eph-interval`) and
the initial burst (`--no-eph-burst`) cover the added systems. `gnss
realtime-stress prepare --eph-systems` passes the list to the base encode
only; without it the command line is unchanged.

Verification on the navigation file of the UrbanNav Tokyo runs (DLR BCEmerge `base.nav`): every Galileo (4645),
BeiDou (696) and QZSS (95, J01, J02, J03, J07) record was encoded, decoded and compared with the library's own
satellite position and clock function at nine times from toe - 2 h to toe + 2 h. All 5436 were encoded, and the worst
difference was 0.053 mm in position and 5e-16 s in clock. The same records, decoded by RTKLIB 2.4.3 b34 `rtcm3.c` and
re-read from its RINEX output (0.63 mm and 5e-15 s at worst), and encoded by RTKLIB `gen_rtcm3` and decoded by the
library (the same 0.053 mm), agreed within the tolerance of 0.01 m and 1e-11 s. 693 of the 696 BeiDou 1042 frames are
bit-identical to RTKLIB's. RTKLIB differs from the encoder in the Galileo SISA index (it truncates where the encoder
takes the nearest index), and in the 1044 L2 code and fit interval bits. No 1044 stream from a real receiver or caster
was available: the real QZSS records are covered by those round trips and by the bit-level comparison with RTKLIB, not
by a live broadcast.

Ephemerides in the stream are not a drop-in for `--nav-rinex` when the file has an `IONOSPHERIC CORR` header (the PPC
navigation files do): `gnss live --nav-rinex` reads those parameters and applies a Klobuchar model in its SPP seed, and a
stream carries none, so without a navigation RINEX `nav.ionosphere_model.valid` stays false and no model is applied.
With a file that has no such header (the UrbanNav BCEmerge file) the two give the same status on 99.4 to 100 % of the
epochs and the same position to the print precision at p50
([measured](realtime_stress.md#ephemerides-in-the-base-stream-eph-systems)).

### Broadcast ephemerides from a u-blox rover (`--ubx-nav`, `--nav-rinex-out`)

A u-blox receiver logs the navigation subframes of the satellites it tracks
(`UBX-RXM-SFRBX`). `UBXNavDecoder` (`ubx_nav_decode.hpp`) turns them into
`Ephemeris` records and the GPS Klobuchar set, so a u-blox-only stream no
longer needs a navigation RINEX or an RTCM base that sends ephemerides.

| System | Signal (`sigId`) | Message | Record complete on | Checks |
|---|---|---|---|---|
| GPS, QZSS | L1 C/A (0) | LNAV subframes 1 to 3 | subframe 3 | IODE of subframes 2 and 3 equals the low byte of IODC |
| GPS | L1 C/A (0) | subframe 4, page 18 (SV id 56) | Klobuchar alpha/beta, no ephemeris | none |
| Galileo | E1-B (1; 0 before protocol 27) | I/NAV word types 1 to 5 | word type 5 | CRC-24Q of every page pair, one IODnav in word types 1 to 4, word type 4 names the satellite |
| BeiDou MEO/IGSO | B1I, B2I, B3I D1 (0, 2, 4) | D1 subframes 1 to 3 | subframe 3 | consecutive subframe times, `toc == toe` |
| BeiDou GEO | B1I, B2I, B3I D2 (1, 3, 10; or `sigId` 0 on PRN 1 to 5, 59 to 63) | D2 subframe 1, pages 1 to 10 | page 10 | consecutive page times, `toc == toe` |
| GLONASS | L1OF, L2OF (0, 2) | strings 1 to 4 | string 4 | Hamming code of every string, string 4 names the slot |

Not decoded: GPS and QZSS CNAV (L2C, L5), QZSS L1S, Galileo F/NAV (E5a) and
E5b-I I/NAV, BeiDou B-CNAV (B1C, B2a), NavIC, SBAS. They are counted as skipped.

The layouts, scale factors, completion triggers and consistency checks follow
RTKLIB 2.4.3 b34 (`rcv/ublox.c`, `rcvraw.c`). GPS and BeiDou words are not
parity-checked, as in RTKLIB: the receiver forwards only subframes that passed
its own parity check. Signals of one message layout share a buffer, because a
receiver forwards only some of the strings or subframes of each signal (BeiDou
D1 on B1I and B2I, GLONASS L1OF and L2OF). Records are emitted in the form the
RINEX navigation reader produces for the same broadcast; Galileo records carry
the data-source word of RTCM 1046 (513: I/NAV E1-B, clock referenced to E5b/E1).

**Time reference.** The 10-bit GPS and QZSS week and the GLONASS day need the
receiver time, which is the newest `UBX-RXM-RAWX` epoch of the same stream.
Without one those records are dropped (`no_time_reference`); Galileo and BeiDou
carry full weeks. The GPS week is the one nearest to the reference, not the
latest one before the host clock as in RTKLIB, so old logs decode correctly.

**`gnss live --ubx-nav`** (default off; without it the `.pos`, the options and
the output are byte-identical to earlier releases). Decoded ephemerides are
merged with `addEphemerisIfNew`, like RTCM ephemerides: the first copy of a
record at once (unless it is a new issue of a satellite that already holds a valid record),
taken back out if a later copy of the same issue differs
(accept, then confirm; below). The first decoded GPS
Klobuchar set is used when no ionosphere model is valid yet; a `--nav-rinex`
that has an `IONOSPHERIC CORR` header wins. With the flag the rover's first
RAWX epoch is read before the base and becomes the GPST reference of the base
decoder when it has none: a base stream without ephemerides would otherwise be
dated from the host clock and never align with the rover. `--ubx-nav` skips a
record whose health marks the satellite unusable and counts it: GPS and QZSS
LNAV `svh` other than 0, Galileo E1-B `HS` or `DVS` other than 0, BeiDou `SatH1`
other than 0, GLONASS `Bn` MSB set or string-3 `ln` set (`Ephemeris::glonass_ln`,
filled by this decoder only). The `summary:` line gains `ubx_nav_ephemerides=`
(records added to the database, a record that was retracted and merged again
counts twice), `ubx_nav_klobuchar=` (0/1), `ubx_nav_unhealthy_skipped=`,
`ubx_nav_unconfirmed=`, `ubx_nav_conflicts=`, `ubx_nav_retracted=` and
`ubx_nav_held_new_issue=` (defined below). `--ubx-nav` needs `--rover-ubx`.

**Accept, then confirm (`gnss live --ubx-nav`).** Waiting for a second
transmission before using an ephemeris (confirm-twice, below) delays every record
by one repeat of its frame set: at a cold start the filter had ephemerides for
only some of the satellites until the repeats arrived, and on one development log
it fixed one L1 cycle off and held that fix. `--ubx-nav` therefore merges a record at once
when the satellite has nothing valid yet, and uses the second copy to catch a corrupted
one (`UBXNavAcceptConfirm`, `ubx_nav_decode.hpp`). Per satellite, on every complete
frame set the decoder produces (also the repeats it does not emit):

1. A copy of an issue not seen for that satellite (the first record, or a new
   IODE/toe) is merged at once, after the health rule, unless rule A applies.
   The previous record stays. "Issue" is what the decoder itself uses to tell
   repeats: GPS/QZSS IODE, IODC, toe and toc; Galileo IODnav, toe and toc; BeiDou
   toe; GLONASS IODE.
   - **Rule A (a new issue while the satellite is covered).** If the satellite
     already holds a record that `--ubx-nav` merged, that is still in the
     navigation data and is valid at the copy's reception time (`Ephemeris::isValid`
     at the receiver GPST of the message that completed the copy), the copy is
     *held*: it is merged only once it is confirmed (rule 2's test; the health rule
     is applied when it is merged). A copy that is never repeated is never merged. A copy
     corrupted in an issue field (a wrong toe, IODE or GLONASS `tb`) looks like a new issue,
     and no second copy ever differs from it, so rule 1 alone would merge it and
     keep it; rule A keeps it out whenever the satellite has a valid record. A record
     that the navigation data holds from `--nav-rinex` or RTCM does not count as
     covering, and neither does a copy with no reception time yet (before the
     first RAWX epoch). Without a covering record rule 1 applies unchanged, which is
     what keeps the start-up latency of confirm-twice away.
2. A later copy of that issue that is equal in every broadcast field (as in
   confirm-twice) and assembled entirely from SFRBX messages received after the
   first copy's last message *confirms* it (a held record is merged now). An equal
   copy that reuses a message of the first one is the same transmission and changes
   nothing.
   - **Rule B (a confirmation cleans up).** When a record of a satellite is confirmed,
     every record of that satellite that `--ubx-nav` merged, that is still unconfirmed
     and that has a different issue is removed from the navigation data and counted
     as retracted. A confirmed record is never removed by this rule, and a copy that
     was only held is not touched. This is what takes out a corrupted first copy
     merged at first acquisition, when the satellite had nothing valid yet, as soon
     as another issue of that satellite is confirmed. The rule runs on every
     confirmation, also one the health rule then refuses to merge and one made in
     fallback (rule 3).
3. A later copy that differs is a *conflict*. The record that was merged, if any, is
   removed from the navigation data (`NavigationData::removeEphemeris`, which erases
   only a record equal in every field, so a record that came from `--nav-rinex` or
   RTCM is never touched), and that satellite falls back to confirm-twice: nothing is
   merged for it until two equal copies from different transmissions exist. The first
   copy stays a pending candidate next to the differing one, because either may be the
   corrupted one, so the next copy equal to the first confirms it (at most four
   candidates are kept). After a confirmation the satellite is back at rule 1 for its
   next record. A held copy that meets a differing copy of its issue is a conflict too,
   with nothing to remove.
4. A copy that differs from a record that was already confirmed and is in the
   navigation data is ignored: two agreeing transmissions outweigh one differing copy,
   so a copy cannot retract a confirmed record. If the confirmed record never got into the
   navigation data (the health rule refused it), a differing copy is a record the
   navigation data does not hold and follows rule 1 (rule A does not apply: the issue is not
   new); BeiDou satellites clear their health flag within one toe this way.

Counters on the `summary:` line: `ubx_nav_conflicts=` is the number of copies that
differed from an unconfirmed copy (a conflict at rule 3, and every later copy that
matched no pending candidate of a satellite in fallback); `ubx_nav_retracted=`
the records actually removed from the navigation data, by rule 3 and by rule B;
`ubx_nav_held_new_issue=` the copies of a new issue that rule A held (counted once,
when first held, whether or not a confirmation follows);
`ubx_nav_unconfirmed=` the records merged and never confirmed (still unconfirmed at
the end, or forgotten unconfirmed), plus the candidates that were never confirmed: copies
still held by rule A at the end, or forgotten, and, for satellites in fallback, the ones replaced
or left pending (a retracted record is counted by `ubx_nav_retracted=` and not again here).
A single transmission of a
record, such as a satellite that sets after one frame set, therefore shows up as
`ubx_nav_unconfirmed=`, not as a conflict.

The price of merging at once is the exposure that remains: a copy corrupted in a way
the decoder's checks do not catch is in the navigation data from its first copy until it
is retracted, when the satellite had nothing valid yet: at first acquisition, or after
its last record expired. It is retracted by a differing second copy of its issue
(one repeat of the frame set, 30 s at the median) or, if it is corrupted in an issue
field and so never repeated, by the next confirmation of any other issue of the
satellite (rule B). A corrupted record that its satellite never repeats and that is
followed by no confirmed issue stays selectable for its validity window; it is the one thing
confirm-twice removes that this does not, and `gnss convert --nav-rinex-out`
therefore keeps confirm-twice. While the satellite holds a valid record, a corrupted
new issue is not merged at all (rule A). The cost of rule A is that a genuine new issue waits for
its second copy while the satellite holds a valid record (one repeat of the frame set, 30 s at the
median on both held-out logs below, 210 s at most); the older record serves meanwhile.

**Confirm-twice (`gnss convert --nav-rinex-out`).** The converter writes a record only
when the decoder has produced the same record twice from different transmissions
(`UBXNavConfirmTwice`); a file has no start-up latency to protect. (`--ubx-nav`
uses it only for a satellite in fallback, above.) "The same" is every broadcast field of the `Ephemeris`,
bit for bit; only `tof`, which is resolved against the receiver clock, is left
out. "Different transmissions" means the second copy is assembled entirely from
SFRBX messages received after the last message of the first, so a copy that
reuses a stored subframe of the first one does not count. A copy that differs
from the pending one replaces it (counted in `nav_rinex:` as `conflicts=`), a copy
equal to an already accepted record is a duplicate, and `unconfirmed=` counts the
pending ones that were never confirmed, replaced or left at the end. A record that was corrupted in one
transmission and passed the checks above (the GLONASS record of the round-2
measurement below) is therefore never accepted, at the price of one more transmission before
every new ephemeris is written: on the 2.67 h round-2 log below 30 s at the
median, 60 to 111 s at the 95th percentile and 240 s at most per system; on the two
held-out logs 30 s, 30 to 150 s and 630 s. The
decoder (`UBXNavDecoder`, also behind `gnss ubx-info --decode-nav`) still reports
every record, so the counts of decoded records and the comparison with RTKLIB
under "Measured" are decoder output, before this step; the rows for confirmed
records are after it.

**`gnss convert --format ubx --nav-rinex-out <file>`** writes the decoded
ephemerides as RINEX 3.04 navigation, with the last decoded Klobuchar set as
`GPSA`/`GPSB` header lines, when the input ends, and prints a `nav_rinex:` line
(count per system, `klobuchar=0|1`, `unconfirmed=`, `conflicts=`). It writes every record the receiver sent,
unhealthy ones included, with their health word: a converter keeps what it was
given, and only once confirmed twice (unchanged by accept-then-confirm). It is separate from `--nav-out`, which keeps its own converter-side
decoders and writes no Klobuchar lines. `gnss ubx-info --decode-nav` prints a
`nav_decode:` line with the same counts (also unfiltered).

Limits. A receiver forwards the navigation data only of satellites it decodes,
and often only part of the subframes, so a satellite that is tracked but not
decoded gets no ephemeris and a new one takes between a few seconds and a few
minutes (see below). A satellite that broadcasts a default or unhealthy data set
(GPS and QZSS health 63 with URA index 15, BeiDou health 1) gives a record like any
other, which IGS BRDC files leave out; the decoder emits it, `--ubx-nav` skips it
and `--nav-rinex-out` writes it. `getEphemeris` itself does not look at health, so
a record loaded from a RINEX file or an RTCM stream is still selected on toe alone.
Each record is as old as its subframes: decoding does not check the ephemeris
against the time. GLONASS strings are protected by a Hamming code only, which is
accepted with the single-error allowance of RTKLIB and cannot reject every
multi-bit error: one record in the round-2 measurement below (R16, `tb` 12 where the other
strings of the frame say 15) is such a corruption, decoded identically by RTKLIB;
confirm-twice (`--nav-rinex-out`, and a satellite in fallback) does not accept it,
because the satellite never repeats it. `--ubx-nav` merges a first copy at once when
the satellite holds nothing valid, so a record like that one is merged and, with no
second copy to differ from it, stays (counted in `ubx_nav_unconfirmed=`) until
another issue of that satellite is confirmed, which removes it (rule B,
`ubx_nav_retracted=`); with a valid record held it would not have been merged at all (rule A).

Measured. History: five rounds, each against a written plan with its thresholds
fixed in advance. Round 1 failed several gates for causes outside the decoder
arithmetic (forwarded default data sets selected among real records, a completeness
definition, and an RTKLIB that cannot decode u-blox Galileo E1-B). Round 2 added the
health rule above, redefined those gates and was scored on logs not used before
(develop `0f4153dc`). Round 3 made `--ubx-nav` wait for a second transmission before
it uses a record (confirm-twice) and was stopped before scoring: on the development
log (3DOM rover A, below) the delay of one repeat at the cold start made the filter
fix one L1 cycle off and hold that fix, 283 FIXED epochs more than 0.5 m from the
reference against 0 without the delay. Round 4 (accept, then confirm) was scored on
Laura Bassi 2025-10-16 and 3DOM rover B 2025-06-05 and was a No-Go on one
availability gate, GLONASS on the Laura Bassi log, 10 of 12 satellites. The
evaluation took a satellite's health from the BRDC, which holds Bn only, while the
receiver broadcast the string-3 flag ln = 1 for two satellites (R10, R20), which
`--ubx-nav` skips as intended: a definition error in the evaluation, not a decoder
fault. Every other gate of round 4 passed, its end-to-end run included. Round 5
added rules A and B (round 4 did not cover a copy corrupted in an issue field, found
on a development log) and fixed the availability definition (a satellite counts when
RTKLIB, run on the same log up to that time, holds a healthy valid record for it;
below). It was scored on the two held-out logs that follow, with every rule, script
and threshold frozen before those logs were decoded, solved or compared with RTKLIB;
they were acquired by framing and hashing only. The logs of rounds 1 to 4 are
development data from round 5 on.

*Scored round: two held-out logs.* C7 is Laura Bassi, 2025-10-17, first 3 h (L1/L5
receiver, 2 Hz, 21 598 RAWX and 193 747 SFRBX messages), BRDC 2025/288 to 291. C8 is
3DOM rover B, 2025-06-06, first 4 h (u-blox F9P, 1 Hz, 14 400 RAWX and 399 652 SFRBX
messages), with the same-day base file of station MOCA, BRDC 2025/156 to 158. The
BRDC reference is the union of the daily IGS BKG files from the day before to the
day after the span. The C8 base cut starts 28 s before the first rover epoch, not
the planned 60 s, because the same-day base file begins there. Galileo E5a, BeiDou
B2a and GPS L5 CNAV messages are counted and not decoded. A record is compared with
the BRDC record of the same satellite, issue (IODE, IODnav, AODE or tb) and toe by
the library's own satellite position and clock at nine times from toe - 2 h to toe +
2 h (GLONASS seven times, tb +- 15 min). Fixed in advance: at least 99 % of the
confirmed healthy records matched a BRDC record and every matched record passed the
comparison, at least 95 % of the counted satellites available per system (a system
with fewer than 5 counted satellites is only reported), at most 1 % of the union
different from RTKLIB. QZSS: no QZSS ephemeris was decoded in either log, so it was
not evaluated.

C7, Laura Bassi 2025-10-17, 3 h:

| | GPS | GLONASS | Galileo | BeiDou |
|---|---|---|---|---|
| Healthy records among those confirmed by a second transmission (the records `--nav-rinex-out` writes) that match a BRDC record of the same issue and toe and pass the comparison | 32 of 32 | 63 of 63 | 107 of 107 | 50 of 50 |
| Worst difference of the records `--ubx-nav` merged (all matched a BRDC record) | 0.26 mm, 4.8e-16 s | 0.074 mm, 5.0e-16 s | 0.033 mm, 4.9e-16 s | 0.23 mm, 5.0e-16 s |
| Counted satellites with a healthy valid record in the `--ubx-nav` database 15 min after their first epoch | 10 of 10 | 12 of 12 | 10 of 10 | 16 of 16 |
| Time from a satellite's first RAWX epoch to its first healthy merged record (satellites that got one), median / 95th percentile | 40.0 s / 1988.7 s | 41.8 s / 544.8 s | 49.0 s / 1350.2 s | 24.0 s / 1950.2 s |
| Records of the decoder output (all health) that RTKLIB 2.4.3 b34 `convbin` also gives, with the two changes below | 35 of 35 | 65 of 65 | 107 of 107 | 60 of 60 |

C8, 3DOM rover B 2025-06-06, 4 h:

| | GPS | GLONASS | Galileo | BeiDou |
|---|---|---|---|---|
| Healthy records among those confirmed by a second transmission that match a BRDC record of the same issue and toe and pass the comparison | 29 of 29 | 62 of 62 | 139 of 139 | 48 of 48 |
| Worst difference of the records `--ubx-nav` merged (all matched a BRDC record) | 0.25 mm, 4.7e-16 s | 0.069 mm, 4.8e-16 s | 0.034 mm, 4.5e-16 s | 0.39 mm, 4.8e-16 s |
| Counted satellites with a healthy valid record in the `--ubx-nav` database 15 min after their first epoch | 14 of 14 | 14 of 14 | 12 of 12 | 14 of 14 |
| Time from a satellite's first RAWX epoch to its first healthy merged record (satellites that got one), median / 95th percentile | 20.0 s / 1113.2 s | 28.0 s / 1416.9 s | 29.0 s / 45.8 s | 34.0 s / 523.2 s |
| Records of the decoder output (all health) that RTKLIB also gives | 38 of 38 | 67 of 67 | 147 of 147 | 48 of 48 |

Every gate passed on both logs. The difference to RTKLIB is 0.00 % of the union in
every system, and every common record passes the comparison. The last GPS Klobuchar
set of each log (112 sets decoded on C7, 167 on C8) equals the RTKLIB value in every
printed digit; it differs from the header of the daily BRDC file, which is not
scored. Not scored: 9 BeiDou records on C7 and 1 GPS record on C8 are unhealthy and
were skipped by `--ubx-nav`. An independent extraction of Bn and ln from the raw
GLONASS strings agrees with the decoder on every GLONASS record of both logs, and
none had Bn MSB = 1 or ln = 1, so the GLONASS rows do not test the GLONASS health
rule.

A satellite is counted in the availability row when it had RAWX observations for at
least 30 min, RTKLIB (`convbin` run on the same log up to 15 min after the
satellite's first epoch) holds a record for it that is valid at that time and
healthy, and the receiver forwarded the frames of one record at least twice by then.
Not counted on C7: G03 and C42 (RTKLIB holds no record valid at that time), C49 and
C50 (SatH1 = 1 in the received broadcast) and E36 (frame count); none on C8. The
count with the record and its health taken from the BRDC (GLONASS ln from the raw
string 3), reported beside it, also gives 100 % in every system on both logs. A copy
of a new issue that rule A held was merged a median of 30 s after it was first held
on both logs (95th percentile 30 to 78 s per system, 210 s at most).

*End to end on C8 (held out).* N is `gnss live --nav-rinex` with the three BRDC days
merged (76 723 records), U is `gnss live --ubx-nav` with no navigation file. Both
read the rover log with `--rover-ubx` and use `--preset low-cost`. The base is the
same-day MOCA observation file (about 3.6 km from the rover, base position from the
RINEX header), encoded to RTCM MSM7 for GPS, GLONASS and Galileo with `gnss
rtcm-encode` and no ephemeris messages, so BeiDou ephemerides were decoded and not
used in the solution. The reference is the median ECEF position of the 14 396 FIXED
epochs of N, 4349567.9459 857394.7004 4570736.8047 m, taken from the N output alone
before the U output was read.

| | N (`--nav-rinex`) | U (`--ubx-nav`) |
|---|---|---|
| Solutions | 14 400 | 14 379 (99.85 % of N) |
| FIXED epochs | 14 396 | 14 375 (99.85 % of N) |
| Same status as N | | 99.83 % of N's epochs |
| Both FIXED (14 375 epochs): horizontal difference, p50 / p95 / max | | 0.0000 / 0.0006 / 0.0097 m |
| FIXED epochs more than 0.5 m (3D) from the reference | 0 | 0 |

U lacks the first 21 epochs of N (its first solution is 21 s after the first rover
epoch, when enough ephemerides were complete) and no later one. With confirm-twice
instead (the rule of `--nav-rinex-out`, report-only arm) the first 50 epochs would
be missing: 14 350 solutions and 14 338 FIXED epochs, also with no FIXED epoch more
than 0.5 m from the reference; on this log confirm-twice caused no wrong FIX, on
rover A it did (below). Without the health rule the counts are the same here (14 379
solutions, 14 375 FIXED epochs, none more than 0.5 m): the log holds one unhealthy
GPS record, so it hardly tests that rule. The `summary:` line of U reads `ubx_nav_ephemerides=283`,
`ubx_nav_klobuchar=1`, `ubx_nav_unhealthy_skipped=1`, `ubx_nav_unconfirmed=16`,
`ubx_nav_conflicts=0`, `ubx_nav_retracted=5` and `ubx_nav_held_new_issue=236`. All
283 merged records matched a BRDC record. No copy differed from an earlier copy of
its issue on C8, and none did in the offline replay of the merge on C7, so no
corrupted record was met on either held-out log and the retraction of one is covered
by unit tests only. The 5 retracted records are Galileo issue 107 of E04, E06, E13,
E15 and E27: correct records (within 2.2e-5 m of the BRDC record), merged at
04:00:57 GPST, 29 s after the first rover epoch, and taken out by rule B 60 s later,
when issue 108 of the same satellite was confirmed. The 16 unconfirmed are held
copies that matched a BRDC record and got no second copy before the log ended (13 of
them within its last 9 s).

*Round-2 measurement (Laura Bassi, 2025-10-15, L1/L5 receiver, 2.67 h, 2 Hz, IGS
BKG BRDC 2025/288; Galileo E5a, BeiDou B2a and GPS L5 CNAV messages are counted
and not decoded).* This log was held out in round 2 and has been development data
since round 3. Records are compared with the BRDC as for the scored logs above.

| | GPS | GLONASS | Galileo | BeiDou | QZSS |
|---|---|---|---|---|---|
| Records decoded (of which unhealthy) | 37 (0) | 69 (0) | 92 (0) | 44 (5) | 0 |
| Healthy records with a BRDC record of the same issue and toe | 37 of 37 | 68 of 69 | 89 of 92 | 30 of 39 | - |
| The same, BRDC 2025/287 and 288 together | 37 of 37 | 68 of 69 | 92 of 92 | 39 of 39 | - |
| Worst difference of the matched records | 0.23 mm, 5e-16 s | 0.07 mm, 5e-16 s | 0.22 mm, 1e-15 s | 0.27 mm, 5e-16 s | - |
| Same records as RTKLIB 2.4.3 b34 `convbin` (Galileo: with the patch below) | 37 of 37 | 68 of 68 | 92 of 92 | 44 of 44 | - |

The 13 healthy records without a BRDC match are 12 sets whose toe is on
2025-10-14 (the log starts at 23:58:27 UTC, and the daily BRDC file of the 15th
does not carry them; the file of the 14th does) and one GLONASS record (R16)
whose `tb` field was corrupted in transit in a way the Hamming code does not
reject: the other strings of that frame carry `tb` 15, and the record is up to 9
470 km off the neighbouring records within 15 min of its toe. RTKLIB decodes the
same record. The GPS Klobuchar sets (17 distinct ones) are identical to the
RTKLIB values in every printed digit, and the last one equals the BRDC header at
its print precision. The five unhealthy records are BeiDou satellites with
health 1; BRDC carries four of them.

Time from the first RAWX epoch of a satellite to its first ephemeris (median / 95th
percentile): GPS 32.5 s / 1952 s, GLONASS 36.5 s / 2037 s, Galileo 41.5 s / 241 s,
BeiDou 16.5 s / 1500 s. With the availability definition of that round (replaced in
round 5), for a satellite tracked for at least 30 min with at least one
LNAV/I-NAV/D1/strings message in its first 15 min, a healthy ephemeris valid at 15
min had been decoded for GPS 11 of 12 (92 %), GLONASS 14 of 14, Galileo 11 of 11 and
BeiDou 11 of 13; the misses are a rising GPS satellite for which the receiver
forwarded 3 messages in 15 min, a BeiDou satellite with 4, and BeiDou C49, whose
health is 1 throughout. One tracked BeiDou satellite had no message in its first 15
min and is not counted.

RTKLIB b34 decodes none of the Galileo records: it takes an E1-B message of 8 words
(every protocol 27 and later receiver) for E5b-I and drops it, and wants a word type
6 in the buffer. With one line changed (E5b-I told by `sigId`) it returns exactly
the records of this decoder. `convbin` also scans the file once before converting
and keeps the subframe buffers, so its first records can be completed with subframes
from the end of the file; every comparison with RTKLIB in this section uses a
conversion pass with those buffers cleared. A differential run of the decoder
against RTKLIB's `input_raw` on 12 000 random but consistent records (QZSS and
BeiDou D2 included, 2000 per layout) gave identical records to 1e-12, and the
single-pass decoders agree on every record of the round-2 log to 1e-12 relative.

*Development log, end to end (3DOM rover A, 2025-06-04, 5.25 h, 1 Hz, base 3.6 km
away, same setup, BRDC 2025/155, 18 895 rover epochs).* The rules were developed on
this log, so it is not independent evidence. With the final rules `--ubx-nav` gave
18 877 against 18 895 solutions, the same status on 99.88 % of the epochs, 18 873
against 18 891 FIXED epochs, a horizontal difference between the two FIXED positions
of 0.0001 m at p50, 0.0010 m at p95 and 0.0126 m at most, and no FIXED epoch more
than 0.5 m from the median FIXED position of the `--nav-rinex` run. The 15 unhealthy
records of that log (GPS and QZSS health 63, BeiDou health 1) were skipped. Without
the health rule the same run had 18 700 FIXED epochs and 975 FIXED epochs more than
0.5 m from that position (up to 1.2 m from the `--nav-rinex` position of the same
epoch), because a default data set of G23 and G27 with the same toe as the real one
was selected. With confirm-twice instead of accept-then-confirm (round 3) it had 16
970 FIXED epochs and 283 more than 0.5 m. A rover with a clear sky and a base 3.6 km
away is the easy case, and both end-to-end logs are static rovers of the same data
set: nothing here says how `--ubx-nav` behaves in a canyon, with a poor antenna or
on a moving rover.

### Causal output guard for `gnss live` (`--kinematic-post-filter`)

Opt-in (default off; without it `gnss live` output is byte-identical to
earlier releases) and adds no output delay. Once a FIX has been written, an
epoch whose height differs from the last *written* epoch by more than
`max(1 m, 4 m/s * dt)` (`dt <= 0` counts as 1 s) is not written, and a dropped
epoch does not move the anchor. This is the height-step rule of `gnss solve`'s
kinematic post-filter; both tools share one implementation
(`rtk_validation::KinematicPostFilter`). With the flag the `summary:` line
gains `post_filter_dropped_epochs=`; dropped epochs are missing rows in the
`.pos`. Measured effect and its limits: [Real-time stress
harness](realtime_stress.md#wrong-fix-on-the-real-time-path).

### Carrier-track FIX check for `gnss live` (`--max-fixed-carrier-track`)

Opt-in (default `0` = off, output unchanged) and adds no output delay.
`--max-fixed-carrier-track 0.3` writes a FIX as FLOAT when it is more than
0.3 m, plus `--max-fixed-carrier-track-drift` (default 0.03 m/s) times the time
since the last accepted FIX (at most 0.2 m), away from the track of the accepted FIX (3 s
running mean) carried forward by the rover's own time-differenced carrier
phase. Where that phase breaks, Doppler bridges the track and the limit grows
by 0.5 m per bridged second. The position stays; with `--pos-uncertainty` its
covariance grows by the squared distance. The rule is that of `gnss solve`
(`libgnss::CarrierTrackCheck`), applied after `--kinematic-post-filter`. It
never touches the RTK filter, and it keeps following the rover through epochs
without a base. The `summary:` line gains `carrier_track_demoted_epochs=`. It
has no effect in `--mode moving-base`.

It cannot see a wrong first FIX: that one starts the track, and correct FIX
that disagree with it are written as FLOAT until they have agreed with each
other for 20 s (2 s after a bridged break, or while the FIX behind the track span
less than 2 s). A wrong FIX that holds that long takes the track over in the same way. Use it with `--min-fix-satellites 5`,
which removes many of those.

RTCM3 replays from files, multi-GNSS, `--nav-rinex`, unpaced; FIX epochs, wrong =
3D error > 0.5 m:

| `gnss live` | PPC, 6 runs: wrong FIX | correct FIX | UrbanNav Tokyo, 4 runs: wrong FIX | correct FIX |
|---|---|---|---|---|
| `--preset low-cost` | 952 (2.60 %) | 35654 | 1287 (4.32 %) | 28497 |
| + track 0.3 m | 135 (0.39 %) | 34069 | 677 (2.37 %) | 27844 |
| `--preset low-cost --min-fix-satellites 5` | 291 (0.82 %) | 35118 | 352 (1.31 %) | 26515 |
| + track 0.3 m | **38 (0.11 %)** | 34863 | **232 (0.87 %)** | 26371 |
| the same with `--kinematic-post-filter` | 248 (0.71 %) | 34695 | 314 (1.19 %) | 26084 |
| + track 0.3 m | 30 (0.09 %) | 34548 | 219 (0.84 %) | 25839 |
| `--preset urban` | 531 (1.66 %) | 31486 | 213 (0.88 %) | 23972 |
| + track 0.3 m | 261 (0.83 %) | 31290 | 197 (0.82 %) | 23836 |

The rule was chosen on recordings of these same ten runs, so expect less on
other data: on 11 urban SmartPNT-POS runs at 1 Hz, wrong FIX went from 356
(0.85 %) to 291 (0.70 %) and correct FIX from 41383 to 41339 (290 and 41308 with
the 0.2 m cap, added later)
([frozen holdout, not passed](smartpnt_carrier_track_holdout.md)).

All these figures are from before the 2 s for a track with few FIX. Without it one wrong FIX
after a break kept the right ones out for up to 20 s, for example 15 s on GICI 4.2 and 18 s on
UrbanNav Shinjuku. On 29 urban runs with all options of `--preset low-cost-urban` it adds 90
correct and 16 wrong FIX epochs in `gnss live`, and 498 and 19 in `gnss solve --preset odaiba`.
The 16 are a hold 5.6 m off that used to be accepted 15 s later.

Many of the wrong FIX left on UrbanNav are probably errors of the
reference; see [City RTK integrity](city_rtk_integrity.md).

### Satellites that agree with a FIX (`--min-fix-agreement`)

Opt-in in `gnss solve` and `gnss live` (default `0` = off, output unchanged). A filter that
drops observations as outliers can hold a FIX metres off with the few satellites that are
left. `--min-fix-agreement 0.4` writes a FIX as FLOAT when less than 40 % of the satellites
in view, the dropped ones included, agree with it. A satellite agrees if, on more than half
of its signals, the rover - base phase is within 0.15 cycles of the mean of the signal and
the code within 3 m of the median (above 15 degrees, without GLONASS). The check runs before
`--max-fixed-carrier-track` and never touches the filter. The position and its covariance
stay, so a FLOAT made this way can still claim a sigma of 0.1 m. It has no effect in
moving-base mode and cannot be used with `gnss solve --combined`. `gnss live` adds
`fix_agreement_demoted_epochs=` to the `summary:` line.

The case behind it: on PPC Nagoya run 3 (TOW 554761-554782) the car stood where only the
southern sky was open. The FLOAT solution settled 14 m towards those satellites, an error
that looks much like a receiver clock error, and was fixed there with a ratio of up to 105.
Only 4-6 of 16 satellites agreed.

29 urban runs (SmartPNT-POS, PPC, UrbanNav Tokyo, GICI) with all options of
`--preset low-cost-urban` (`gnss solve`: on `--preset odaiba`). Wrong = 3D error > 0.5 m,
without the epochs that errors of the reference explain
([`gnss phase-check`](reference_phase_check.md)):

| | correct FIX epochs | wrong | more than 2 m off |
|---|---|---|---|
| `gnss solve` | 157698 | 499 | 140 |
| + 0.4 | 157094 (-0.4 %) | 368 | 34 |
| + 0.5 | 156611 (-0.7 %) | 347 | 28 |
| `gnss live` | 161667 | 374 | 21 |
| + 0.4 | 161397 (-0.2 %) | 363 | 20 |
| + 0.5 | 160887 (-0.5 %) | 343 | 15 |

110 of the wrong epochs it removes in `gnss solve` are that one case, and Nagoya run 1 loses
8 % of its correct FIX. In `gnss live` it costs about 25 correct epochs for each wrong one.
It is therefore in no preset. Use it in `gnss solve` where a FIX metres off is worse than a
missing one.

### Stall watchdog for `gnss live` (`--stall-timeout-ms`)

Opt-in (default `0` = off: reads block as before and the output, including the
`summary:` line, is unchanged). A `tcp://` source that stays connected but sends
nothing blocks `read()` forever; `--reconnect` only reacts to read errors and
EOF, so a dead peer that never sends a FIN hangs `gnss live`.

With `--stall-timeout-ms <ms>` (`> 0`) `gnss live` polls a `tcp://` or
`serial://`/device source for readability before each `read()`. If no byte
arrives for `<ms>` the source is *stalled*:

- with `--reconnect` (`tcp://` only): the socket is closed and reopened,
  following `--reconnect-delay-ms` and `--reconnect-attempts`; a stall counts as
  a failed read, so `n` consecutive stalls exhaust `--reconnect-attempts n`;
- without `--reconnect`, and for serial/device sources (which have no reconnect):
  the source ends like EOF.

The `summary:` line gains `rover_stalls=` and `base_stalls=` (only when the flag
is set), and `termination=rover_source_stalled` / `base_source_stalled` when a
stall is what ended the run. The timer measures silence on the descriptor, not
epoch rate, so it is a transport-level dead-peer detector; pick a value above the
longest gap the peer legitimately leaves (a 1 Hz base needs well above 1000).

What it applies to:

- `tcp://` rover/base: yes. `serial://` / device base or rover RTCM: yes.
- `--rover-ubx` from a serial device: yes, the same `poll()` before the device
  `read()`; a stall ends the rover source (no reconnect for serial). A UBX file: no.
- RTCM files: no effect.
- NTRIP (`ntrip://`, `http(s)://`): unchanged. `NTRIPClient` already waits with
  `select()` (1 s per read) and returns "no message" on a quiet but connected caster;
  it reconnects only when the socket is closed, not when the caster is silent, and
  `--stall-timeout-ms` does not change that or reuse its timeout.

Only the source being read can stall: while `gnss live` waits on the base, the
rover socket is not read (and vice versa), so a stall is detected on the source
that is blocked (unless [`--base-outage-fallback spp`](#base-outage-spp-fallback-for-gnss-live-base-outage-fallback-spp)
is given, which reads every live source in its own thread). See [Real-time stress harness](realtime_stress.md) for the
`base_blackhole` / `rover_blackhole` faults that exercise it.

### Base-outage SPP fallback for `gnss live` (`--base-outage-fallback spp`)

Opt-in (default off: the code path, the `.pos` and the `summary:` line are exactly
what they were). Without it a rover epoch that gets no base (no exact,
interpolated or held base) is skipped without any output, and while the base
source is silent `gnss live` blocks on the base read and does not read the rover
at all, so a base outage means no output for its whole length.

With `--base-outage-fallback spp`:

- A rover epoch that would be skipped for lack of a base is solved with the
  library's single-point solver (`SPPProcessor`, configured as the RTK
  processor configures its own SPP seed) and written with status `SPP` (`1` in
  the `.pos`). It is never `FLOAT` or `FIXED`. The RTK processor, its
  filter state, the rover seed and the `--kinematic-post-filter` are not touched
  by these epochs; RTK resumes on the next epoch that has a base, as it does
  today. The rows carry no differential age (`NaN` with `--pos-uncertainty`).
- **File sources**: the existing alignment decides. Every epoch it would skip
  gets an SPP row immediately, so base epochs missing for a span give SPP rows
  in the span and the RTK rows elsewhere are byte-identical to a run without the
  flag.
- **Live sources** (`tcp://`, `ntrip://`, `serial://`/device base or rover,
  including a serial `--rover-ubx`): each live source is read by its own thread
  into a bounded queue (4096 messages or UBX chunks), so a silent base no longer
  stops the rover from being read. The threads only do blocking I/O; decoding,
  epoch assembly, alignment and all solvers stay on the main thread. A rover epoch
  is declared baseless once `max(1 s, --base-hold-seconds + base interval)` of wall
  time has passed since the newest base epoch was taken from the source (the base
  interval is the spacing of the first two base epochs, then tracked within 2x, so
  an outage gap cannot stretch it) and no newer base epoch is queued. A rover epoch
  that the `--base-hold-seconds` window still covers is held (RTK) as before.
  The default timeout is 1.5 s (1 Hz base, 0.5 s hold).
- Without the flag no thread is created. With it, the threads stop on every exit
  path (EOF, `--stall-timeout-ms` termination, `--max-epochs`, an exception):
  blocking waits run in 50 ms `poll()` slices that check an abort flag
  (`RTCMReader::setAbortable()` / `requestAbort()`), and the threads are joined
  before the summary is printed. NTRIP keeps its own bounded `select()` wait.
- The `summary:` line gains `fallback_spp_epochs=` (only with the flag).
  `skipped_rover_epochs` still counts every epoch that got no RTK base; the SPP
  rows are counted in `fallback_spp_epochs` and in `written_solutions`.

Not covered: a base that never delivers a first epoch (the first aligned pair is
still awaited, because the week, the base position and the ephemerides come from
the base stream unless `--nav-rinex` and `--base-ecef` are given); a base source
that has *ended* (EOF, `--stall-timeout-ms` without `--reconnect`, exhausted
`--reconnect-attempts`) still ends the run as before; a silent rover is still
waited for. The fallback is a code-only position: its accuracy is that of
single-point positioning with the broadcast ephemerides. Measured: [Real-time
stress harness](realtime_stress.md#base-outage-spp-fallback).

### Per-epoch uncertainty in `.pos` (`--pos-uncertainty`)

`gnss solve`, `gnss replay` and `gnss live` accept `--pos-uncertainty` (default
off; with it off the `.pos` is byte-identical to earlier releases, and it
requires `--format pos`). It appends seven columns after
`RTKUpdateNISRejected` and declare them in the `% GPS_Week ...` header:

| Column | Meaning |
| --- | --- |
| `sdn(m) sde(m) sdu(m)` | 1-sigma north/east/up standard deviation in metres, from `PositionSolution::positionCovarianceEnu()` |
| `sdne(m) sdeu(m) sdun(m)` | covariance cross terms, RTKLIB signed square root `sign(c)*sqrt(abs(c))` |
| `DiffAge(s)` | rover epoch time minus the base observation time used (`0` for an exactly matched base epoch; for an interpolated or held base epoch, the age of the older sample) |

Unavailable values are written as `nan`. Existing column positions do not move,
so index-based readers keep working; `Solution::loadFromFile` also rebuilds the
ECEF covariance from these columns. The sigma is a model output, not a
certified bound: the default RTK reported covariance can be a constant (see
`--rtk-reported-covariance`). `gnss solve` has no NMEA output, so no GST
sentence is produced.

`gnss uncertainty-eval --pos run.pos --reference-csv reference.csv
[--out-json s.json --out-csv epochs.csv --out-stanford-csv bins.csv]` matches
the epochs to a PPC / UrbanNav `reference.csv` (`--match-tolerance-s`, default
0.25 s) and reports, for FIXED, FLOAT and all epochs: normalized errors
`e_H/sigma_H` (`sigma_H = sqrt(sdn^2+sde^2)`) and `|e_U|/sdu` (median, p95,
p99), exceedance fractions `P(|e| > k*sigma)` for k = 1, 2, 3, 5 beside the
Gaussian expectation, and Stanford-diagram bin counts of error against a
`K*sigma` bound (`--k-h`/`--k-v`, default 5.33) split into nominal, misleading
(error above the bound) and, with `--alert-limit-h/-v`, unavailable (bound above
the alert limit). `K*sigma` is a diagnostic proxy and is **not** a certified
protection level. A PNG is written with `--out-png` only when matplotlib is
installed.

### Attitude CSV (`gnss fuse --attitude-csv`) and `gnss attitude-eval`

`gnss fuse --attitude-csv attitude.csv` writes one row per fused epoch:

| Column | Meaning |
| --- | --- |
| `gps_week,tow` | epoch of the output filter state |
| `roll_deg,pitch_deg,yaw_deg` | aerospace 3-2-1 Euler angles of body FRD in local NED (the Applanix POS LV convention of the PPC / UrbanNav `reference.csv`); heading clockwise from north in [0, 360) |
| `roll_sigma_deg,pitch_sigma_deg,yaw_sigma_deg` | the filter's 1-sigma for each angle: its body-frame attitude-error covariance propagated through the Euler conversion (`attitude::fluEnuToFrdNedRpyCovarianceDeg2`) |

The sigma columns are appended after the existing ones. Before the heading is
latched from the GNSS course the yaw sigma is about 180 deg (unknown, no
magnetometer); because the filter's attitude error lives in the body frame,
that uncertainty also leaks into the roll/pitch sigma in proportion to the
tilt, so pre-latch roll/pitch sigma is conservative.

`gnss attitude-eval --attitude attitude.csv --reference-csv reference.csv
[--out-json s.json --out-csv epochs.csv]` pairs each row with the nearest
reference row (`--match-tolerance-s`, default 0.02 s) and reports per axis the
error `estimate - reference` (heading and roll wrapped): mean, RMS, standard
deviation (the RMS once a constant offset such as the IMU-to-reference mounting
is removed), P50/P95/max of the absolute error and, with the sigma columns,
the fraction of epochs within 1/2/3 sigma beside the Gaussian 68.3/95.4/99.7 %.
Heading statistics use only epochs at reference speed `>= --min-speed`
(default 1 m/s). The heading lock time is the first epoch from which the
heading error stays below `--heading-lock-deg` (default 5 deg). The summary also
gives the fraction of moving epochs under that threshold and
`suggested_boresight_rpy_deg`, the median roll/pitch/heading offset.

`gnss fuse --imu-boresight-rpy-deg r,p,y` (default off) rotates the IMU
samples by that mounting angle into the vehicle frame, after the axis
convention, so the attitude refers to the vehicle. Calibrate it on other
drives of the same installation; the cross-validated PPC results and their
limits are in [Attitude on the PPC runs](attitude_ppc_validation.md).

`gnss fuse --attitude-sigma-floor-deg r,p,y` (default `0,0,0`) adds a 1-sigma
floor in quadrature to the attitude CSV sigma columns only (angles and
positions unchanged); `gnss attitude-eval` suggests it as
`suggested_sigma_floor_deg`. The filter's own attitude sigma is 5-15x smaller
than the observed error on the PPC runs (same page).

`gnss fuse --attitude-tilt-sigma-scaling` (default off, not in a preset) scales the roll and pitch sigma columns the same way as
`--attitude-yaw-sigma-scaling` scales yaw: on six PPC runs the epochs within 3 sigma rose from 76-79 to 97-98 %, once the constant mounting
offset is removed. Add `--attitude-sigma-floor-deg 0.5,0.5,1` to cover that offset (IMU against reference, not against the vehicle) if it was never calibrated
([figures and limits](attitude_ppc_validation.md#roll-and-pitch-sigma-gnss-fuse---attitude-tilt-sigma-scaling)).

`gnss fuse --attitude-mounting-pitch` (default off, not in a preset, road vehicles) adds the columns `mounting_pitch_deg` and
`mounting_pitch_sigma_deg`: the pitch of the IMU minus that of the vehicle, from the direction of travel above 5 m/s. Pitch of the
vehicle = `pitch_deg - mounting_pitch_deg`. On 48 drives the angle was within 0.2 deg of the truth, on mounts of up to 3 deg
([figures and limits](attitude_ppc_validation.md#pitch-mounting-angle-gnss-fuse---attitude-mounting-pitch)).

`gnss fuse --attitude-yaw-sigma-scaling` (default off) multiplies the yaw sigma
column by the factor (>= 1) by which the filter's yaw corrections exceed what its
covariance expects of them. On 27 development runs outside Hong Kong the moving
epochs within 3 sigma rose from 83 to 98 %, once the constant mounting offset is
removed; it does not cover that offset, and has
[passed its holdout](heading_trust_holdout_v2_results.md).

`gnss fuse --output-lateral-constraint` (default off, road vehicles, needs the
independent output filter that `--navi776-tc` turns on) feeds that filter zero
sideways velocity, once per 0.1 s, after its heading latch and once roll and
pitch are known to 1 deg. A GNSS position beyond 3 sigma then corrects position
and velocity only. Recommended for road vehicles: it
[passed its second holdout](lateral_constraint_holdout_v2_results.md) with a
heading P95 24-79 % lower on all five runs. One of the 15 usable development
runs, with 13 minutes of badly wrong FLOAT positions, gets worse, so it is not
the default. The RTK stream is unchanged.

`gnss fuse --output-mounting-yaw` (default off, needs `--output-lateral-constraint`)
estimates the yaw angle between IMU and vehicle. The heading is then that of the IMU, and
the attitude CSV gets `mounting_yaw_deg` (IMU minus vehicle heading) and its sigma. On 14
development runs with a comparable reference the angle was right to 0.14 deg RMS; it takes
minutes to settle and has
[passed its holdout](heading_trust_holdout_v2_results.md).

`gnss fuse --output-outage-vertical` (default off, road vehicles, needs `--output-lateral-constraint`)
lets the independent output filter take zero velocity across the direction of travel, up and down,
while neither a GNSS position nor a Doppler velocity has come for 2 s. It keeps the height from drifting: in outages of
180 s on 36 drives the median error fell from 3.1 to 0.7 m with `vehicle-attitude-outage`. With that preset it
[passed its check](outage_vertical_check.md); with `vehicle-attitude` it failed, because the
horizontal position got 8 % worse. The pitch gets no better. It works only after the pitch mounting angle is known
to 0.3 deg, which takes some minutes above 5 m/s; without that it does nothing. An accelerometer
bias that changes during the outage goes partly into the pitch. In no preset.

`gnss fuse --output-heading-hold` (default off) keeps the heading of the
independent output filter while the vehicle stands still, instead of
integrating the gyro, and measures the yaw gyro bias there. On 20 development
runs the heading P95 over all epochs fell by 28 % on average and by 4 % while
moving, but one Hong Kong run, unusable without it too, got clearly worse
([details](attitude_ppc_validation.md#heading-at-rest-gnss-fuse---output-heading-hold)).
It [passed its holdout](heading_hold_holdout_results.md) on five unused runs, so it is
recommended for road vehicles, together with `--output-lateral-constraint`; the
holdout also had `--heading-latch-direction-check` on.
Do not use it on a vehicle that is turned while it stands.

`gnss fuse --output-heading-hold-steady-rate` (default off) implies the option above and recognises a stop by 5 s of
constant yaw rate at a GNSS speed below 3 m/s, also when the gyro is noisy, its bias estimate is wrong or the Doppler velocity
is poor. On 74 development inputs the heading P95 over all epochs fell on 6 (one from 13.9 to 2.1 deg) and rose on 1
([details](attitude_ppc_validation.md#a-stop-test-that-does-not-need-the-gyro-bias---output-heading-hold-steady-rate)).
It has not been tested on a holdout ([rule](heading_hold_steady_holdout.md), data still missing) and is not part of `--preset vehicle-attitude`.

`gnss fuse --output-rest-level-covariance` (default off, needs `--independent-output-filter`) keeps the sigma of roll and pitch from growing with the length of a stop before the first
heading. Without it the attitude can tip over at the start
([details](attitude_ppc_validation.md#why-the-attitude-tips-over-at-a-start-gnss-fuse---output-rest-level-covariance)).
`--output-latch-turn-covariance` goes with it and turns the covariance of position and velocity with the first heading
([details](attitude_ppc_validation.md#the-first-heading-turns-the-vehicle-not-its-covariance-gnss-fuse---output-latch-turn-covariance)). `--output-latch-course-sigma 8` waits with that heading until the Doppler velocities
give a good course ([details](attitude_ppc_validation.md#waiting-for-a-good-first-heading-gnss-fuse---output-latch-course-sigma)). None of the three has been tested on a holdout.
`--outage-output 0.2` (default off, needs `--base`) also writes the position and attitude carried on by the IMU every 0.2 s where
nothing was written for more than 1 s, because the rover file has no epochs there or no base epoch fits. Without it `--out` and
`--attitude-csv` have a hole there. The rows look like the others; their attitude sigmas grow, but not as fast as the real error. All other rows stay the same.
`--output-outage-return 10` sets position and velocity of the output filter to the new
positions after an outage of 10 s or more, once they agree with their Doppler velocity
([details](attitude_ppc_validation.md#back-to-the-positions-after-an-outage-gnss-fuse---output-outage-return)).
`--output-rest-by-vibration` keeps the output filter from taking a start without GNSS for
a stand-still ([details](attitude_ppc_validation.md#starts-without-gnss-gnss-fuse---output-rest-by-vibration)).
With it, `--output-rest-overrides-speed` lets a steady IMU overrule a wrong own speed
([details](navi776_techniques.md#all-four-outage-options-together)); road vehicles only, tested on development data only.
`--output-gyro-noise-from-rest` measures the noise of the gyros while the car stands and uses it where it is above
that of `--imu-grade` ([details](navi776_techniques.md#all-four-outage-options-together)); development data only.
Their holdout ended [undecided](outage_options_holdout.md#result-undecided), so neither is part of the preset.

`gnss fuse --output-doppler-robust` (default off, needs `--independent-output-filter`) gives the output filter a Doppler velocity weighted by C/N0
that leaves out signals in disagreement, also in epochs without an RTK position. It implies `--output-latch-tilt-limit`, which takes roll and pitch for good to 3 deg when
the heading latches ([rule and first result](latch_tilt_limit_holdout.md); `--output-latch-tilt-sigma <deg>` sets another limit, `--output-latch-tilt-keep-correlations` keeps the correlations with the other states), returns to FIXED positions sooner after an outage, and tells a stand-still by the vibration when GNSS is lost for more than 2 s.
On 74 development inputs the position P95 fell on 30 and rose on 2, the heading P95 over all epochs fell on 9 and rose on 2; there is no holdout yet
([rule](doppler_robust_holdout.md), [details](attitude_ppc_validation.md#doppler-velocity-in-the-city-gnss-fuse---output-doppler-robust)).

`gnss fuse --output-doppler-label-check` (default off) is for a rover file whose
RINEX header labels signals as another band. It solves the Doppler velocity of the
independent output filter without the signals whose carrier phase contradicts their
code range; the RTK stream is unchanged. `gnss fuse` warns when a signal looks
mislabelled in at least half of its observations, and when the heading was never
aligned. Correcting the header is better if you can
([example](heading_trust_holdout_v2_results.md#two-drives-never-got-a-heading)).

`gnss fuse --output-prelatch-guard` (default off) keeps the position of the
independent output filter near the RTK position while there is neither a heading
nor a Doppler velocity. On 32 development inputs that never got a heading the median P95
position error fell from 559 to 15 m; on 52 that did, almost nothing changed
([details](attitude_ppc_validation.md#without-a-heading-gnss-fuse---output-prelatch-guard)).
Roll and pitch are usable then (median P95 1.1 deg), the heading is not. It has not been tested on a holdout.

`gnss fuse --output-heading-from-positions` (default off) implies the option above and
also takes the heading from the course between FIXED or FLOAT positions when there
is no Doppler. All 32 of those inputs then got a heading (median error 0.2 deg, P95
1.0 deg), and the median P95 position error fell to 8 m. With the Doppler removed from
56 others, the position P95 rose on 6
([details](attitude_ppc_validation.md#a-heading-from-positions-gnss-fuse---output-heading-from-positions)).
It has not been tested on a holdout.

`gnss fuse --navi776-tc --tc-velocity-check 2 --rtk-doppler-slip-mean` (both default off)
keeps the closed-loop INS velocity near the Doppler velocity and does not take an
acceleration for a cycle slip. Mostly for 1 Hz data and baselines over 1 km: on 56
development inputs the RTK position P95 fell on 34 and rose on 1, but wrong FIX rose on some:
add `--min-fix-satellites 4`, which cut them from 2.1 to 0.7 % of the epochs for 4 points of FIX
(measured before the RTK took the mean Doppler on its own for epochs more than 0.22 s apart;
[details](navi776_techniques.md#two-opt-ins-for-low-rate-data---tc-velocity-check-and---rtk-doppler-slip-mean)).

`gnss fuse --rtk-reseed-after-spp-gate` (default off) lets RTK return after a long outage with
`--navi776-tc`. A FLOAT over 150 m from the code position is rejected, but the filter keeps it and
moves it on with the IMU at every epoch, so it may be rejected for good. With the option the next epoch
starts from the code position. On 335 simulated tunnels that it changed, RTK came back on most, with more
wrong FIX and some worse exits ([details](navi776_techniques.md#rtk-after-a-long-outage---rtk-reseed-after-spp-gate)).
`--output-reseed-settle <s>` (default off, needs that option) gives the independent output filter, for the first seconds
after such a restart, the code position instead of an RTK position more than 6 m from it horizontally. The RTK
stream is unchanged ([details](navi776_techniques.md#uncertain-first-positions-after-the-restart---output-reseed-settle)).

`gnss fuse --output-float-covariance` (default off) gives the independent output filter
an estimated error of each FLOAT position instead of 0.1 m for all, and counts
positions close in time, above all at rest, as one. The RTK stream is unchanged. With
the three options above, the fused position P95 fell on 48 of 56 development inputs
and rose on 2 ([details](navi776_techniques.md#the-error-of-a-float-for-the-output-filter---output-float-covariance)).

`gnss fuse --output-doppler-sigma-from-imu` (default off) lowers the sigma of the Doppler
velocity in that filter to twice the scatter of Doppler less IMU over 5 s. The RTK stream
is unchanged. On top of the options above, the fused position P95 fell on 10 of 56
development inputs and rose on none
([details](navi776_techniques.md#the-sigma-of-the-doppler-velocity---output-doppler-sigma-from-imu)).

`gnss fuse --preset vehicle-attitude` sets the options from `--attitude-yaw-sigma-scaling` to the end of this section, except
`--output-doppler-label-check`, `--output-heading-hold-steady-rate`, `--output-latch-tilt-limit` (or `--output-latch-tilt-sigma <deg>`), `--output-rest-level-covariance`, `--output-latch-turn-covariance`, `--output-latch-course-sigma`, `--output-outage-return`, `--output-rest-by-vibration`, `--output-rest-overrides-speed`, `--output-gyro-noise-from-rest` and `--output-doppler-robust`, with the RTK options they were tested with, and needs `--base`. As a whole it
[passed a holdout](output_options_holdout_v2.md#result-pass) on 11 drives, which says nothing about a single option
([use and limits](imu_fusion.md#one-preset-for-road-vehicles---preset-vehicle-attitude)).
`gnss fuse --preset vehicle-attitude-outage` is that preset with nine of them for GNSS outages, tested on development data only
([use and limits](imu_fusion.md#with-tunnels---preset-vehicle-attitude-outage)).

`gnss fuse --heading-latch-direction-check` (default off) tells after the
heading latch whether the vehicle is reversing and then turns the heading by
180°. On 450 development starts it turned 1 forward one wrongly and 99 % of the
mirrored (reverse) ones rightly; it [failed its holdout](reverse_start_replay_holdout_v2_results.md),
finding 37 of 46 with no wrong turn, so do not rely on it.

`scripts/promo/render_attitude.py` turns the same two files into a video (3D
chase view with the heading-uncertainty fan, attitude indicator, compass and
error traces); its docstring has the commands for the repository's 40 s PPC
Tokyo run1 fixture.

### Antenna pointing (`gnss antenna-pointing`)

`gnss antenna-pointing --attitude attitude.csv --reference-csv reference.csv
--satellite J07 --visibility-csv vis.csv` turns the satellite direction (from
`gnss visibility --csv`, or a fixed `--target-azel AZ,EL`) into a steering
command in the vehicle frame with the estimated attitude, re-projects it
through the reference attitude and reports the angle to the satellite, the
main-lobe loss `12 (error / beamwidth)^2` dB (`--beamwidth-deg`, default 2.5;
capped at `--max-loss-db`, default 20) and the share of epochs inside the
half-power beam. It scores a second law without an attitude estimate next to
it: a level deck with the course over ground as heading, held below
`--min-speed`. That law uses the reference velocity unless
`--course-velocity-csv` gives the receiver's own (`gnss vel-d --out-csv`), and
takes a constant deck tilt and course offset from `--level-mount-rpy-deg`.
Both laws are scored on the same epochs: course known and yaw sigma below
10 deg. `--out-csv` writes the per-epoch commands, beam directions and errors.
The antenna is simulated (rigid, no latency or slew limit). Results on the six
PPC runs are in [Attitude on the PPC runs](attitude_ppc_validation.md);
`scripts/promo/render_antenna_pointing.py` draws the video.

### Float-fix distance in `.pos` (`--pos-fix-diagnostics`)

`gnss live --pos-fix-diagnostics`, `gnss solve --pos-fix-diagnostics` and
`gnss replay --pos-fix-diagnostics` (default off; with it off the `.pos` is
byte-identical to earlier releases, and it requires `--format pos`) append two
columns after every other column (after `DiffAge(s)` when `--pos-uncertainty`
is also on) and declare them in the `% GPS_Week ...` header:

| Column | Meaning |
| --- | --- |
| `FloatFixH(m)` | horizontal distance, in the local ENU frame at the FIXED position, between the epoch's FLOAT position (computed before ambiguity resolution) and the FIXED position |
| `FloatFixU(m)` | absolute vertical difference between the same two positions |

Both are `nan` on every row that is not `FIXED` (FLOAT, SPP and fallback rows).
The float position is recorded read-only next to the solution
(`PositionSolution::rtk_float_position_ecef`); no filter state, position,
status or covariance changes, and every other column is byte-identical to a run
without the flag. Existing column positions do not move, so index-based
readers and `Solution::loadFromFile` keep working.

#### `gnss solve`: only for the RTK epoch's own fixed position

`gnss solve` post-processes the RTK epochs before writing them, so the value is
defined against the **written** row: the distance between the epoch's FLOAT
position and the position written in that row, reported only when the written
status is `FIXED` **and** the written position is still the RTK epoch's own
fixed position. Otherwise both columns are `nan`. `gnss solve` records the
position of every epoch that `RTKProcessor` returned as `FIXED` (read-only,
before any post-processing) and compares the written row with it bit for bit
at write time, so the rule holds for every step below without per-step
bookkeeping. Every non-`FIXED` row is `nan`. Post-processing that changes what
is written for an RTK `FIXED` epoch:

| Step | What it does to a `FIXED` epoch | Written |
| --- | --- | --- |
| `--demote-fixed-status-*`, `--fix-recovery`, the realtime integrity gate | demotes the status to `FLOAT` | `FLOAT` row, `nan` |
| library fixed-quality gate (when enabled by a preset or option) | demotes to `FLOAT`, or can promote an epoch to `FIXED` at another candidate position | `FLOAT` row, or a `FIXED` row that is not the RTK epoch's own fixed position: `nan` |
| kinematic post-filter (on by default), height-step jump | drops the epoch, or replaces it with a propagated `FLOAT` continuity row | no row, or `FLOAT` row with `nan` |
| non-FIX drift, SPP height-step, FLOAT bridge-tail and FIXED bridge-burst guards | remove rows; they never edit a kept row | no row |
| `--safe-availability-fallback` re-insertion of removed epochs | re-inserts the epoch as `SPP` / `PROPAGATED` | `nan` |

The SPP / continuity / propagated fallbacks that replace a rejected non-`FIXED`
solution only ever produce non-`FIXED` rows, so they are `nan` too. A written
`FIXED` row whose position differs from the RTK epoch's own, or whose epoch
carried no float reference, is `nan` as well (the `fix diagnostics:` line
counts them as `nan_modified_fixed_rows` and `nan_no_float_reference_rows`);
neither occurs in the runs below.

Measured (flag on, `--mode kinematic --preset low-cost`, RINEX, develop
`36f05743` plus this option; `gnss solve` prints a `fix diagnostics:` summary
line with these counts):

| Run | RTK `FIXED` epochs | written `FIXED` rows | finite | `FIXED` rows with `nan` | `FIXED` epochs without a row |
| --- | ---: | ---: | ---: | ---: | ---: |
| PPC tokyo run1 | 8,432 | 8,271 | 8,271 | 0 | 161 |
| PPC tokyo run2 | 7,204 | 7,141 | 7,141 | 0 | 63 |
| PPC tokyo run3 | 11,115 | 10,960 | 10,960 | 0 | 155 |
| PPC nagoya run1 | 4,853 | 4,829 | 4,829 | 0 | 24 |
| PPC nagoya run2 | 4,580 | 4,544 | 4,544 | 0 | 36 |
| PPC nagoya run3 | 2,343 | 2,209 | 2,209 | 0 | 134 |

On tokyo run1 all 161 missing epochs are removed by the kinematic post-filter's
height-step drop (with `--no-kinematic-post-filter` all 8,432 are written, each
with finite columns). With the demotion options (`--demote-fixed-status-nis-per-obs 2
--demote-fixed-status-max-ratio 4`) demoted epochs are written as `FLOAT` with
`nan`; in a 5,000-epoch run every written `FIXED` row is still finite. So with these settings the
`nan` on a `FIXED` epoch always means "the row is not `FIXED` any more" and a
written `FIXED` row always has a value. The float position is the epoch's own
float solution, so the same caveats as for `gnss live` apply.

`gnss replay` writes the RTK epoch result directly (no post-processing), so it
uses the `gnss live` definition: finite exactly on `FIXED` rows.

Measured separation with `gnss solve` (descriptive, seen data; nothing was
tuned on it and no threshold is recommended): AUROC of `FloatFixH` alone for a
wrong FIX (FIXED with 3D error > 0.5 m against `reference.csv`, nearest epoch
within 0.25 s) against a correct FIX, `gnss solve --mode kinematic --preset
low-cost`, RINEX inputs, written `FIXED` rows (all finite):

| Run | scored `FIXED` rows | wrong FIX | AUROC `FloatFixH` |
| --- | ---: | ---: | ---: |
| PPC tokyo run1 | 8,271 | 494 | 0.76 |
| PPC tokyo run2 | 7,141 | 67 | 0.88 |
| PPC tokyo run3 | 10,960 | 191 | 0.84 |
| PPC nagoya run1 | 4,829 | 245 | 0.84 |
| PPC nagoya run2 | 4,544 | 64 | 0.98 |
| PPC nagoya run3 | 2,209 | 219 | 0.78 |

Pooled 0.82 (36,674 correct, 1,280 wrong). These are the same six PPC runs the
option was examined on, so the numbers are not a held-out result, and they do
not by themselves transfer to other receivers or environments. The `gnss live`
table above uses RTCM replays and a different fix set, so the two are not
directly comparable.

This is a **diagnostic, not an integrity bound**: it is a number to threshold or
log, not a certified protection level, and it carries no unit of probability. A
large value means the integer solution moved the position far from what the
float filter believed, which is more common on wrong fixes, but a small value
does not make a fix correct.

Measured separation (descriptive, seen data; nothing was tuned on it and no
threshold is recommended): AUROC of `FloatFixH` alone for a wrong FIX (FIXED
with 3D error > 0.5 m against `reference.csv`, nearest epoch within 0.25 s)
against a correct FIX, `gnss live --preset low-cost`, multi-GNSS RTCM replay,
one run each:

| Run | FIXED epochs | wrong FIX | AUROC `FloatFixH` |
| --- | ---: | ---: | ---: |
| UrbanNav Odaiba (Trimble) | 7687 | 78 | 0.81 |
| UrbanNav Odaiba (u-blox) | 2580 | 574 | 0.74 |
| UrbanNav Shinjuku (Trimble) | 13963 | 1687 | 0.73 |
| UrbanNav Shinjuku (u-blox) | 5043 | 276 | 0.75 |
| PPC tokyo run1 | 7884 | 247 | 0.80 |
| PPC tokyo run2 | 7142 | 141 | 0.90 |
| PPC tokyo run3 | 9897 | 274 | 0.84 |
| PPC nagoya run1 | 5252 | 137 | 0.77 |
| PPC nagoya run2 | 4321 | 52 | 0.95 |
| PPC nagoya run3 | 1964 | 72 | 0.78 |

Pooled: UrbanNav Tokyo 0.78, PPC 0.83. The AUROC is a ranking statistic over this data, with no threshold and no
false-alarm rate. Per run the median `FloatFixH` is 2 to 8 mm for a correct FIX
and 1 to 59 cm for a wrong FIX, and the two distributions overlap. Provenance:
develop `e35583e1` plus this option; the four UrbanNav Tokyo runs (Odaiba and
Shinjuku, Trimble and u-blox, Applanix `reference.csv`, base ECEF
`-3961904.9530 3348993.7578 3698211.7553`) and the six PPC runs (Tokyo and
Nagoya runs 1 to 3, PPC `reference.csv`, `base.nav`), all replayed as
multi-GNSS RTCM MSM streams re-encoded from the RINEX observations. These are
the same data the option was examined on, so they are not a held-out result and
they do not by themselves transfer to other receivers or environments.

### Broadcast ephemeris selection among same-toe copies

Merged RINEX navigation files and multi-stream RTCM carry more than one copy of
a broadcast record with the same toe: for Galileo an I/NAV and an F/NAV copy
(their `af0` differs by decimetres, because the clocks reference E5b/E1 and
E5a/E1). `NavigationData::getEphemeris()` takes the first record of the
smallest age, so the copy used depended on the order in which the records
were added (RINEX load, `gnss live` merge, RTCM decode, copy). Each satellite's
records are now kept in a fixed total order: toe, then, for Galileo only, I/NAV
(data-source bit 9) before records without it, then `data_source_code`, `iode`,
`iodc`, `toc`, `af0`, `af1`, `af2` and the remaining fields. A same-toe Galileo
I/NAV record is therefore always selected over its F/NAV copy; a lone F/NAV
record is still used (nothing is filtered), and non-Galileo ties are resolved by
the same order instead of by insertion order. The `.pos` of `gnss solve`,
`gnss live` and `gnss ppp` no longer changes when the navigation records are
permuted. `GNSS_PPP_GAL_INAV` and `setGalileoEphemerisSource` are unchanged.

### Satellite health rule

`gnss spp`, `gnss ppp` and the FGO tools exclude a satellite whose broadcast
ephemeris is flagged unhealthy. They share one rule,
`libgnss::ephemerisHealthy()` (`core/navigation.hpp`): the full health word must
be zero, except that QZSS masks bit 0 (the L6 health bit, which does not affect
L1/L2/L5), as RTKLIB `satexclude()` does. There is no GLONASS special case and no
URA/variance rule. `Ephemeris::health` is `uint16_t` and every reader (RINEX
2/3/4, RTCM 1019/1020/1042/1044/1045/1046, `gnss convert`) stores the whole word.
It used to be `uint8_t`, which wrapped a Galileo E5b health word with only bit 8
set (256) to 0 and made that satellite look healthy.

RTK (`gnss solve`, `gnss live`, `gnss replay`) does **not** apply this rule; it
uses a satellite whatever its health flag. Applying it was checked under a
contract frozen before the run (2026-10-13) and was No-Go. On the UrbanNav Tokyo
merged `base.nav`, the BDS-3 satellites C18, C23 and C24 are flagged health=1
all day (they were in test at the time), and one of them was in the double
differences on 44 to 76 % of the epochs of the four Shinjuku and Odaiba runs.
Excluding them, pooled over the four runs with `--preset low-cost`, moved
FIXED epochs with a 3D error above 0.5 m from 7.47 % to 7.58 % of FIXED in
`gnss solve` and from 6.35 % to 9.50 % in multi-GNSS `gnss live` (limit +1.0
point), so the rule is not applied. On the six PPC runs and HK Medium-Urban-1 no
unhealthy satellite is observed by both receivers and the rule would change
nothing. If your navigation data carries ephemerides that are unhealthy because
they are wrong (rather than flagged during a test campaign), RTK will still use
them.

### RTCM SSR conversion (`--ssr-rtcm-profile`)

`gnss ppp --ssr-rtcm` converts RTCM SSR orbit / clock / code-bias messages with
the RTCM 10403.3 conventions by default (`--ssr-rtcm-profile standard`;
`has-idd` is the same, the profile was first written for the Galileo HAS
Internet Data Distribution):

- each correction is applied to the broadcast ephemeris of its IODE (Galileo
  I/NAV), and ephemerides in an SSR file are merged in first;
- each orbit / clock update is held, with its rates and clock polynomial,
  until the next one of the satellite, at most 90 s;
- code biases are mapped from the RTCM SSR signal IDs (e.g. GPS 2 = L1 W,
  11 = L2 W) and their sign converted (RTCM biases are added to the
  observation); a GPS L2 P(Y) / Z-tracked code (C2W) takes the L2 W / L2 P
  bias and an L2C code the L2C one (until 2026-11-07 C2W took the L2C bias
  when a stream sent both, as HAS IDD and the 2024-02-12 JPL stream do);
- Galileo has a receiver clock of its own (since 2026-11-07; it used to share
  the GPS one, see
  [Galileo HAS support](galileo_has.md#validation-has-sis-kamakura-2025)).

`gnss ppp --realtime` takes no correction sample tagged after the epoch on any
SSR path (see [Real-time and post-processing modes](processing_modes.md)).
RTCM SSR files hold no reception time: with `--realtime`, `--ssr-latency <s>`
applies each update *s* seconds after its reference epoch, as a receiver
would get it.

`--ssr-rtcm-profile legacy` keeps the conversion used before 2026-11-07, for
comparison only. It evaluates the broadcast ephemeris nearest in time instead
of the correction's IODE, interpolates between samples (across an IODE change
as well), and keys code biases by their wire signal ID without the sign
conversion: wire ID 2 (L1 W) landed on L1 C/A and ID 11 (L2 W) on no signal.
On the cssrlib-data JPL GDGPS streams (GPS + Galileo, static, horizontal):

| Run | 10 min | 30 min | 60 min |
|---|---|---|---|
| Kamakura 2024-02-12 (orbit, clock, code and phase biases), legacy | 2.89 m | 2.12 m | 0.41 m |
| Kamakura 2024-02-12, standard, GPS receiver clock for Galileo | 0.11 m | 0.22 m | 0.11 m |
| Kamakura 2024-02-12, standard | 0.27 m | 0.33 m | 0.03 m |
| Kamakura 2025-08-21 (orbit and clock only), legacy | 1.01 m | 0.98 m | 0.36 m |
| Kamakura 2025-08-21, standard, GPS receiver clock for Galileo | 0.86 m | 0.52 m | 0.46 m |
| Kamakura 2025-08-21, standard | 0.51 m | 0.25 m | 0.06 m |

On 2024-02-12 the legacy ionosphere-free code residual of G02 sat at -6.3 m
and that of E15 at +3.4 m (first 15 min, relative to the other satellites);
with the standard conversion they are -0.25 / -0.19 m, and the corrected
satellite positions and clocks equal cssrlib's within 0.1 mm. cssrlib
(`test_ppprtcm.py`) reaches 0.05 / 0.06 m after one hour, below 0.2 m from
25 / 10 min. Most of the gap was in the Galileo part of the solution
(Galileo-only stayed at 0.4-0.6 m on 2025-08-21, GPS-only reached 0.10 m):
Galileo shared the GPS receiver clock. With a clock of its own libgnss++ ends
the hours at 0.03 / 0.06 m but converges later than cssrlib (below 0.2 m
from 38.6 / 42.1 min; 6.4 min on 2024-02-12 before the C2W bias change).

Satellites without an SSR correction still fall back to their broadcast orbit
and clock (cssrlib and RTKLIB drop them). Dropping them (the
`GNSS_PPP_REQUIRE_SSR_ORBIT` override) made the OBE4 HAS IDD hour worse
(0.014 -> 0.204 m after one hour, the satellites leave the solution during
correction gaps), so it is not the default.

### SSR URA in the PPP weights

When the SSR corrections carry a URA (RTCM 1061 / 1067 / 1244 / 1250 / 1262,
PPP-B2b message type 2, `ura_sigma_m=` in an `--ssr` CSV), `gnss ppp` adds
URA² to the **code** variance only. The URA describes an orbit / clock error
that changes slowly. The float ambiguity absorbs such an error in the phase, so
it is not white phase noise. Added to the phase variance, against about 15 mm of
ionosphere-free phase noise, it lets the code steer the solution (cssrlib does
not use the URA at all). There are two exceptions, each following its reference
implementation, where it also weights the phase:

- coherent MADOCA (`--madoca-l6`): MADOCALIB, with `stats-uraratio = 0.1`
  (0.1 URA² on code and phase);
- the CLAS OSR filter (`--clas-osr`): its own MRTKLIB-parity weighting.

Until 2026-11-07 every other SSR source added URA² to the phase as well.

- **PPP-B2b (Kamakura, URA 0.07-0.22 m):** the static runs took 41 min to stay
  below 0.2 m horizontal, against 16-18 min now ([PPP-B2b](bds_ppp_b2b.md)).
- **RTCM SSR:** no public sample carries URA (the JPL GDGPS streams of
  cssrlib-data send 1060 / 1243 orbit + clock, with or without biases, but no
  1061 / 1244). Adding a URA to every satellite of those streams for a test
  made the old weighting degrade the static results after one hour, while
  code-only weighting kept them close to the results without URA:

  | Run | No URA | URA 0.026 m, old | URA 0.222 m, old | URA 0.222 m, code only |
  |---|---|---|---|---|
  | 2025-08-21, legacy profile | 0.36 m | 0.55 m | 0.90 m | 0.43 m |
  | 2024-02-12, `--ssr-rtcm-profile has-idd` | 0.11 m | 0.12 m | 0.23 m | 0.10 m |

### RTK hold-fix fallback (known weakness)

After `min_hold_count` consecutive FIXED epochs (8 with `--preset low-cost`), an
epoch whose ambiguity resolution fails can still be written as FIXED by the
hold-fix fallback (`RTKProcessor::tryHoldFix`). It reuses the integers held from
the previous fix and rounds the float double difference of every pair that was not
held (a satellite that joined, or an ambiguity that was reset), without a ratio
test. It accepts the result if it lies within 1.0 m (0.1 m static) of the last fix,
and then holds the rounded integers as well. The ratio column of such a row shows
the configured threshold (3.0 with `--preset low-cost`), not a measured ratio.

This matters when satellites become usable one after another shortly after a fix,
which is what a cold start without a navigation file looks like. The ephemerides
then arrive from the rover's own subframes (`--ubx-nav`) or from the base stream.
A survey with a written plan fixed in advance measured this on three static 3DOM
logs (rover A 2025-06-04, rover B 2025-06-05 and 2025-06-06, MOCA base about 3.6 km
away, `gnss live --preset low-cost`). Each log was cold-started every 300 s for
30 min, 143 starts per arm. The arms differ only in how the ephemerides arrive:

| Ephemerides | FIXED epochs | FIXED > 0.5 m (3D) | Starts holding a 0.1–0.5 m FIX for ≥ 60 s |
|---|---:|---:|---:|
| `--nav-rinex` (all at the first epoch) | 256 512 | 0 | 0 |
| `--ubx-nav`, no navigation file | 253 313 | 2 241 (0.88 %) | 3 |
| Base stream, ephemeris messages round-robin over 30 s, no navigation file | 253 924 | 1 329 (0.52 %) | 3 |

In every episode a subset fix on 7 to 9 satellites came first. Galileo and GLONASS
satellites joined within seconds, the full-set ratio fell to 1.0–1.4, and the
hold-fix fallback kept the FIX on 83 to 100 % of the epochs while rounding 4 to 12
new pairs. The held position was 0.2 to 2.4 m off, for up to 30 min. In the
instrumented runs, every FIXED row whose ratio was exactly 3.0 was a hold-fix row
(6 429 of 6 429). Over all runs, 97 % (`--ubx-nav`) and 88 % (round-robin) of the
FIXED rows more than 0.1 m off had that ratio.

Two changes were checked, each under a plan frozen before the run.

Constraining only the held integers and leaving the new pairs float (2026-10-13)
was No-Go:

- It removed the held 0.1–0.5 m episodes with `--ubx-nav` (3 starts to 0, FIXED
  > 0.5 m 2 241 to 1 787) and improved `gnss solve` on PPC and UrbanNav (FIXED
  > 0.5 m 5.77 % to 3.95 % of FIXED).
- It also let the fallback run far more often (2.4 times in `gnss solve` and 3.2
  times in `gnss live` on PPC and UrbanNav), with few held pairs and many float
  ones. The round-robin arm went from 1 329 to 2 499 FIXED epochs > 0.5 m, and
  multi-GNSS `gnss live` on PPC and UrbanNav from 5.60 % to 7.69 % (before the
  [Doppler slip fix](realtime_stress.md#doppler-slip-test-and-time-shifted-base-epochs)),
  against a limit of +0.2 points.

The second change refuses the fallback whenever any current pair has no held
integer, so a pair that joined or was reset ends the held FIX instead of being
rounded (2026-10-14). It removed almost all wrong fixes of the cold-start survey,
but cost 6 to 8 % of the FIXED epochs on PPC and UrbanNav, most of them correct ones. The
plan kept at least 98 % of the FIXED epochs, so as the default it was No-Go. It is
offered as the opt-in `--hold-fix-unchanged-set` of `gnss solve`, `gnss live` and
`gnss replay` (`RTKConfig::hold_fix_unchanged_set_only`). Without the option every
tool is byte-identical to before. With it the output is byte-identical to the rule
that was measured:

| Run set (`--preset low-cost`) | Without the option | With `--hold-fix-unchanged-set` |
|---|---|---|
| Cold-start survey above, `--ubx-nav`: FIXED > 0.5 m / starts holding 0.1–0.5 m ≥ 60 s | 2 241 / 3 | 16 / 0 |
| Same, round-robin ephemerides from the base | 1 329 / 3 | 53 / 0 |
| Same, `--nav-rinex` | 0 / 0 | 0 / 0 |
| `gnss solve`, PPC 6 runs + UrbanNav Tokyo 4 runs: FIXED > 0.5 m / FIXED | 4 074 / 70 574 (5.77 %) | 2 026 / 65 293 (3.10 %) |
| Multi-GNSS `gnss live`, PPC 2 + UrbanNav Tokyo 4: FIXED > 0.5 m / FIXED | 1 630 / 39 771 (4.10 %) | 1 555 / 37 407 (4.16 %) |
| Held-out check (3DOM rover B 2025-06-07 and 2025-06-08, not used before, 86 cold starts per arm): FIXED > 0.5 m, `--nav-rinex` / `--ubx-nav` / round-robin | 2 / 26 / 1 828 | 0 / 26 / 50 |

- **FIXED epochs kept with the option:**
  - 99.7 to 99.9 % in the survey arms;
  - 99.65 to 99.92 % on the held-out logs;
  - 92.5 % in `gnss solve` and 94.1 % in `gnss live` on PPC and UrbanNav (correct
    FIXED epochs −4.9 % and −6.0 %).
- **In `gnss live` the option removed few wrong fixes:** 1 630 to 1 555, so the
  share of wrong FIXED epochs rose slightly (4.10 to 4.16 %). The `gnss live` row
  was measured after the
  [Doppler slip fix](realtime_stress.md#doppler-slip-test-and-time-shifted-base-epochs)
  of 2026-10-15.
- **On the held-out logs the gain rests on few starts:**
  - One round-robin start accounts for 1 778 of the 1 828 wrong FIXED epochs. It
    held a fix 0.9 to 1.5 m off from a hold-fix row; with the option those 2 s
    were FLOAT, and the next fix was correct (0.03 m, ratio 3.4).
  - One `--nav-rinex` start had the only held 0.1–0.5 m episode (451 s).
  - The 26 wrong FIXED epochs of `--ubx-nav` were the same with and without the
    option.

A third rule, also opt-in, refuses the fallback when too few current pairs carry a
held integer: `--hold-fix-min-matched-pairs <n>` of `gnss solve`, `gnss live` and
`gnss replay` (`RTKConfig::hold_fix_min_matched_pairs`, reject reason
`matched_pairs_below_min`). The default 4 is the floor the fallback always had, so
without the option every tool is byte-identical to before.

It comes from a survey on urban data this project had not used before
(2026-10-14):

- 11 SmartPNT-POS vehicle runs in Wuhan and Shanghai, with a GNSS/INS reference at
  the antenna.
- 2 TEX-CUP days in Austin, with an iXblue GNSS/INS reference.
- Before any data was read, a fixed rule split them into development runs (6 + 1)
  and check runs (5 + 1).

With `gnss solve --preset low-cost`, the development runs showed:

- 3.73 % of the scored FIXED epochs were more than 0.5 m (3D) off.
- 31 % of those were hold-fix rows. Hold-fix rows were wrong 26 % of the time,
  against 2.7 % for fixes from ambiguity resolution.
- The wrong hold-fix rows held few pairs: median 14, against 24 for correct ones.
- Almost all of the wrong hold-fix rows had every candidate pair held, so
  `--hold-fix-unchanged-set` does not refuse them directly.

The minimum n = 12 was chosen on the development runs by a rule written down before
the scan. The rule keeps at least 98 % of the correct fixes, then takes the fewest
wrong ones. The value was then measured once on the check runs under a frozen plan.
Each cell is FIXED > 0.5 m / scored FIXED:

| Run set (`--preset low-cost`) | Without the options | `--hold-fix-min-matched-pairs 12` | `--hold-fix-unchanged-set` |
|---|---|---|---|
| Urban development runs (SmartPNT 6, TEX-CUP 2019-05-09) | 1 015 / 27 213 (3.73 %) | 696 / 26 801 (2.60 %) | 651 / 25 273 (2.58 %) |
| Urban check runs (SmartPNT 5, TEX-CUP 2019-05-12), scored once | 533 / 31 510 (1.69 %) | 331 / 30 845 (1.07 %) | 330 / 29 876 (1.10 %) |
| `gnss solve`, PPC 6 runs + UrbanNav Tokyo 4 runs | 4 074 / 70 574 (5.77 %) | 1 972 / 69 112 (2.85 %) | 2 026 / 65 293 (3.10 %) |
| Multi-GNSS `gnss live`, PPC 2 + UrbanNav Tokyo 4 | 1 630 / 39 771 (4.10 %) | 1 550 / 38 926 (3.98 %) | 1 555 / 37 407 (4.16 %) |

- **Correct FIXED epochs kept**, in the order development runs, check runs,
  `gnss solve` on PPC and UrbanNav, `gnss live` on PPC and UrbanNav:
  - with `--hold-fix-min-matched-pairs 12`: 99.6 %, 98.5 %, 101.0 % and 98.0 %;
  - with `--hold-fix-unchanged-set`: 94.0 %, 95.4 %, 95.1 % and 94.0 %.
- **On the check runs the gain rests on one run.**
  - TEX-CUP 2019-05-12 went from 221 to 19 wrong FIXED epochs; a 200-epoch wrong
    episode was replaced by correct fixes.
  - Four of the five SmartPNT check runs were unchanged.
  - On the fifth (Data12) the wrong count stayed at 186, and 4.8 % of its correct
    FIXED epochs were lost.
- **The PPC and UrbanNav rows were not used to choose n.** They had been used for
  the earlier hold-fix decisions above. The `gnss live` row was measured after the
  [Doppler slip fix](realtime_stress.md#doppler-slip-test-and-time-shifted-base-epochs)
  of 2026-10-15, which changed only UrbanNav Odaiba with the u-blox receiver.
- **Not measured:** the cold-start survey, where `--hold-fix-unchanged-set` is the
  measured option, and the two options together.
- **Scoring of the urban data:**
  - FIXED epochs are matched to the reference within 0.01 s.
  - Epochs whose reference 3D sigma exceeds 0.10 m are not scored.
  - The datasets are SmartPNT-POS (Zhu et al., IEEE Transactions on Instrumentation
    and Measurement, 2024, doi:10.1109/TIM.2024.3488156) and TEX-CUP (Narula et al.,
    IEEE/ION PLANS 2020, arXiv:2005.00709).

Until the default changes:

- Give `gnss live` a navigation file (`--nav-rinex`, for example the IGS BRDC of
  the day) when you can, also together with `--ubx-nav`.
- When post-processing a drive with `gnss solve --preset low-cost`, add
  `--hold-fix-min-matched-pairs 12`. On the runs above it removed a third to a half
  of the wrong FIXED epochs and kept 98 to 101 % of the correct ones. In `gnss live`
  the gain was smaller.
- Use `--hold-fix-unchanged-set` when you prefer fewer wrong fixes to more fixes,
  in particular on a cold start without a navigation file.
- Without either option, treat a FIXED row whose ratio equals the ratio threshold
  as held, not validated.

### New DD pairs in the RTK hold fix (`--hold-fix-new-pair-tolerance`)

Opt-in in `gnss solve`, `gnss live` and `gnss replay`
(`RTKConfig::hold_fix_new_pair_tolerance_cycles`, default `0` = off, output
byte-identical). The fallback above rounds the float of every pair that has no held
integer, however far from an integer it is, and then holds the result. Many wrong
hold fixes start that way: on UrbanNav Shinjuku (Trimble, TOW 282352.8) 4 of 8 pairs
were rounded, and the next 19 s were 0.7-1.1 m off.

With `--hold-fix-new-pair-tolerance 0.15` the float of a new pair is first
conditioned on the held integers. The pair joins only if it is then within 0.15
cycles of an integer, with a sigma of at most 0.10 (2/3 of the option). Otherwise it
is left out; the epoch is still fixed with the held pairs.

6 PPC, 4 UrbanNav Tokyo and 11 urban SmartPNT-POS runs, all with
`--min-fix-satellites 5 --max-fixed-carrier-track 0.3`; wrong = 3D error > 0.5 m:

| Setup | wrong FIX epochs | correct FIX epochs |
|---|---|---|
| `gnss solve --preset odaiba` + NIS hold check, 21 runs | 736 to 631 | 103868 to 109290 (+5.2 %) |
| the same without the NIS hold check, 21 runs | 709 to 756 | 105101 to 109582 (+4.3 %) |
| the same with it and LOD2 map weights, PPC and UrbanNav | 286 to 330 | 64363 to 65368 (+1.6 %) |
| `gnss live --preset low-cost`, 21 runs | 560 to 570 | 102542 to 104404 (+1.8 %) |
| the same, adding the NIS hold check too | 560 to 531 | 102542 to 104210 (+1.6 %) |
| the same, adding only the NIS hold check | 560 to 623 | 102542 to 103300 (+0.7 %) |

NIS hold check: `--hold-fix-max-update-nis-per-obs 5 --hold-fix-update-nis-min-epochs 5`,
in all three tools ([origin](rtk_hold_fix_nis.md)). The second row is an offline replay of the carrier-track check.

- **It is a gain in correct FIX, not in integrity.** They rise in each data
  set of the first four rows. Wrong FIX fall clearly only in the first row, and about 90 of
  those 105 epochs are one stretch of nagoya/run1; with the map they rise by 44,
  mostly 0.5-0.75 m off.
- **In `gnss live`, use both or neither.** The NIS hold check alone keeps a hold
  1.7 m off on nagoya/run1 for 14 s longer (+72 wrong FIX epochs); with the new-pair
  rule that hold does not happen. The check costs FIX on the 1 Hz SmartPNT-POS runs:
  with both, correct FIX there fall by 1.0 %, on Data16 by 22 %. The
  [misfit reset](#a-fix-that-does-not-come-back-after-the-nis-hold-check-hold-fix-misfit-reset-epochs)
  wins most of that back.
- Single runs can lose: in the first row 15 of 21 gain correct FIX and 5 lose some,
  Odaiba Trimble most (-2.7 %).
- The value hardly matters: 0.10, 0.15, 0.20 and 0.30 give 632, 631, 631 and 634
  wrong FIX in the first row, and +4.7 to +5.2 % correct ones.
- **`gnss live --preset low-cost-urban`** is `low-cost` with `--min-fix-satellites 5`,
  `--max-fixed-carrier-track 0.3`, this option at 0.15, the NIS hold check,
  `--hold-fix-misfit-reset-epochs 5` and `--hold-fix-update-nis-max-phase-fit 0.9`. An option given beside it wins. `gnss solve` and `gnss replay` do not have it.
- All these runs had been looked at before. On unused data (GICI, Shanghai, 10 Hz, 8 runs;
  [frozen holdout](gici_hold_fix_holdout.md)) all three options together passed in
  `gnss live`: wrong FIX rate 3.23 to 1.95 %, correct FIX +3.2 %. In `gnss solve` they
  did not: 4.97 to 3.27 % and +1.8 % pooled, but one run kept only 85 % of its correct
  FIX.

### A FIX that does not come back after the NIS hold check (`--hold-fix-misfit-reset-epochs`)

Opt-in in `gnss solve`, `gnss live` and `gnss replay`
(`RTKConfig::hold_fix_misfit_reset_epochs`, default `0` = off, output byte-identical).
It needs the new-pair tolerance and the NIS hold check above.

The new-pair rule leaves out a pair that is not near an integer, but its float stays in
the filter. On SmartPNT-POS Data16 G16 stayed 0.45 cycles off for 750 s with a sigma of
0.01, which kept the LAMBDA ratio of the whole set at 1.05. The epochs were fixed by the
hold all that time, correctly. Then the NIS check ended the hold, and without it no FIX
was possible for 9 minutes, with a float 0.1-0.4 m off.

With `--hold-fix-misfit-reset-epochs 5`, the epoch in which the NIS check ends a hold also
re-initializes, as after a cycle slip, each ambiguity whose pair the last 5 or more hold
fixes left out although its sigma was small enough. Correct / wrong FIX epochs with the
three options of the preset, without and with this one:

| Data | `gnss live --preset low-cost` | `gnss solve --preset odaiba` |
|---|---|---|
| SmartPNT-POS, 11 runs, 1 Hz | 40915 / 288 to 41434 / 288 | 45539 / 257 to 45554 / 257 |
| PPC and UrbanNav, 10 runs, 5-10 Hz | 63295 / 243 to 63416 / 243 | 63751 / 374 to 63855 / 382 |
| GICI, 8 runs, 10 Hz | 49572 / 985 to 50284 / 986 | 46848 / 1584 to 47760 / 1584 |

- On Data16, `gnss live` goes from 2061 to 2570 correct FIX epochs; 2649 without the
  preset's options.
- **Nothing is reset while the hold lasts.** That was tried first, after 5 misfits in a
  row: better in `gnss live`, but in `gnss solve` wrong FIX on PPC and UrbanNav
  rose from 374 to 622 epochs. Several misfits at once are also the sign of a wrong hold, and
  resetting them removed the evidence.
- The rule was made and chosen on the first two data sets. GICI was only run afterwards,
  but it had been used for the other options, so this is no frozen holdout.

### A right hold that the NIS check ends (`--hold-fix-update-nis-max-phase-fit`)

Opt-in in `gnss solve` ([origin](rtk_hold_fix_phase_fit.md)) and `gnss live`, at 0.9 part of
`gnss live --preset low-cost-urban` (figures elsewhere in these docs are without it;
`RTKConfig::hold_fix_update_nis_max_phase_fit`, default `0` = off, output byte-identical).
A high NIS says that hold and observations disagree, not which of them is wrong. On
SmartPNT-POS Data16 a few cycle slips raised it to 30 at TOW 375766. The hold, 4-10 cm from
the reference, was ended, and with a LAMBDA ratio near 1 no FIX came back for five minutes.

With this option the hold goes on if its position fits the carrier phases: the mean cosine of
the phase residuals, without integers, over at least 10 pairs is at least the given value.
Two things are new, for use with the other options of that preset:

- With `--hold-fix-update-nis-min-epochs` above 1 the mean of the fit since the hold was first
  spared counts. On Data16 one epoch of 0.899 after eight of 0.90-0.94 ended the hold otherwise.
- `--hold-fix-misfit-reset-epochs` acts on a spared hold too, so the ambiguity that raised the
  NIS starts again while the FIX goes on.

**Use 0.9, not the 0.5 of the origin.** Of the holds the check ended on 29 urban runs
(`gnss live` and `gnss solve`, reference known), by their phase fit:

| Phase fit | holds ended | within 0.2 m | more than 0.5 m off |
|---|---|---|---|
| 0.9 and more | 73 | 69 | 0 |
| less, or fewer than 10 pairs | 121 | 66 | 14 |

At 0.5 a hold 0.37 m off is spared on Tokyo run 2, and on GICI 3.2 `gnss solve` gets 454
wrong FIX epochs more (both seen before the mean was added). Correct FIX epochs, and wrong ones (> 0.5 m) that the reference does not
[explain](reference_phase_check.md), with all other options of `low-cost-urban`:

| 29 runs | `gnss live --preset low-cost` | `gnss solve --preset odaiba` |
|---|---|---|
| without | 161667 / 374 | 157698 / 499 |
| 0.85 | 162770 / 374 | 160816 / 495 |
| **0.9** | **162671 / 374** | **159044 / 495** |
| 0.95 | 161679 / 374 | 158160 / 499 |

- `gnss live`: no run loses. Data16 goes from 2876 to 3183, against 3185 without the preset's
  options.
- `gnss solve`: GICI 4.1 loses 2.8 % at 0.9 and gains 5 % at 0.85; GICI 3.3 gets 2 wrong epochs.
- Rule and value were chosen on these runs. A [frozen holdout](smartpnt_phase_fit_holdout.md) on
  five unused recordings was undecided: the check acted once, with no effect on wrong FIX.

### RTK fixes from few satellites

An ambiguity-resolution FIX can rest on very few double differences.
`--min-fix-satellites <k>` of `gnss solve`, `gnss live` and `gnss replay`
(`RTKConfig::min_fix_satellites`, reject reason `fixed_satellites_below_min`)
refuses such a fix:

- It applies to every ambiguity-resolution FIX: full set, subset, and the WL/NL
  fallback. The fix is refused when its fixed set has fewer than k non-reference
  satellites. All frequencies of a satellite count once.
- A refused epoch stays FLOAT unless the hold-fix fallback applies. That path has
  its own floor, `--hold-fix-min-matched-pairs`.
- The WL/NL fallback always needed 3 resolved satellites; with the option it needs
  k.
- The default 0 disables the check, so without the option every tool is
  byte-identical to before.

It comes from the urban development runs above, with
`gnss solve --preset low-cost --hold-fix-min-matched-pairs 12`:

- Full-set ambiguity resolution gave 76.6 % of the FIXED epochs more than 0.5 m
  (3D) off. Subsets gave 18.5 % and the hold-fix fallback 4.9 %.
- The smaller the fixed set of an ambiguity-resolution FIX, the more often it was
  wrong:

  | Non-reference satellites in the fixed set | 2 | 3 | 4 | 15 or more |
  |---|---:|---:|---:|---:|
  | Wrong | 32.0 % | 16.1 % | 9.1 % | 0.2 % |

k = 4 was chosen on the development runs by a rule written down before the scan:

1. Keep at least 95 % of the correct fixes.
2. Take the fewest wrong ones. Within 5 % of that, prefer the smaller k.
3. No run may get more than 5 wrong FIXED epochs worse.

The value was then measured once on held-out data under a frozen plan. All rows use
`--preset low-cost --hold-fix-min-matched-pairs 12`. Each cell is FIXED > 0.5 m /
scored FIXED:

| Run set | Without the option | `--min-fix-satellites 4` | Correct FIXED epochs kept |
|---|---|---|---|
| Urban development runs (SmartPNT 6, TEX-CUP 2019-05-09) | 696 / 26 801 (2.60 %) | 355 / 25 636 (1.38 %) | 96.8 % |
| Held-out GREAT-WHU run (Wuhan, 2020-12-16), scored once | 43 / 8 724 (0.49 %) | 14 / 8 663 (0.16 %) | 99.6 % |
| Held-out urban check runs (SmartPNT 5, TEX-CUP 2019-05-12), scored once with k | 331 / 30 845 (1.07 %) | 127 / 29 705 (0.43 %) | 96.9 % |
| `gnss solve`, PPC 6 runs + UrbanNav Tokyo 4 runs | 1 972 / 69 112 (2.85 %) | 806 / 66 336 (1.22 %) | 97.6 % |
| Multi-GNSS `gnss live`, PPC 2 + UrbanNav Tokyo 4 | 1 550 / 38 926 (3.98 %) | 518 / 36 447 (1.42 %) | 96.1 % |

- **The held-out rows together:**
  - 374 / 39 569 (0.95 %) went to 141 / 38 368 (0.37 %), keeping 97.5 % of the
    correct FIXED epochs.
  - Every run with FIXED epochs had fewer wrong ones.
  - The lowest share of correct FIXED epochs kept was 93.7 % (TEX-CUP
    2019-05-12).
- **`gnss live` kept 93.7 to 99.7 % per run.** Before the
  [Doppler slip fix](realtime_stress.md#doppler-slip-test-and-time-shifted-base-epochs)
  of 2026-10-15, UrbanNav Odaiba with the u-blox receiver lost 39.5 %: false slips
  had left few satellites in its fixed sets. After the fix it went from 43 / 3 456
  to 8 / 3 253 and kept 95.1 %. The `gnss live` row above was measured after the
  fix.
- **Only one of the three GREAT-WHU sessions counted.**
  - The 2021-10-13 session, which its authors describe as a GNSS challenge, never
    reached FIX, with or without the option. It was 1.6 to 19.7 km from the base.
  - The 2021-10-12 session was excluded by the frozen rule. Its reference file
    does not say which point it describes, and the drive turned too little to
    locate that point from the data.
  - Scored outside the plan with the IMU lever arm from that session's
    configuration, the 2021-10-12 session went from 2 / 835 to 1 / 825 (98.9 % of
    the correct FIXED epochs kept).
- **The SmartPNT and TEX-CUP check runs had been opened once before**, to measure
  `--hold-fix-min-matched-pairs 12`. k was never run on them before this
  measurement and they were not used to choose it.
- **The PPC and UrbanNav rows were not used to choose k.**
- **Without `--hold-fix-min-matched-pairs 12`** (development runs only), k = 4 took
  `--preset low-cost` from 1 015 / 27 213 (3.73 %) to 442 / 26 227 (1.69 %),
  keeping 98.4 % of the correct FIXED epochs.
- **Not measured:** cold starts.
- **Scoring of the GREAT-WHU run:**
  - Same definitions as the SmartPNT-POS and TEX-CUP runs above.
  - The reference is at the GNSS antenna, as its file name (`...toGNSS`) says. A
    lever-arm fit on the fixes of `--preset low-cost` agreed within 5 mm.
  - The data are the sample data of the GREAT-PVT and GREAT-MSF repositories (GREAT
    group, Wuhan University).

When post-processing a drive with
`gnss solve --preset low-cost --hold-fix-min-matched-pairs 12`, add
`--min-fix-satellites 4` if you prefer fewer wrong fixes to a few more fixes. On the
run sets above it removed 49 to 67 % of the remaining wrong FIXED epochs and kept
96.1 to 99.6 % of the correct ones. Check its cost on your own receiver.

## Docker

The repo also ships a multi-stage `Dockerfile`. The runtime image installs:

- the `gnss` dispatcher on `PATH`
- native CLI binaries under `/opt/libgnsspp/bin`
- the `libgnsspp` Python package via `PYTHONPATH`

The default entrypoint is `gnss`, so container invocations look like:

```bash
docker run --rm -it -v "$PWD:/workspace" libgnsspp:latest --help
docker run --rm -it -v "$PWD:/workspace" libgnsspp:latest ppp --help
docker run --rm -it -p 8085:8085 -v "$PWD:/workspace" libgnsspp:latest web --host 0.0.0.0 --port 8085 --root /workspace
docker compose up gnss-web
```

## Python

Python bindings expose:

- RINEX header and epoch inspection
- `.pos` loading and solution statistics
- coordinate conversion helpers
- file-based `SPP`, `PPP`, and `RTK` solve helpers
- read-only artifact helpers under `libgnsspp.artifacts`:
  `load_summary()`, `summary_schema()`, `load_pos()`, and `pos_stats()`

## ROS2

The ROS2 playback node publishes `.pos` files as:

- `sensor_msgs/NavSatFix`
- `geometry_msgs/PoseStamped`
- `nav_msgs/Path`
- solution status and satellite-count telemetry

## Local web UI

`gnss web` is a local visualization layer for existing artifacts, including field report summaries and Markdown previews, live, moving-base, PPC, and PPP-product sign-off summaries, artifact bundles, moving-base history charts, commercial receiver side-by-side metrics, next debug commands, and direct links to summary, plot, product, comparison CSV/PNG, match CSV, and provenance files.

It shows:

- Odaiba metrics
- PPC summaries
- live sign-off summaries
- moving-base plots
- commercial receiver comparisons for PPC and moving-base sign-offs
- 2D trajectories
- visibility summaries and a polar visibility view
- `gnss rcv` receiver status

## Experiment Interface

`PPP-AR` experiments now use a minimal shared interface under
`scripts/experiments/ppp_ar/`.

The current experiment surface is:

- `scripts/experiments/ppp_ar/strategies.toml`
- `scripts/experiments/ppp_ar/input.example.toml`
- `scripts/experiments/ppp_ar/suite.example.toml`
- `scripts/experiments/ppp_ar/run_experiments.py`

The current CLAS PPP experiment family includes:

- `osr_float_pipeline`
- `osr_float_strict_pipeline`
- `osr_float_hybrid_pipeline`
- `osr_float_orbit_clock_bias_pipeline`
- `osr_float_orbit_clock_only_pipeline`
- `osr_float_phase_bias_only_value_pipeline`
- `osr_float_compensation_only_value_pipeline`
- `osr_float_clock_reference_time_pipeline`
- `osr_float_observation_reference_time_pipeline`
- `osr_float_sis_continuity_only_pipeline`
- `osr_float_repair_only_pipeline`
- `osr_float_raw_phase_bias_pipeline`
- `osr_float_no_phase_bias_pipeline`
- `osr_float_clock_bound_phase_bias_pipeline`
- `osr_float_clock_bound_atmos_phase_bias_pipeline`
- `osr_float_orbit_or_clock_source_pipeline`
- `osr_float_orbit_and_clock_source_pipeline`
- `osr_float_no_carry_atmos_merge_pipeline`
- `osr_float_network_locked_atmos_merge_pipeline`
- `osr_float_gridded_priority_subtype_merge_pipeline`
- `osr_float_combined_priority_subtype_merge_pipeline`
- `osr_float_message_reset_phase_bias_merge_pipeline`
- `osr_float_subtype5_priority_phase_bias_source_pipeline`
- `osr_float_subtype6_priority_phase_bias_source_pipeline`
- `osr_float_base_plus_network_code_bias_composition_pipeline`
- `osr_float_base_only_code_bias_composition_pipeline`
- `osr_float_same_30s_code_bias_bank_pipeline`
- `osr_float_close_30s_code_bias_bank_pipeline`
- `osr_float_latest_preceding_code_bias_bank_pipeline`
- `osr_float_selected_satellite_base_extend_pipeline`
- `osr_float_all_base_satellite_extend_pipeline`
- `osr_float_base_plus_network_phase_bias_composition_pipeline`
- `osr_float_base_only_phase_bias_composition_pipeline`
- `osr_float_same_30s_phase_bias_bank_pipeline`
- `osr_float_close_30s_phase_bias_bank_pipeline`
- `osr_float_latest_preceding_phase_bias_bank_pipeline`
- `osr_float_residual_only_value_pipeline`
- `osr_float_planar_subtype12_value_pipeline`
- `osr_float_offset_only_subtype12_value_pipeline`
- `osr_float_indexed_only_residual_sampling_pipeline`
- `osr_float_mean_only_residual_sampling_pipeline`
- `osr_float_selected_mask_prune_phase_bias_merge_pipeline`
- `osr_float_polynomial_only_value_pipeline`
- `osr_float_guarded_pipeline`
- `osr_float_balanced_pipeline`
- `osr_float_freshness_pipeline`
- `osr_ar_pipeline`
- `osr_ar_strict_pipeline`
- `osr_ar_hybrid_pipeline`
- `osr_ar_orbit_clock_bias_pipeline`
- `osr_ar_orbit_clock_only_pipeline`
- `osr_ar_phase_bias_only_value_pipeline`
- `osr_ar_compensation_only_value_pipeline`
- `osr_ar_clock_reference_time_pipeline`
- `osr_ar_observation_reference_time_pipeline`
- `osr_ar_sis_continuity_only_pipeline`
- `osr_ar_repair_only_pipeline`
- `osr_ar_raw_phase_bias_pipeline`
- `osr_ar_no_phase_bias_pipeline`
- `osr_ar_clock_bound_phase_bias_pipeline`
- `osr_ar_clock_bound_atmos_phase_bias_pipeline`
- `osr_ar_orbit_or_clock_source_pipeline`
- `osr_ar_orbit_and_clock_source_pipeline`
- `osr_ar_no_carry_atmos_merge_pipeline`
- `osr_ar_network_locked_atmos_merge_pipeline`
- `osr_ar_gridded_priority_subtype_merge_pipeline`
- `osr_ar_combined_priority_subtype_merge_pipeline`
- `osr_ar_message_reset_phase_bias_merge_pipeline`
- `osr_ar_subtype5_priority_phase_bias_source_pipeline`
- `osr_ar_subtype6_priority_phase_bias_source_pipeline`
- `osr_ar_base_plus_network_code_bias_composition_pipeline`
- `osr_ar_base_only_code_bias_composition_pipeline`
- `osr_ar_same_30s_code_bias_bank_pipeline`
- `osr_ar_close_30s_code_bias_bank_pipeline`
- `osr_ar_latest_preceding_code_bias_bank_pipeline`
- `osr_ar_selected_satellite_base_extend_pipeline`
- `osr_ar_all_base_satellite_extend_pipeline`
- `osr_ar_base_plus_network_phase_bias_composition_pipeline`
- `osr_ar_base_only_phase_bias_composition_pipeline`
- `osr_ar_same_30s_phase_bias_bank_pipeline`
- `osr_ar_close_30s_phase_bias_bank_pipeline`
- `osr_ar_latest_preceding_phase_bias_bank_pipeline`
- `osr_ar_residual_only_value_pipeline`
- `osr_ar_planar_subtype12_value_pipeline`
- `osr_ar_offset_only_subtype12_value_pipeline`
- `osr_ar_indexed_only_residual_sampling_pipeline`
- `osr_ar_mean_only_residual_sampling_pipeline`
- `osr_ar_selected_mask_prune_phase_bias_merge_pipeline`
- `osr_ar_polynomial_only_value_pipeline`
- `osr_ar_guarded_pipeline`
- `osr_ar_balanced_pipeline`
- `osr_ar_freshness_pipeline`

The stable rule is that every strategy arm must share:

- one `obs`
- one `nav`
- one CLAS correction source (`qzss_l6` or pre-expanded `ssr_csv`)
- one `reference_ecef`
- one `max_epochs`
- one output schema

When promotion is under evaluation, the runner can also take a suite config and
compare the same strategy set across multiple CLAS cases before changing the
default solver path.

If `reference_ecef` is omitted for a case, the runner falls back to the RINEX
header `APPROX POSITION XYZ`. That keeps new cases easy to add while still
using one shared metric schema.

The current output schema for comparisons is:

- `wall_time_s`
- `ppp_solution_rate_pct`
- `ppp_fixed_solutions`
- `fallback_solutions`
- `clas_hybrid_fallback_epochs`
- `mean_3d_error_m`
- `median_3d_error_m`
- `p95_3d_error_m`
- `max_3d_error_m`
- `readability_score`
- `extensibility_score`

This keeps the stable core separate from the experiment lane while still making
results directly comparable.

For compact-SSR ingestion experiments, the shared decode boundary also exposes:

- `gnss qzss-l6-info --compact-flush-policy <lag-tolerant-union|orbit-or-clock-only|orbit-and-clock-only>`
- `gnss qzss-l6-info --compact-atmos-merge-policy <stec-coeff-carry|no-carry|network-locked-stec-coeff-carry>`
- `gnss qzss-l6-info --compact-atmos-subtype-merge-policy <union|gridded-priority|combined-priority>`
- `gnss qzss-l6-info --compact-phase-bias-merge-policy <latest-union|message-reset|selected-mask-prune>`
- `gnss qzss-l6-info --compact-phase-bias-source-policy <arrival-order|subtype5-priority|subtype6-priority>`
- `gnss qzss-l6-info --compact-code-bias-composition-policy <direct-values|base-plus-network|base-only-if-present>`
- `gnss qzss-l6-info --compact-code-bias-bank-policy <pending-epoch|same-30s-bank|close-30s-bank|latest-preceding-bank|delayed-15s-bank>`
- `gnss qzss-l6-info --compact-bias-row-materialization <overlap-only|selected-satellite-base-extend|all-base-satellite-extend>`
- `gnss qzss-l6-info --compact-phase-bias-composition-policy <direct-values|base-plus-network|base-only-if-present>`
- `gnss qzss-l6-info --compact-phase-bias-bank-policy <pending-epoch|same-30s-bank|close-30s-bank|latest-preceding-bank>`
- `gnss ppp --receiver-antenna-type <type>`
- `gnss clas-ppp --compact-atmos-merge-policy <stec-coeff-carry|no-carry|network-locked-stec-coeff-carry>`
- `gnss clas-ppp --compact-atmos-subtype-merge-policy <union|gridded-priority|combined-priority>`
- `gnss clas-ppp --compact-phase-bias-merge-policy <latest-union|message-reset|selected-mask-prune>`
- `gnss clas-ppp --compact-phase-bias-source-policy <arrival-order|subtype5-priority|subtype6-priority>`
- `gnss clas-ppp --compact-code-bias-composition-policy <direct-values|base-plus-network|base-only-if-present>`
- `gnss clas-ppp --compact-code-bias-bank-policy <pending-epoch|same-30s-bank|close-30s-bank|latest-preceding-bank|delayed-15s-bank>`
- `gnss clas-ppp --antex <antennas.atx>`
- `gnss clas-ppp --receiver-antenna-type <type>`
- `gnss clas-ppp --clas-atmos-selection <grid-first|grid-guarded|balanced|freshness-first>`
- `gnss clas-ppp --clas-atmos-stale-after-seconds <seconds>`
- `gnss clas-ppp --compact-bias-row-materialization <overlap-only|selected-satellite-base-extend|all-base-satellite-extend>`
- `gnss clas-ppp --compact-phase-bias-composition-policy <direct-values|base-plus-network|base-only-if-present>`
- `gnss clas-ppp --compact-phase-bias-bank-policy <pending-epoch|same-30s-bank|close-30s-bank|latest-preceding-bank>`

When a suite config is used, the output tree is partitioned by case:

- `output/.../<case_key>/compact_ssr.csv`
- `output/.../<case_key>/expanded_ssr.csv`
- `output/.../<case_key>/<strategy>/<strategy>.pos`
- `output/.../<case_key>/<strategy>/<strategy>_summary.json`

## Moving-base

`gnss solve`, `gnss replay`, and `gnss live` accept `--mode moving-base`.

`gnss moving-base-prepare` extracts rover/base UBX streams plus a per-epoch reference CSV from a ROS2 moving-base bag or Zenodo zip. It can also export the rover receiver `NAV-PVT` solution as a normalized commercial receiver CSV. `gnss moving-base-signoff` is the validation entrypoint for replay/live runs against those references. `gnss scorpion-moving-base-signoff` wraps the public SCORPION bag flow by chaining prepare, BRDC nav fetch, replay validation, and receiver side-by-side matching. Together they cover:

- ROS2 bag or zip ingestion with u-blox `NAV-PVT` / `RXM-RAWX` / `NAV-RELPOSNED`
- replay inputs via `--rover-ubx` and `--base-ubx`
- public receiver side-by-side summaries via `--commercial-csv` / `--commercial-pos`
- fix rate
- baseline error percentiles
- heading error percentiles
- realtime factor
- decoder error counts

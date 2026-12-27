# Line and field sync at the edge of range

What was measured for the settings `sync_flywheel` and `hold_lost_lines` (2026-12-11), offline and in one bench test
on the goggles (below).

## The problem

The decoder took any line sync more than 0.78 of a line after the last one, and any field sync 180 lines after the
last. On our weak recordings (20 MHz, all four antennas, about -87 dB) the bad fields come every sixth field or so
(102 ms, a Wi-Fi router's beacons): one burst of noise gave a field sync in the middle of a field, and the rest of the
field went to the wrong rows; noise pulses accepted as line syncs moved lines sideways.

## The flywheel

- Line: once locked, a sync is taken only within 1 us of where the line period puts it, and moves the line start
  only 1/16 of its error (15 % for the first 64 after a lock, and always until 2026-12-20, see below; the period learns
  at 1 % after a lock, then over some hundred lines). Pulses of the vertical interval move nothing once the field is locked. In noise, where pulses
  land in that window now and then and unevenly, nothing moves (below half of the recent lines with a pulse). Another
  phase is taken after 6 pulses as wide as a line sync agree on it, 3 lines apart at most (18 for half a line off:
  the vertical interval's pulses).
- Field: a field length is a whole number of half lines; two in a row of the same length lock it. Then a field sync
  is taken only within 1.5 lines of the prediction, and a missing one is replaced by it; a field sync in noise comes
  late or early by up to a line, so the phase follows only clean ones agreeing on another half line. Another phase is
  taken after 2 (clean signal) or 3 field syncs a field apart, or at once when the line phase was taken anew.
- The slicer's level is learnt only from lines whose sync was found.
- Locked, the line period stays within 250 ppm of the nearer standard's (cameras run on crystals; ours measured 2-20
  ppm off), and a lock with hardly a sync in its window for 2000 lines (0.13 s) is given up and acquired again.

## How it was measured

Recordings replayed through this mod's own code on a PC (mrc4, offset, the decoder, field_calm), and a synthetic
NTSC/PAL FM signal on four antennas at the levels of our recordings, with Rayleigh fading, shadowing, dropouts, Wi-Fi
like bursts, transmitter restarts and radio pauses, whose timing is known exactly. For a recording, the camera's line
grid comes from folding the whole clip at candidate periods (a crystal: straight over a second). A line is bad when
its start is more than 8 samples (about 6 pixels) off the grid or it is drawn in the wrong row; a field is bad with
more than 10 bad lines.

| Clip | Bad fields before → after | Lines in a wrong row | Lines off by > 8 samples | Jitter, samples rms |
|---|---|---|---|---|
| weak1 (33 fields) | 23 → 0 | 16.4 % → 0 | 9.5 % → 0 | 2.64 → 1.19 |
| weak2 (34 fields) | 12 → 0 | 23.8 % → 0 | 10.0 % → 0 | 2.20 → 1.06 |
| synthetic dropouts 0.3-100 ms | 33 → 0 | 12.0 % → 0 | 7.7 % → 0 | |
| synthetic Wi-Fi like bursts | 155 → 4 | 42.7 % → 0.6 % | 28 % → 0.2 % | |
| synthetic flight at the edge | 166 → 0 | 50 % → 0 | 31 % → 0 | |
| synthetic, five transmitter restarts | 49 → 10 | | | |
| synthetic PAL flight | 166 → 10 | | | |

The "synced" share in the logs barely changes (30/35 and 26/36 before and after): it is the noise squelch, not the
sync. Cost: 7-40 % fewer calls of the sync separator's slow path, 1-4 % more lines decoded (lines the old decoder lost
in broken fields); estimated well under 1 % of one core, not measured on the goggles.

Independent of the setting, two fixes in `view.c`: the field parity's votes start again when the flywheel locks onto
a new field phase (they took up to 24 fields to turn), and fields that passed in a radio pause are counted (after a
20 ms pause the parity was wrong for 11 fields).

## Left to right (2026-12-20)

The tables here were measured with 15 % and 1 %. On a synthetic NTSC signal (15.36 MSPS, offline, not on the goggles),
in samples (about 0.8 pixels each):

| | 15 %, 1 % | 1/16, 0.4 %, vertical interval left out |
|---|---|---|
| Jitter from line to line, 25 dB | 0.048 | 0.019 |
| Top of the picture against the rest, vertical interval's pulses 0.5 us late | 0.69 | 0.00 |
| Lines until a jump of 5 samples is followed | 12 | 22 |

The first 64 line syncs after a lock keep 15 % and 1 %, so that locking on is as before.

A real camera bent the picture all the same. Recorded on the goggles (NTSC, strong signal, 0.8 s), its line syncs are
straight, but its level swings by about 0.85 of a sync's height in every field (AC coupling). The slicer's threshold
follows some lines late, and its low-pass smears the picture's right edge over the front porch: both move the crossing,
and the line start followed. The line loop now takes each edge from its own line's levels (`own_edge`: the area between
the front porch and the sync tip). Whether a pulse is a line sync at all is still the slicer's to say. The same recording
through each version, and the synthetic signal, in samples:

| | v0.7.0 | calmer loop | and the line's own levels |
|---|---|---|---|
| Recording: error in lines 22-60 (rms) | 1.30 | 0.68 | 0.36 |
| Recording: sway over lines 28-255, mean of the fields | 3.1 | 2.4 | 0.8 |
| Synthetic: jitter from line to line, 25 dB | 0.049 | 0.020 | 0.022 |
| Synthetic: jitter from line to line, 8 dB | 0.259 | 0.106 | 0.125 |
| Synthetic: jitter from line to line, 5 dB | 0.358 | 0.145 | 0.158 |

In noise the line's own levels cost a little of what the calmer loop gained. With the same camera at a weak signal
(-83 dB, 61 to 76 % of the fields in sync, two recordings of 0.8 s) they gain more than that:

| | v0.7.0 | calmer loop | and the line's own levels |
|---|---|---|---|
| Jitter from line to line | 0.073, 0.109 | 0.035, 0.051 | 0.038, 0.054 |
| The same line from field to field (rms) | 0.58, 0.61 | 0.40, 0.44 | 0.20, 0.28 |
| Sway down the field, against a straight line | 2.3, 2.9 | 1.9, 2.3 | 0.6, 0.9 |
| Lines of the picture more than 1 pixel off sideways | 3.4 %, 4.4 % | 2.0 %, 2.4 % | 0.5 %, 1.0 % |

## The fields of a weak signal (2026-12-23)

A field sync is found when the signal stays under the slicer's level for 13 us in one go. Under about 5 dB C/N noise
seldom leaves that: on three recordings with the transmitter at -85 to -89 dBm the lines were locked, but the fields
never, and the picture crept down and jumped back. With `weak_recovery` on there was no such trouble.

`half_line_field()` looks at the mean of every half line instead (5.5 to 26 us into it): six in a row at the sync tip
(PAL five) with blanking on either side are a field sync. Two of them one to three fields apart lock the fields, two
more that agree move a lock. What `field_sync()` finds counts as before. The idea of telling the field sync by its half
lines is fpvDROID's (Auburn); written anew here.

Fields more than one line off in height, of all and of the second half of each recording (0.6 s, from a cold start),
offline:

| | without `weak_recovery`, before | after | with it, before | after |
|---|---|---|---|---|
| The three recordings (106 fields) | 68, 43 | 22, 4 | 1, 0 | 1, 0 |
| All 26 recordings and mixes with noise (about 930 fields) | 312, 141 | 234, 90 | 41, 1 | 38, 0 |

On the three recordings the lock came for good after 0.25 to 0.39 s: until then the lines' own lock was taken anew
several times, and each time the fields' with it. Keeping the fields through that was tried and gained nothing
(230 of the 234 left). Without `weak_recovery` nothing changes at 0 dB and below, where the lines do not lock either. A clean
signal's fields lock one field earlier; after that the pictures are the same but for rounding.

On the goggles (G3): the three recordings replayed there give the same picture as on the PC and the same fields at the
wrong height; the decoder's CPU time does not differ measurably (0.52 against 0.53 s for 0.6 s of signal, with
`weak_recovery` 0.64 against 0.61, single runs scatter by 0.1). Live at -42 to -44 dB nothing changed. Flown three times with
`weak_recovery` on ([FOLLOW.md](FOLLOW.md)); without it not yet seen live at a weak signal. `test/sync_test.c` has the cases:
NTSC and PAL, interlaced or not, at 1.5 dB over the whole band; half lines at the sync tip in the picture; fields that move.

## Lost lines

`hold_lost_lines`: a line whose noise runs from end to end (`line_noise` 15) shows the frame before's, up to two frames
in a row, however many such lines there are; field_calm otherwise holds only short bursts. Fields with a dropout:
15.2 → 20.4 dB PSNR against the clean picture (synthetic dropouts).

## On the goggles (2026-12-11, VTX at 25 mW, through walls)

Fields as shown, dumped from the viewer, on a still scene (each against the one a frame before):

- About -82 dB (noise 0.5 %): the old path jumped by a field 2 and 5 times in 120 fields, everything on never.
- About -88 dB all the time (noise 8-16 %, nothing "synced"): the phase impulses, the channel filter, steady black and
  the lost-line hold gave a clearly better picture than the old path. The flywheel of that day did not: a lock taken
  in that noise ran 0.15 % off in line period, the picture sheared and went dark, and no clean syncs came to undo it.
  The period limit and the lock given up after 0.13 s (both above) came from this.
- The same spot that evening, about -86 dB (noise 3-7 %), with the fix: everything on gave a steady picture in two
  rounds (torn lines 0-0.02 %, no field rolls); the old path tore 0.3-0.8 % of lines and jumped 5-13 times in 90 fields,
  everything but the flywheel rolled 20 times in its second round. A 0.6 s recording from there, decoded both ways:
  19, 3 and 8 bad fields of 33 on the old path in three takes, none with everything on.
- CPU: everything on costs about 3 points of idle of the four cores (12.5 -> 9.5 %), most of it the channel filter.

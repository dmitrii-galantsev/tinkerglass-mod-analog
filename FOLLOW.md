# Following the carrier of a weak signal

What was measured for the setting `weak_recovery` (2026-12-23), off by default: recordings of a Goggles 3 decoded on a PC with
this mod's own code, a bench test on the goggles, and three short flights with a Goggles 3 and a Goggles N3 (below).

The idea is from fpvDROID by Auburn, written anew from a description of it.

## The problem

Where the noise is as strong as the carrier in the band the phase is taken in, the phase slips by whole turns: white and
black dots, and soon lines without a sync. The channel filter has to let ±6 MHz through only because the picture moves the
carrier over 4 to 6 MHz. At any one moment the carrier is in one place.

## How it works (`view/follow.c`)

1. Products of neighbouring samples, z[n] conj z[n-1], summed over 32 samples (2 us) at every 8th: their angle is the
   carrier's frequency. Below about 3 dB also z[n+1] conj z[n-1], which measures better but is known to half a turn a sample
   only; the first says which half.
2. The samples are turned back by that frequency, summed along straight lines from point to point.
3. What is left goes through a short filter (7 taps, the outer two 4 samples out, in 8 bits) instead of the channel filter: 1.3 MHz wide at
   5 dB C/N, 2 at 9, with NTSC's colour carrier lifted by less the weaker the signal.
4. The phase of that, plus the turn, goes to the decoder as before (`IQP_FMT_PHASE8`), 28 samples (1.8 us) late instead of 3.

The C/N, in 10 MHz, comes from the power the channel filter takes away, which is noise only, every 2048 samples (0.13 ms).

| C/N in 10 MHz | |
|---|---|
| over 9 dB (following starts again under 7) | the channel filter's own bytes, 25 samples later |
| under -4 dB (starts again over -2.5) | the same: following noise draws blobs that no later stage takes for noise |
| falls from over 4 dB to under -2 within 0.13 ms | the same, at once: after a Wi-Fi burst the carrier can be gone for 5 ms |
| over 4 times the mean power at once, for up to 6 ms | the same, and left out of the means: a Wi-Fi beacon of 0.4 ms at 100 times the picture's power kept following off for another 65 to 125 lines |

`weak_picture` chooses the decoder's bandwidth by the noise on the sync tips, and the follower takes that noise away. So the
cleaner tells the decoder what the noise would have been (`hidden_noise`), from the C/N alone: nothing the decoder does
comes back to the follower, and the two cannot swing. The count of phase steps (`noise_steps`) is taken after the follower
on purpose: it says whether there is a picture to see.

What was tried and left out: adding the same place of the line before to the sums (nothing gained from 9 down to 1.5 dB, a
little at -2.5); longer and steeper filters (fewer dots, but letters break up); a wide filter at places that need it.

## Results

A clean recording of a camera, made as weak as a real one at -88 dBm (dB more than it in the first column) and added to what the
goggles received with the transmitter off: their own noise and a router's beacons. "On time": lines whose sync was where it
should be. Luma error in codes, rms, against the clean recording. Dots: per field. OSD: contrast of fine strokes left.

| dB | C/N in 10 MHz | On time, % | Luma error | Dots | OSD, % |
|---|---|---|---|---|---|
| -2 | -1 | 2 → 52 | 98.9 → 55.7 | 6644 → 2081 | 0 → 19 |
| -1 | 2 | 4 → 83 | 90.2 → 26.8 | 5341 → 483 | 0 → 36 |
| 0 | 3.5 | 48 → 91 | 50.4 → 20.1 | 1623 → 176 | 38 → 44 |
| 1.5 | 5 | 72 → 96 | 28.8 → 16.4 | 608 → 80 | 51 → 51 |
| 3 | 7.5 | 94 → 96 | 15.1 → 14.6 | 23 → 27 | 67 → 63 |
| 6 | 11 | 98 → 98 | 11.2 → 11.2 | 2.3 → 2.5 | 75 → 75 |
| 16 | | 98 → 98 | 6.1 → 6.1 | 0.7 → 0.7 | 93 → 94 |

Three recordings of a 25 mW transmitter behind walls (-85 to -89 dBm): lines on time 41 to 47 % → 94 to 95 %. Live on a
Goggles 3 in the same place (2026-12-23, before the last changes: burst left out of the means, products 2 apart only below 3 dB):
94 and 95 %; 30 and 51 % without it and with the old antenna weights. The receiver took 53 to 54 % of the four cores, not 48 to 52.
Recordings at 9 to 10 dB (weak1, weak2, kitchen5) change by less than 3 %.

- Worse: around 7 dB, where it comes and goes, OSD strokes lose up to 4 points of contrast, and at 1.5 dB up to 10 in one of three mixes.
- The same narrow filter behind the discriminator instead (a plain blur) gives 17.4 dots and a luma error of 15.2 where this
  gives 6.2 and 13.6 (measured at 9.4 dB, following there), and leaves every late line late: the gain is not softness.
- A strong transmitter 13 to 16 MHz away can count as noise: then it follows a signal that would not need it.

## In flight

Three short flights (2026-12-23, NTSC, R6), a Goggles 3 and a Goggles N3 receiving at once, one with everything of this
version (`weak_recovery` on, the antenna weights, the colour and field changes), the other with the version before. Means of the
10 s log windows of the weak stretch, 50 to 90 s a flight. Clear fields: the log's `synced`; noise: its `noise`, the share of phase steps.

| Flight | This version on | Noise, before → now, % | Clear fields, before → now, % |
|---|---|---|---|
| 1 | Goggles 3 | 1.2 → 0.8 | 82 → 77 |
| 2 | Goggles 3 | 1.4 → 0.5 | 84 → 90 |
| 3 | Goggles N3 | 1.8 → 0.7 | 77 → 89 |

At a strong signal both had 100 % clear fields. The two goggles differ in antennas and place, and it was one quad and three
flights; the parts of the change were not flown one by one. `noise` is taken after the follower, so part of its drop is the follower's own.

## Cost

llvm-mca's estimate for a Cortex-A55 of the loops as the NDK builds them; not a measurement. 1 % of the four cores is
3.1 cycles a sample.

| Cycles a sample | |
|---|---|
| samples to 8 bits | 1.6 |
| products, sums, angles | 2.4 (below 3 dB 4.7) |
| the turn | 0.5 |
| turning back | 2.0 |
| filter, phase, turn added | 8.1 |
| C/N | 0.6 |
| between the loops, a guess | 0.4 |
| the channel filter it replaces | -8.1 |
| **more than today, following** | **7.5: 2.4 % (below 3 dB 9.8: 3.2 %)** |
| **at a strong signal** | **0.3: 0.1 %** |

Tests: `test/follow.test.ts` (gain, strong and lost signals, gaps, block sizes, nothing swings, NEON against plain C in
qemu-aarch64), `test/chain.test.ts` (with the decoder).

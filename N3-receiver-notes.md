# N3 receiver evaluation

What was measured for the Goggles N3 (01.00.0900) and why the port does what it does.

## The radio's own DC correction

The radio corrects the offset itself: a quick way that sets a new value every
millisecond, and a slow one. For the first 32 samples of each millisecond the
quick one leaves its correction out, so the signal is there with the
receiver's raw offset (500 to 1120 steps, several times a weak carrier), and
each new value is a step of 0.16 to 0.20 of the carrier's radius. In the
picture that was a short dark dash every millisecond and stripes between them.

The switch in the calibration tables, which turns it off on the Goggles 3,
does not reach the receivers on the N3. One word of the radio's program does
(`quick_dc` in contract.json). Measured with a transmitter on 01.00.0900
(2026-12-19, 3 captures before, 2 after): the offset in those 32 samples went
from 500 to 1120 steps to below 5, the steps to 0.01 to 0.02 of the radius.
With the slow one off too there is no gap either, but a steady offset of up
to 1210 that takes away from the range.

What the slow correction leaves is a few percent of the signal, as on the
Goggles 3 (median 2.2 to 3.0 steps in noise of 26 to 29 at the highest gain),
and the goggles take it out there too (`view/offset.c`). The radio follows no
offset any more. Error of the phase steps in 1/256 turn, from 43 ms of real
signal with real noise of the receiver added, through the radio's code:

| Carrier to noise, each antenna | None, as now | The tracker before | OpenN3Display's | No offset at all |
| ---: | ---: | ---: | ---: | ---: |
| 4 dB | 16.41 | 17.76 | 16.50 | 16.34 |
| 8 dB | 9.37 | 9.75 | 9.39 | 9.34 |
| 14 dB | 4.58 | 4.71 | 4.56 | 4.55 |
| 26 dB | 1.32 | 1.29 | 1.26 | 1.26 |
| no noise added | 0.69 | 0.58 | 0.57 | 0.57 |

## Path alignment

The radio writes every sample twice (the 16-byte DUAL format) when its
antennas have different delays. The hook brings them to one delay before
tuning (`pk_cal_align`, as on the Goggles 3), looks at the first samples of a
stream, and takes a new receive window where they still come twice. The mode
conversion folds the final tap into its neighbour, so it only applies to small
final taps. On our goggles (01.00.0900, 2026-12-18) it was needed in about
half of the starts and always worked.

## Four antennas

DJI's firmware receives with two of the four and calibrates only those. The
other two get noise for their I/Q correction, marked as valid: a mirror image
as strong as the signal. The hook gives them none at all (2026-12-19).

## The bandwidth

Each of the search's two slots lasts 480 ms; only slot 1 takes a bandwidth,
slot 0 stays at 10 MHz. The hook changes it while the search is on slot 0 and
tunes after. 60 channel changes at 20 MHz (2026-12-19): all reached slot 1,
and 60 ms later all four receivers had the 20 MHz clock.

Core cycles a sample with small pieces, of 40.6: 5 on the first core, 48 to 55
on the second for its longest piece. The radio reports its own load: 95 % at
10 MHz, 96 to 97 % at 20 MHz.

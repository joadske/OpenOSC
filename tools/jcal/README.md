# jCal — Gru edition 1.1 for one ZT706S (EEPROM Cal #3)

A per-instrument software trim of the **absolute DC voltage** readings of Johan's ZOYI ZT-706S, built into OpenOSC
(base: upstream v0.24.8). It corrects the controller's own digits by a few counts; it does not touch the controller,
its EEPROM or its factory calibration. Installing an official OpenOSC image removes it completely.

## Architecture and measurement chain

```
DM1109CEN controller ──UART──▶ PacketFramer / Decoder            (digits, unit, flags; factory-calibrated already)
                                 └▶ Session::accept
                                      ├ latest()                  raw packet: SYST:DMM:PACK?, voltage warning, key commands
                                      └ Session::view = asTemperature | asClampCurrent + jcal::apply   ← the trim, once
                                           └ shown_ / displayed() / live(): screen, HOLD, hold modes, local REL,
                                             MIN/MAX/AVG, trend, Recorder, SCPI MEAS?, plugins, QC
                                      recorded(): the trimmed reading when a trim was applied, else the packet
                                           └ DMM CSV log (packets) and the session log (summaries)
```

Files: `include/openosc/measurement/dmm/jcal.hpp` (the table and `apply()`), the three-line hook in
`src/measurement/dmm/session.cpp` (`Session::view`), `Result::trimCounts` (`result.hpp`), `Session::recorded()`
(`session.hpp`) and the raw column in `src/data/csv.cpp`. The About screen shows `Gru edition 1.1 | jCal` when the
trim is compiled in.

## Formula

For a valid absolute DC V or DC mV reading `v` (SI volts) on a range with full scale `FS` and trim `(offsetUv, gainPpm)`:

```
corrected = v + (offsetUv + v · gainPpm) · 1e-6
```

The correction is converted to **counts of the range's last digit** and rounded once (half away from zero):

```
counts = round(v / q) + round((offsetUv + v · gainPpm) · 1e-6 / q)      q = one count (1e-4 V on 6.6 V, 1e-3 V on 66 V)
```

then limited:

* **Zero:** an exact 0 stays 0. A correction that would cross zero is clamped to 0 (a positive reading never shows
  negative and vice versa). No `-0.0000` is ever shown.
* **Full scale:** the result is clamped to `±FS` of the range (`-6.5997 V - 0.3 mV` shows `-6.6000`, never `-6.6003`).
* Readings beyond the range on their own (a number above `FS`), OL, blanks, unknown segments, the meter's own REL,
  a current clamp's amperes and readings of no known decimal layout are left exactly as sent.

The shown text keeps the controller's layout (leading zeros, five digit positions), `primary.si` is the parsed text and
`rawMagnitude` is `|counts|`: screen, HOLD, statistics, SCPI and plugins all see the **same quantised value**. The
statistics' average keeps its own extra precision over those quantised readings, as upstream does.

Remaining asymmetry near zero (6.6 V range, −300 µV): raw `+0.0001…+0.0003` show `0.0000`, raw `+0.0004` shows
`0.0001`, while raw `−0.0001` shows `−0.0004`. The mapping is monotone (verified over every count) but the first three
positive counts collapse onto zero and there is a 400 µV step between raw 0 and raw −0.0001. This is inherent to an
offset trim that may not cross zero.

## Coefficients (edition 1.1, unchanged from 1.0)

| Range   | Offset (µV) | Gain (ppm) | In counts     | Status      |
|---------|-------------|------------|---------------|-------------|
| 66 mV   | 0           | 0          | 0             | no trim     |
| 660 mV  | 0           | 0          | 0             | no trim     |
| 6.6 V   | −300        | 0          | −3 × 100 µV   | measured    |
| 66 V    | −800        | 0          | −1 × 1 mV     | **preliminary** |
| 660 V   | 0           | 0          | 0             | no trim     |
| 1000 V  | 0           | 0          | 0             | no trim     |

The 66 V trim is 0.8 of a count: since 1.1 it rounds to **one whole count** everywhere, so the internal SI value on
that range is now `v − 1 mV` (edition 1.0 kept `v − 0.8 mV` internally while showing the same digits). It is
provisional until a dedicated calibration series against the reference meter has been made; do not derive new
coefficients from the handful of spot checks so far. Gain is kept in the model for later; a non-zero gain would also
require trimming the meter's own REL differences, which 1.1 does not do.

## Logging policy

| Consumer                                   | Value                          |
|--------------------------------------------|--------------------------------|
| Screen, HOLD, hold modes, REL, MIN/MAX/AVG, trend, Recorder, SCPI `MEAS?`, plugins, QC | trimmed |
| DMM CSV log: `value_si`, `display`         | trimmed                        |
| DMM CSV log: `temp_raw_si`                 | the controller's own value when a trim was applied (the column the temperature offset also uses); empty otherwise |
| Session log (summaries)                    | trimmed                        |
| `Session::latest()`, `SYST:DMM:PACK?`, DMM serial output, voltage warning, key/range commands | raw |

## Limitations

* **Meter's own REL** (REL on the ZT706S): a difference, left untrimmed. Use OpenOSC's local REL to get trimmed
  differences.
* **Current clamp on the V jack:** amperes from the untrimmed volts.
* **Thermocouple / RTD:** converted before jCal; mV has no trim anyway.
* **AC, AC+DC, current, resistance, continuity, diode, capacitance, frequency, scope:** never touched.
* A trim larger than ±127 counts is refused (reading left as sent): no software trim should be that large.

## Building with and without jCal

`-DOPENOSC_JCAL=1` compiles the trim in; without it `jcal::apply()` is an empty inline function and the build is
upstream's. `platformio.ini` sets the flag **only** in `[env:zt706s_firmware]` (the Gru edition image). The host test
environments (`native`, `native_zt706s`) and every other board build do not define it, so upstream's own tests run
unchanged. The trims only act on the 66000-count controller tables (`jcal::Enabled`), so a ZT703S build with the flag is
also untrimmed.

```sh
pio run -e zt706s_firmware                                        # Gru edition, jCal in force
PLATFORMIO_BUILD_FLAGS=-UOPENOSC_JCAL pio run -e zt706s_firmware   # the same image without the trim (upstream behaviour)
```

## Tests

```sh
bash tools/jcal/test.sh                    # jCal regression tests, three builds (706 + flag, 706 plain, 703 + flag)
pio test -e native_zt706s                  # upstream's host tests, jCal off: must be green
pio test -e native                         # upstream's ZT703S host tests
```

`tools/jcal/test.sh` feeds synthetic controller packets through the production `Session`, CSV writer and session log
and checks: the coefficient table and that each trim matches exactly one `Ranges` entry (JC-07); hand-computed values
on both ranges and polarities; exact zero; the zero region; both full scales; every one of the 132 001 counts of the
6.6 V, 66 V and 660 V ranges for monotonicity, sign, range and the trim's size; the 6.6/66 V step; HOLD (manual, the
meter's, Delayed and Auto snapshots); local and meter REL; MIN/MAX/AVG; CSV columns; the session log; OL, blanks,
unknown segments, bad checksums and out-of-range numbers; thermocouple, clamp and every other function; no double trim
on `showAgain()`; and that the flag-off and ZT703S builds change nothing.

## Verifying a new upstream version

`OpenOSC-Gru/gru.py` (outside the repository) clones the local checkout, fetches the new tag, cherry-picks the commits
of the `jcal` branch after `v0.24.8`, then runs `pio test -e native_zt706s` (jCal off), `bash tools/jcal/test.sh` (jCal
on), builds `zt706s_firmware`, checks that the image contains the Gru edition marker and reports flash/RAM. Any failure
aborts the build. After installing, verify both polarities on 6.6 V and 66 V and the range transition with a reference
meter, and keep the official OSC image for rollback.

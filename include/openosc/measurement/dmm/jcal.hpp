#pragma once
#include "openosc/measurement/dmm/ranges.hpp"
#include "openosc/measurement/dmm/resolution.hpp"
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>

#ifndef OPENOSC_JCAL
#define OPENOSC_JCAL 0
#endif

// jCal (Gru edition): a software trim of the absolute DC voltage readings of one individual ZT706S (EEPROM
// Cal #3), on top of the controller's own factory calibration. Compiled in with -DOPENOSC_JCAL=1 (platformio.ini,
// [env:zt706s_firmware] only); without it apply() is empty and the build is upstream's. Session::view applies it
// once per packet, before HOLD, REL, the statistics, the trend, the screen, SCPI, the logs and the plugins.
// Session::latest(), the raw stream and SYST:DMM:PACK? keep the controller's packet. Never combine it with
// another correction. See tools/jcal/README.md.
namespace openosc::dmm::jcal {
struct Trim { double fullScaleV, offsetUv, gainPpm; };
// By the range's full scale (Ranges' 66000-count tables of V DC and mV DC, in SI volts). The 66 V trim is
// provisional. corrected = v + (offsetUv + v * gainPpm) * 1e-6, then rounded once to the range's last digit.
inline constexpr Trim trims[] = {
    {0.066,   0, 0},
    {0.660,   0, 0},
    {6.6,  -300, 0},
    {66,   -800, 0}, // preliminary: 0.8 count, always -1 displayed count
    {660,     0, 0},
    {1000,    0, 0}
};
inline constexpr size_t TrimCount = sizeof trims / sizeof *trims;
static_assert(TrimCount == 6, "one trim per V DC and mV DC range of the ZT706S");
// A trim is in force in this build: the flag, on the 66000-count controller's tables only.
inline constexpr bool Enabled = OPENOSC_JCAL && board::Current::Features.dmmCounts == board::DmmCounts::Counts66000;
// The trim of a range by its full scale (RangeInfo::maximumSi), null for none.
inline const Trim *trim(double fullScaleV) {
    for (const auto &t : trims) if (t.fullScaleV == fullScaleV) return &t;
    return nullptr;
}
// The reading's text as the controller lays it out: the sign, at least `positions` digits (its own digit
// positions, leading zeros kept), the point before `decimals` of them. False: it does not fit.
inline bool format(long counts, unsigned decimals, unsigned positions, char *output, size_t capacity) {
    char digits[12];
    unsigned count = 0;
    unsigned long magnitude = counts < 0 ? 0UL - (unsigned long)counts : (unsigned long)counts;
    do { digits[count++] = char('0' + magnitude % 10); magnitude /= 10; } while (magnitude && count < sizeof digits);
    if (magnitude) return false;
    if (positions < decimals + 1) positions = decimals + 1;
    if (positions > sizeof digits) return false;
    while (count < positions) digits[count++] = '0';
    size_t used = 0;
    if (used + count + 3 > capacity) return false;
    if (counts < 0) output[used++] = '-';
    for (unsigned i = count; i--;) {
        output[used++] = digits[i];
        if (i == decimals && decimals) output[used++] = '.';
    }
    output[used] = 0;
    return true;
}
#if OPENOSC_JCAL
inline void apply(Result &r) {
    if constexpr (!Enabled) return;
    // Absolute DC voltage values only: not the meter's own REL (a difference), a clamp's current, a reading of
    // no known layout, an exact zero (shown as the controller's zero), nor a reading already trimmed.
    if (r.kind != Kind::Dc || r.primary.quantity != Quantity::Voltage || !r.primary.valid() || r.peerRelative ||
        r.clamp.active() || r.decimals == 255 || r.trimCounts || r.primary.si == 0) return;
    const auto *range = Ranges::current(r);
    const Trim *t = range ? trim(range->maximumSi) : nullptr;
    if (!t || (!t->offsetUv && !t->gainPpm)) return;
    const double quantum = Resolution::of(r).quantum(); // One count of the last digit, SI.
    if (!(quantum > 0)) return;
    // In counts of that digit: the reading, the full scale and the trim; the trim rounded once (half away
    // from zero), so the shown digits, the SI value and the magnitude agree exactly.
    const double v = r.primary.si, raw = v / quantum, full = t->fullScaleV / quantum;
    const double correction = (t->offsetUv + v * t->gainPpm) * 1e-6 / quantum;
    if (!std::isfinite(correction) || !(std::fabs(raw) <= full + .5) || !(full < 1e6)) return; // Beyond the range: as sent.
    const long rawCounts = std::lround(raw), fullCounts = std::lround(full);
    long counts = rawCounts + std::lround(correction);
    if ((rawCounts > 0 && counts < 0) || (rawCounts < 0 && counts > 0)) counts = 0; // Never across zero: clamped to it.
    if (counts > fullCounts) counts = fullCounts;                                  // Never beyond the range's full scale.
    else if (counts < -fullCounts) counts = -fullCounts;
    const long delta = counts - rawCounts;
    if (!delta || delta < SCHAR_MIN || delta > SCHAR_MAX) return; // Nothing to change, or a trim no software trim should make.
    unsigned positions = 0;
    for (const char *p = r.mainText; *p; ++p) positions += *p >= '0' && *p <= '9';
    char text[sizeof r.mainText];
    NumericValue value;
    if (!format(counts, r.decimals, positions, text, sizeof text) || !UnitParser::parse(text, r.unit, value)) return;
    std::strcpy(r.mainText, text);
    r.primary = value;
    r.rawMagnitude = unsigned(std::labs(counts));
    r.trimCounts = int8_t(delta);
}
#else
inline void apply(Result &) {}
#endif
} // namespace openosc::dmm::jcal

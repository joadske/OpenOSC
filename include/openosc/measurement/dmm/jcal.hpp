#pragma once
#include "openosc/measurement/dmm/ranges.hpp"
#include "openosc/data/decimal.hpp"
#include <cmath>
#include <cstring>

namespace openosc::dmm::jcal {
// Individual ZT706S, EEPROM Cal #3. Add signed corrections to absolute DC readings.
// Disable other correction plugins. Keep the unmodified packet in Session::latest().
struct Trim { double fullScaleV, offsetUv, gainPpm; };
inline constexpr Trim trims[] = {
    {0.066,   0, 0},
    {0.660,   0, 0},
    {6.6,  -300, 0},
    {66,   -800, 0}, // preliminary, rounds to -1 displayed count
    {660,     0, 0},
    {1000,    0, 0}
};

inline void apply(Result &r) {
    if constexpr (board::Current::Features.dmmCounts != board::DmmCounts::Counts66000) return;
    if (r.kind != Kind::Dc || r.primary.quantity != Quantity::Voltage || !r.primary.valid() ||
        r.peerRelative || r.clamp.active() || r.decimals == 255 || r.primary.si == 0) return;
    const auto *range = Ranges::current(r);
    if (!range) return;
    for (const auto &t : trims) {
        if (range->maximumSi != t.fullScaleV) continue;
        if (!t.offsetUv && !t.gainPpm) return;
        const double v = r.primary.si;
        const double corrected = v + (t.offsetUv + v * t.gainPpm) * 1e-6;
        if (!std::isfinite(corrected) || std::fabs(v) > t.fullScaleV ||
            std::fabs(corrected) > t.fullScaleV || (v < 0) != (corrected < 0)) return;
        const double display = corrected * (std::strcmp(r.unit, "mV") == 0 ? 1000. : 1.);
        if (!Decimal::fixed(display, r.decimals, r.mainText, sizeof r.mainText)) return;
        r.primary.si = corrected;
        r.rawMagnitude = 0;
        for (const char *p = r.mainText; *p; ++p)
            if (*p >= '0' && *p <= '9') r.rawMagnitude = 10 * r.rawMagnitude + unsigned(*p - '0');
        return;
    }
}
}

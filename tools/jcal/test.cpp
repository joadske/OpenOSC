// jCal regression tests (tools/jcal/test.sh builds this three times: ZT706S with jCal, ZT706S without, ZT703S
// with the flag). Everything goes through the production code: synthetic controller packets (test/support/
// dmm_wire.hpp) into dmm::Session, the CSV writer and the session log. Expected values are written by hand or
// are invariants; the trim arithmetic is not repeated here.
#include "openosc/measurement/dmm/session.hpp"
#include "openosc/measurement/dmm/jcal.hpp"
#include "openosc/measurement/dmm/function.hpp"
#include "openosc/measurement/dmm/ranges.hpp"
#include "openosc/data/csv.hpp"
#include "openosc/data/session_log.hpp"
#include "support/dmm_wire.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
using namespace openosc;
using namespace openosc::dmm;
using namespace dmm_test;

namespace {
constexpr bool Active = jcal::Enabled; // Trims in force in this build.
constexpr bool Model706 = board::Current::Features.dmmCounts == board::DmmCounts::Counts66000;
unsigned failures = 0, checks = 0;
void check(bool ok, const char *what, int line, const char *detail = "") {
    ++checks;
    if (ok) return;
    ++failures;
    std::fprintf(stderr, "FAIL line %d: %s %s\n", line, what, detail);
}
#define CHECK(cond) check((cond), #cond, __LINE__)
#define CHECK_STR(actual, expected) do { const char *a_ = (actual), *e_ = (expected); char d_[96]; \
    std::snprintf(d_, sizeof d_, "(got '%s', want '%s')", a_, e_); check(!std::strcmp(a_, e_), #actual " == " #expected, __LINE__, d_); } while (0)
#define CHECK_NEAR(actual, expected, tol) do { const double a_ = (actual), e_ = (expected); char d_[96]; \
    std::snprintf(d_, sizeof d_, "(got %.10g, want %.10g)", a_, e_); check(std::fabs(a_ - e_) <= (tol), #actual " ~= " #expected, __LINE__, d_); } while (0)

// The controller's text for `counts` of a range: five digit positions, leading zeros, the point before `decimals`.
std::string text5(long counts, unsigned decimals) {
    char b[16];
    const unsigned long m = counts < 0 ? 0UL - (unsigned long)counts : (unsigned long)counts;
    std::snprintf(b, sizeof b, "%s%05lu", counts < 0 ? "-" : "", m);
    std::string s = b;
    s.insert(s.size() - decimals, ".");
    return s;
}
Result decoded(const char *text, const char *unit = "V", Kind kind = Kind::Dc, unsigned flags = Automatic) {
    Wire w(text, unit, kind, flags);
    Result r;
    check(Decoder::decode(w.bytes, sizeof w.bytes, r), "decode", __LINE__, text);
    return r;
}
long countsOf(const Result &r) { // The shown digits as a signed integer, from the text alone.
    long v = 0; bool negative = false;
    for (const char *p = r.mainText; *p; ++p) {
        if (*p == '-') negative = true;
        else if (*p >= '0' && *p <= '9') v = v * 10 + (*p - '0');
    }
    return negative ? -v : v;
}
unsigned digitsOf(const char *text) { unsigned n = 0; for (; *text; ++text) n += *text >= '0' && *text <= '9'; return n; }
// A Session fed one packet at a time, 300 ms apart.
struct Meter {
    Session session;
    uint64_t us = 0;
    const Result &feed(const char *text, const char *unit = "V", Kind kind = Kind::Dc, unsigned flags = Automatic) {
        Wire w(text, unit, kind, flags);
        check(session.accept(w.bytes, sizeof w.bytes, us += 300000), "accept", __LINE__, text);
        return session.displayed();
    }
};
struct Trimmed { const char *raw, *shown; double fullScale; };
// Hand-computed expectations with the trims -300 uV (6.6 V) and -800 uV (66 V, 0.8 count rounds to one).
const Trimmed Expected[] = {
    {"4.9970", "4.9967", 6.6}, {"-4.9970", "-4.9973", 6.6}, {"1.2345", "1.2342", 6.6}, {"0.0010", "0.0007", 6.6},
    {"-0.0010", "-0.0013", 6.6}, {"3.3000", "3.2997", 6.6}, {"-3.3000", "-3.3003", 6.6}, {"5.9990", "5.9987", 6.6},
    {"6.0000", "5.9997", 6.6}, {"-6.0000", "-6.0003", 6.6}, {"6.5999", "6.5996", 6.6}, {"6.6000", "6.5997", 6.6},
    // The zero: exact zero stays, a positive reading never goes below zero (clamped), a negative one moves on.
    {"0.0000", "0.0000", 6.6}, {"0.0001", "0.0000", 6.6}, {"0.0002", "0.0000", 6.6}, {"0.0003", "0.0000", 6.6},
    {"0.0004", "0.0001", 6.6}, {"-0.0001", "-0.0004", 6.6},
    // Negative full scale: clamped to the range, monotone.
    {"-6.5995", "-6.5998", 6.6}, {"-6.5996", "-6.5999", 6.6}, {"-6.5997", "-6.6000", 6.6}, {"-6.5998", "-6.6000", 6.6},
    {"-6.5999", "-6.6000", 6.6}, {"-6.6000", "-6.6000", 6.6},
    {"06.200", "06.199", 66}, {"6.200", "6.199", 66}, {"-29.994", "-29.995", 66}, {"09.996", "09.995", 66},
    {"19.996", "19.995", 66}, {"29.995", "29.994", 66}, {"66.000", "65.999", 66}, {"-65.999", "-66.000", 66},
    {"-66.000", "-66.000", 66}, {"00.001", "00.000", 66}, {"00.002", "00.001", 66}, {"-00.001", "-00.002", 66},
    {"00.000", "00.000", 66},
};
const Trimmed Untouched[] = { // Ranges with a zero trim, both polarities.
    {"12.345", "12.345", .066}, {"-65.999", "-65.999", .066}, {"123.45", "123.45", .66}, {"-659.99", "-659.99", .66},
    {"123.45", "123.45", 660}, {"-659.99", "-659.99", 660}, {"900.0", "900.0", 1000}, {"-999.9", "-999.9", 1000},
};
const char *unitOf(double fullScale) { return fullScale < 1 ? "mV" : "V"; }

void testCoefficientsAndRanges() { // 17: the table is this instrument's and matches Ranges exactly once each.
    const jcal::Trim table[] = {{0.066, 0, 0}, {0.660, 0, 0}, {6.6, -300, 0}, {66, -800, 0}, {660, 0, 0}, {1000, 0, 0}};
    CHECK(jcal::TrimCount == sizeof table / sizeof *table);
    for (size_t i = 0; i < jcal::TrimCount; ++i) {
        CHECK(jcal::trims[i].fullScaleV == table[i].fullScaleV);
        CHECK(jcal::trims[i].offsetUv == table[i].offsetUv);
        CHECK(jcal::trims[i].gainPpm == table[i].gainPpm);
        if (i) CHECK(jcal::trims[i].fullScaleV > jcal::trims[i - 1].fullScaleV);
    }
    if (!Model706) return; // The trims belong to the 66000-count tables.
    unsigned ranged = 0;
    for (const auto function : {Function::MillivoltsDc, Function::VoltageDc}) {
        unsigned count = 0;
        const auto *ranges = Ranges::list(function, count);
        for (unsigned i = 0; i < count; ++i, ++ranged) {
            unsigned matches = 0;
            for (const auto &t : jcal::trims) matches += t.fullScaleV == ranges[i].maximumSi;
            check(matches == 1, "one trim per range", __LINE__, ranges[i].unit);
            CHECK(jcal::trim(ranges[i].maximumSi) != nullptr);
            // A packet of that range finds the same trim through Ranges::current.
            const auto r = decoded(text5(10000, ranges[i].decimals).c_str(), ranges[i].unit);
            const auto *current = Ranges::current(r);
            CHECK(current == ranges + i);
            CHECK(jcal::trim(current->maximumSi)->fullScaleV == ranges[i].maximumSi);
        }
    }
    CHECK(ranged == jcal::TrimCount);
    for (const auto &t : jcal::trims) { // And no trim without a range (V AC's 750 V would be one).
        unsigned matches = 0;
        for (const auto function : {Function::MillivoltsDc, Function::VoltageDc}) {
            unsigned count = 0;
            const auto *ranges = Ranges::list(function, count);
            for (unsigned i = 0; i < count; ++i) matches += ranges[i].maximumSi == t.fullScaleV;
        }
        CHECK(matches == 1);
    }
}
void testConsistency(const Result &raw, const Result &shown) { // 18: text, SI and magnitude are one value.
    NumericValue parsed;
    CHECK(UnitParser::parse(shown.mainText, shown.unit, parsed));
    CHECK(parsed.si == shown.primary.si);
    CHECK(shown.rawMagnitude == unsigned(std::labs(countsOf(shown))));
    CHECK(shown.trimCounts == countsOf(shown) - countsOf(raw));
    CHECK(digitsOf(shown.mainText) == digitsOf(raw.mainText));
    CHECK(std::strcmp(shown.mainText, "-0.0000") && std::strcmp(shown.mainText, "-00.000"));
    CHECK(shown.decimals == raw.decimals && !std::strcmp(shown.unit, raw.unit) && shown.kind == raw.kind);
    CHECK(shown.primary.status == DataStatus::Ok && shown.primary.quantity == Quantity::Voltage);
    if (!Active) CHECK(shown.trimCounts == 0 && !std::strcmp(shown.mainText, raw.mainText));
}
void testTable(const Trimmed *table, size_t count, bool trimmed) { // 1, 2, 4, 8.
    for (size_t i = 0; i < count; ++i) {
        const auto &t = table[i];
        const auto raw = decoded(t.raw, unitOf(t.fullScale));
        Meter m;
        const auto &shown = m.feed(t.raw, unitOf(t.fullScale));
        CHECK_STR(m.session.latest().mainText, t.raw);
        CHECK_STR(shown.mainText, Active && trimmed ? t.shown : t.raw);
        testConsistency(raw, shown);
        auto again = raw;
        jcal::apply(again);
        CHECK_STR(again.mainText, shown.mainText);
        CHECK(again.primary.si == shown.primary.si);
    }
}
// 3, 5, 6: every count of the 6.6 V and 66 V ranges, both polarities, through the session (what the screen shows).
void testSweep(double fullScale, unsigned decimals, long expectedDelta) {
    const char *unit = unitOf(fullScale);
    long scale = 1; for (unsigned i = 0; i < decimals; ++i) scale *= 10;
    const long full = std::lround(fullScale * scale);
    const double quantum = 1.0 / scale;
    Meter m;
    long previous = 0; bool have = false;
    unsigned violations = 0, zeros = 0, moved = 0, clamped = 0;
    for (long raw = -full; raw <= full; ++raw) {
        const std::string text = text5(raw, decimals);
        const auto packet = decoded(text.c_str(), unit);
        const auto &shown = m.feed(text.c_str(), unit);
        const long counts = countsOf(shown);
        if (have && counts < previous) { ++violations; if (violations < 4) std::fprintf(stderr, "non-monotone at raw %s -> %s\n", text.c_str(), shown.mainText); }
        previous = counts; have = true;
        if (raw == 0) { CHECK(counts == 0); CHECK_STR(shown.mainText, text.c_str()); }
        if (!Active) { CHECK(counts == raw); continue; }
        // Invariants of a trim: never across zero, never beyond the range, never more than the trim, and
        // exactly the trim away from the digits where neither limit is in the way.
        CHECK((counts == 0) || ((counts < 0) == (raw < 0)));
        CHECK(std::labs(counts) <= full);
        CHECK(std::labs(counts - raw) <= std::labs(expectedDelta));
        const bool nearZero = std::labs(raw) <= std::labs(expectedDelta), nearFull = full - std::labs(raw) < std::labs(expectedDelta);
        if (!nearZero && !nearFull) { CHECK(counts - raw == expectedDelta); ++moved; }
        else if (raw && counts == 0) ++zeros;
        else if (raw && std::labs(counts) == full) ++clamped;
        CHECK_NEAR(shown.primary.si, counts * quantum, 1e-12);
        CHECK(shown.rawMagnitude == unsigned(std::labs(counts)));
        CHECK(shown.trimCounts == counts - raw);
        if (raw % 997 == 0) testConsistency(packet, shown);
    }
    char detail[64]; std::snprintf(detail, sizeof detail, "(%u violations on %g)", violations, fullScale);
    check(violations == 0, "monotone over the whole range", __LINE__, detail);
    if (Active) {
        std::printf("  %g V: %ld counts, %u shifted by %ld, %u clamped to zero, %u clamped to full scale, %u non-monotone\n",
                    fullScale, 2 * full + 1, moved, expectedDelta, zeros, clamped, violations);
        CHECK(zeros == unsigned(std::labs(expectedDelta)) && clamped == unsigned(std::labs(expectedDelta)));
    }
}
void testRangeStep() { // 7: 6.6 V <-> 66 V, the same input on either range, both polarities; what the statistics keep.
    Meter m;
    m.feed("5.0000"); m.feed("6.0000");
    const auto fine = m.session.displayed();
    m.feed("06.000");
    const auto coarse = m.session.displayed();
    m.feed("-06.000"); m.feed("-6.0000");
    if (Active) {
        CHECK_STR(fine.mainText, "5.9997"); CHECK_STR(coarse.mainText, "05.999");
        // The period spans both ranges: MIN is the 66 V range's -6.001 (its trim is a whole count), not -6.0003.
        CHECK_NEAR(m.session.statistics().minimum(), -6.001, 1e-12);
        CHECK_NEAR(m.session.statistics().maximum(), 5.9997, 1e-12);
    } else {
        CHECK_STR(fine.mainText, "6.0000"); CHECK_STR(coarse.mainText, "06.000");
        CHECK_NEAR(m.session.statistics().minimum(), -6, 1e-12);
    }
    CHECK(std::fabs(fine.primary.si - coarse.primary.si) <= 0.001 + 1e-12); // Within one count of the coarse range.
    CHECK(m.session.statistics().count() >= 4);
}
void testHold() { // 9: the manual HOLD, the DMM's own HOLD and a hold mode's snapshot all keep the trimmed reading.
    Meter m;
    m.feed("5.0000");
    CHECK(m.session.hold(true));
    m.feed("5.5000");
    CHECK_STR(m.session.displayed().mainText, Active ? "4.9997" : "5.0000");
    CHECK_STR(m.session.latest().mainText, "5.5000");
    CHECK(m.session.hold(false));
    CHECK_STR(m.session.displayed().mainText, Active ? "5.4997" : "5.5000");
    m.feed("5.6000", "V", Kind::Dc, Hold); // The controller's HOLD flag: an absolute reading, trimmed.
    CHECK_STR(m.session.displayed().mainText, Active ? "5.5997" : "5.6000");
    CHECK(m.session.held());
    m.feed("5.7000");
    HoldSettings settings; settings.mode = HoldMode::Delayed; settings.delayMs = 1000;
    CHECK(settings.valid());
    m.session.configureHold(settings);
    CHECK(m.session.armHold(m.us));
    for (int i = 0; i < 6; ++i) { m.feed("5.8000"); m.session.service(m.us); }
    CHECK(m.session.holdCycle().captured() != nullptr);
    CHECK_STR(m.session.displayed().mainText, Active ? "5.7997" : "5.8000");
    CHECK(m.session.displayed().trimCounts == (Active ? -3 : 0));
    m.feed("5.9000");
    CHECK_STR(m.session.displayed().mainText, Active ? "5.7997" : "5.8000"); // The snapshot stays.
    CHECK_STR(m.session.live().mainText, Active ? "5.8997" : "5.9000");
    m.session.cancelHold();
    settings.mode = HoldMode::Auto;
    m.session.configureHold(settings);
    CHECK(m.session.armHold(m.us));
    for (int i = 0; i < 8; ++i) { m.feed("2.0000"); m.session.service(m.us); }
    CHECK(m.session.holdCycle().captured() != nullptr);
    CHECK_STR(m.session.displayed().mainText, Active ? "1.9997" : "2.0000");
    m.session.cancelHold();
}
void testRelative() { // 10: a local REL of two trimmed readings is their raw difference; the meter's REL is left alone.
    Meter m;
    m.feed("5.0000");
    CHECK(m.session.relative(true));
    CHECK_NEAR(m.session.relative().reference().si, Active ? 4.9997 : 5, 1e-12);
    const auto &r = m.feed("6.0000");
    CHECK_NEAR(m.session.relative().apply(r).si, 1, 1e-12);
    const auto &n = m.feed("-1.0000");
    CHECK_NEAR(m.session.relative().apply(n).si, -6, 1e-12);
    CHECK(m.session.relative(false));
    const auto &peer = m.feed("1.2345", "V", Kind::Dc, Automatic | Relative);
    CHECK_STR(peer.mainText, "1.2345");
    CHECK(peer.peerRelative && peer.trimCounts == 0 && peer.primary.si == 1.2345);
    CHECK_STR(m.session.recorded().mainText, "1.2345");
}
void testStatistics() { // 11: MIN/MAX/AVG of trimmed readings, AVG at full precision.
    Meter m;
    m.feed("4.0000"); m.feed("5.0000"); m.feed("6.0000"); m.feed("4.0003");
    const auto &s = m.session.statistics();
    CHECK(s.count() == 4);
    const double d = Active ? -0.0003 : 0;
    CHECK_NEAR(s.minimum(), 4 + d, 1e-12);
    CHECK_NEAR(s.maximum(), 6 + d, 1e-12);
    CHECK_NEAR(s.average(), (4 + 5 + 6 + 4.0003) / 4 + d, 1e-12);
    CHECK(m.session.history().empty() == false);
}
std::vector<std::string> fields(const char *line) {
    std::vector<std::string> out; std::string cur; bool quoted = false;
    for (const char *p = line; *p && *p != '\r' && *p != '\n'; ++p) {
        if (*p == '"') quoted = !quoted;
        else if (*p == ',' && !quoted) { out.push_back(cur); cur.clear(); }
        else cur += *p;
    }
    out.push_back(cur);
    return out;
}
void testCsv() { // 12: value_si and display are the trimmed value, temp_raw_si the controller's; untrimmed rows as before.
    Meter m;
    m.feed("5.0000");
    char line[256];
    CHECK(Csv::dmm(m.session.recorded(), false, line, sizeof line, nullptr, &m.session.temperatureSettings()));
    auto f = fields(line);
    CHECK(f.size() == 16);
    CHECK_NEAR(std::strtod(f[4].c_str(), nullptr), Active ? 4.9997 : 5, 1e-12);
    CHECK_STR(f[6].c_str(), Active ? "4.9997" : "5.0000");
    CHECK_STR(f[5].c_str(), "V");
    if (Active) CHECK_NEAR(std::strtod(f[14].c_str(), nullptr), 5, 1e-12); else CHECK(f[14].empty());
    CHECK(f[15].empty());
    m.feed("-0.0001");
    CHECK(Csv::dmm(m.session.recorded(), true, line, sizeof line));
    f = fields(line);
    CHECK_NEAR(std::strtod(f[4].c_str(), nullptr), Active ? -0.0004 : -0.0001, 1e-12);
    CHECK_STR(f[8].c_str(), "1");
    if (Active) CHECK_NEAR(std::strtod(f[14].c_str(), nullptr), -0.0001, 1e-12); else CHECK(f[14].empty());
    m.feed("0.0000"); // No trim: recorded() is the packet, the raw column empty.
    CHECK(Csv::dmm(m.session.recorded(), false, line, sizeof line));
    f = fields(line);
    CHECK_STR(f[6].c_str(), "0.0000"); CHECK(f[14].empty());
    CHECK(&m.session.recorded() == &m.session.latest());
    m.feed("1.2345", "V", Kind::Ac);
    CHECK(Csv::dmm(m.session.recorded(), false, line, sizeof line));
    f = fields(line);
    CHECK_STR(f[6].c_str(), "1.2345"); CHECK(f[14].empty());
    CHECK(&m.session.recorded() == &m.session.latest());
}
struct Records : SessionLog::Sink {
    std::vector<LogRecord> rows;
    bool record(const LogRecord &record) override { rows.push_back(record); return true; }
};
void testSessionLog() { // 13: the summary accumulates the trimmed readings (recorded()).
    Meter m;
    m.feed("5.0000");
    LogContext context;
    CHECK(LogContext::of(m.session.recorded(), Function::VoltageDc, context));
    SessionLog log; Records sink; LogSettings settings; // Interval mode, 1 s.
    CHECK(log.begin(settings, context, m.us));
    const char *readings[] = {"5.0000", "5.0010", "4.9990", "5.0000"};
    for (const char *r : readings) { m.feed(r); log.observe(m.session.recorded(), Function::VoltageDc, sink); }
    log.finish(m.us + 1, LogEnd::Manual, sink);
    CHECK(!sink.rows.empty());
    uint32_t readingsSeen = 0; double minimum = 1e9, maximum = -1e9;
    for (const auto &row : sink.rows) if (row.readings) { readingsSeen += row.readings; minimum = std::min(minimum, row.minimum); maximum = std::max(maximum, row.maximum); }
    CHECK(readingsSeen == 4);
    const double d = Active ? -0.0003 : 0;
    CHECK_NEAR(minimum, 4.999 + d, 1e-12);
    CHECK_NEAR(maximum, 5.001 + d, 1e-12);
    const auto summary = log.summary();
    CHECK(summary.readings == 4);
    CHECK_NEAR(summary.minimum, 4.999 + d, 1e-12);
    CHECK_NEAR(summary.maximum, 5.001 + d, 1e-12);
}
void testInvalid() { // 14: OL, blanks, unknown segments, a bad checksum and a number beyond the range stay what they are.
    Meter m;
    m.feed("1.0000");
    const auto &ol = m.feed("0L");
    CHECK_STR(ol.mainText, "0L"); CHECK(ol.primary.status == DataStatus::Overload && ol.trimCounts == 0 && ol.primary.si == 0);
    const auto &negativeOl = m.feed("-0L");
    CHECK_STR(negativeOl.mainText, "-0L"); CHECK(negativeOl.primary.status == DataStatus::Overload);
    const auto &blank = m.feed("--.");
    CHECK(blank.primary.status == DataStatus::NoReading && blank.trimCounts == 0 && blank.primary.si == 0);
    const auto &letters = m.feed("1.23d4"); // An unknown pattern among digits: never a value.
    CHECK(letters.primary.status == DataStatus::Unsupported && letters.trimCounts == 0 && !letters.primary.valid());
    const auto &beyond = m.feed("9.9999"); // Four decimals in V: the 6.6 V range, yet above it: as sent.
    CHECK_STR(beyond.mainText, "9.9999"); CHECK(beyond.trimCounts == 0 && beyond.primary.si == 9.9999);
    Wire bad("1.0000", "V", Kind::Dc, Automatic);
    bad.bytes[3] ^= 1; // The checksum no longer matches.
    const auto before = m.session.latest().sequence;
    CHECK(!m.session.accept(bad.bytes, sizeof bad.bytes, m.us += 300000));
    CHECK(m.session.latest().sequence == before);
    CHECK(!m.session.accept(bad.bytes, 10, m.us += 300000));
    CHECK(m.session.status(m.us, 2000000) == DataStatus::Ok);
    CHECK(m.session.status(m.us + 3000000, 2000000) == DataStatus::Stale);
}
void testOtherFunctions() { // 15, 20: nothing but absolute DC volts changes; the clamp and the thermocouple are theirs.
    struct Case { const char *text, *unit; Kind kind; } cases[] = {
        {"1.2345", "V", Kind::Ac}, {"12.345", "mV", Kind::Dc}, {"12.345", "mV", Kind::Ac}, {"1.2345", "A", Kind::Dc},
        {"1.2345", "A", Kind::Ac}, {"12.345", "mA", Kind::Dc}, {"12.345", "mA", Kind::Ac}, {"123.45", "&", Kind::Resistance},
        {"1.2345", "K&", Kind::Resistance}, {"0.5000", "V", Kind::Diode}, {"12.34", "&", Kind::Continuity}, {"12.345", "mV", Kind::Dc},
    };
    for (const auto &c : cases) {
        Meter m;
        const auto &r = m.feed(c.text, c.unit, c.kind);
        CHECK_STR(r.mainText, c.text);
        CHECK(r.trimCounts == 0);
        CHECK(&m.session.recorded() == &m.session.latest());
    }
    { // A clamp on the V jack: amperes from the controller's digits, no trim, as decoded for the log.
        Meter m;
        m.session.configureClamp(CurrentClamp::MillivoltsPerAmpere100);
        const auto &a = m.feed("1.0000");
        CHECK(a.clamp.active() && a.primary.quantity == Quantity::Current);
        CHECK_NEAR(a.primary.si, 10, 1e-12);
        CHECK(a.trimCounts == 0);
        CHECK(&m.session.recorded() == &m.session.live());
        m.session.configureClamp(CurrentClamp::Off); // showAgain(): the last packet in the new view, trimmed once (16).
        CHECK_STR(m.session.displayed().mainText, Active ? "0.9997" : "1.0000");
        CHECK(m.session.displayed().trimCounts == (Active ? -3 : 0));
        m.session.configureClamp(CurrentClamp::MillivoltsPerAmpere100);
        m.session.configureClamp(CurrentClamp::Off);
        CHECK_STR(m.session.displayed().mainText, Active ? "0.9997" : "1.0000");
    }
    { // A thermocouple: the mV reading becomes a temperature before jCal; mV has no trim anyway.
        Meter m;
        TemperatureSettings settings; settings.source = JunctionSource::Manual; settings.junctionDeciC = 250;
        m.session.configureTemperature(settings, m.us);
        m.session.thermocouple(true, m.us);
        CHECK(m.session.thermocouple());
        const auto &t = m.feed("1.000", "mV");
        CHECK(t.primary.quantity == Quantity::Temperature && t.primary.valid() && t.trimCounts == 0);
        CHECK(&m.session.recorded() == &m.session.live());
        CHECK_NEAR(t.primary.si, 49.6, 0.3); // About 1 mV of type K from a 25 degC junction.
    }
    { // apply() on a reading already trimmed, or a copy of it, does nothing more.
        auto r = decoded("5.0000");
        jcal::apply(r);
        const auto once = r;
        jcal::apply(r);
        CHECK_STR(r.mainText, once.mainText);
        CHECK(r.primary.si == once.primary.si && r.trimCounts == once.trimCounts);
    }
}
void testFlag() { // 19, 20: what this build is.
    std::printf("  board %s, OPENOSC_JCAL=%d, trims %s\n", board::Current::AboutText, OPENOSC_JCAL, Active ? "in force" : "not in force");
    CHECK(Active == (OPENOSC_JCAL != 0 && Model706));
    auto r = decoded("5.0000");
    jcal::apply(r);
    CHECK_STR(r.mainText, Active ? "4.9997" : "5.0000");
    CHECK((r.trimCounts != 0) == Active);
}
} // namespace

int main() {
    testFlag();
    testCoefficientsAndRanges();
    testTable(Expected, sizeof Expected / sizeof *Expected, true);
    testTable(Untouched, sizeof Untouched / sizeof *Untouched, false);
    if (Model706) { testSweep(6.6, 4, -3); testSweep(66, 3, -1); testSweep(660, 2, 0); }
    else { testSweep(2.5, 4, 0); }
    testRangeStep();
    testHold();
    testRelative();
    testStatistics();
    testCsv();
    testSessionLog();
    testInvalid();
    testOtherFunctions();
    std::printf("jCal %s: %u checks, %u failures\n", failures ? "FAILED" : "OK", checks, failures);
    return failures ? 1 : 0;
}

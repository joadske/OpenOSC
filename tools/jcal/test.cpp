#include "openosc/measurement/dmm/session.hpp"
#include "../../test/support/dmm_wire.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <cstdio>
using namespace openosc::dmm;
using namespace dmm_test;
int main() {
    Session s;
    uint64_t us = 0;
    auto read = [&](const char *digits, const char *unit="V", unsigned flags=Automatic, Kind k=Kind::Dc) {
        Wire w(digits,unit,k,flags);
        assert(s.accept(w.bytes,sizeof w.bytes,us+=300000));
        assert(!strcmp(s.latest().mainText,digits));
        return s.displayed();
    };
    auto check = [](const Result &r,const char *expected) {
        if (strcmp(r.mainText,expected)) { fprintf(stderr,"%s != %s\n",r.mainText,expected); assert(false); }
    };
    check(read("4.9970"),"4.9967");
    check(read("-4.9970","V",0),"-4.9973");
    check(read("6.2000"),"6.1997");
    auto r=read("6.200");
    check(r,"6.199");
    assert(std::fabs(r.primary.si-6.1992)<1e-10 && r.rawMagnitude==6199);
    check(read("-29.994"),"-29.995");
    check(read("0.0000"),"0.0000");
    check(read("0L"),"0L");
    check(read("5.9970","V",Hold),"5.9967");
    check(read("12.345","mV"),"12.345");
    check(read("123.45","mV"),"123.45");
    check(read("123.45"),"123.45");
    check(read("900.0"),"900.0");
    check(read("1.2345","V",Automatic,Kind::Ac),"1.2345");
    check(read("1.2345","A"),"1.2345");
    check(read("1.2345","V",Relative),"1.2345");
    check(read("1.2345"),"1.2342");
    assert(s.relative(true));
    auto x=read("2.2345");
    assert(std::fabs(s.relative().apply(x).si-1)<1e-10);
    assert(s.relative(false));
    assert(s.hold(true));
    check(read("3.2345"),"2.2342");
    assert(s.hold(false));
    s.configureClamp(CurrentClamp::MillivoltsPerAmpere100);
    assert(std::fabs(read("1.0000").primary.si-10)<1e-10);
    puts("jCal OK");
}

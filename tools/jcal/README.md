# jCal Native for Johan's ZT706S, EEPROM Cal 3

Based on OpenOSC v0.24.8. The six DC trims in include/openosc/measurement/dmm/jcal.hpp are specific to this instrument. The 66 V correction is provisional. The defaults leave mV, 660 V and 1000 V unchanged. Never combine with another calibration plugin.

Run `bash tools/jcal/test.sh` from the repository root with a C++17 compiler, then `pio run -e zt706s_firmware` for the STM32 board. The test uses simulated controller packets and checks the default trims. Update expected values if you change the trims.

Session::view applies the offset and gain to absolute readings once per view. Raw packets and latest() remain original for diagnostics and warnings. The display rounds to the range resolution. Numeric SI values retain the sub-count correction. The meter's REL packets, zeros, nonnumeric readings, clamps, thermocouples and corrections crossing polarity or full scale are excluded. Local REL subtracts two displayed-path values.

After installation, verify both polarities and range transitions with a reference meter. Keep the official OSC image for rollback. Installing official firmware removes this change. For updates, apply this commit to a new branch from the next tag with git cherry-pick, then repeat the tests and build.

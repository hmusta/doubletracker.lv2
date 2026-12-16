// Test harness for the band-limited fractional delay (dsp/sincdelay.lib).
// Two inputs: the signal, and the delay as an audio-rate signal, so the unit
// tests can set exact static and moving delays. Built by `make test` with
// -I dsp.
//
// Faust assumes input signals lie in [-1, 1] and sizes delay lines from that,
// so the delay input is in units of SD_MAX samples (scaling by a power of two
// is exact in float).
sd = library("sincdelay.lib");

SD_MAX = 4096;  // keep in sync with SD_MAX in test_doubletracker.cpp

process(x, d) = sd.sincDelay(SD_MAX, d * SD_MAX, x);

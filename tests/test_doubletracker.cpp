/*
 * Copyright (C) 2026 Kamil Lulko <kamil.lulko@gmail.com>
 *
 * This file is part of DoubleTracker.
 *
 * DoubleTracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * DoubleTracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with DoubleTracker. If not, see <https://www.gnu.org/licenses/>.
 */

// Unit tests for the DoubleTracker DSP.
//
// Each test drives the Faust-generated class (built by `make test`) with a
// minimal synthetic signal chosen to expose one modelled phenomenon or one
// control, and checks measured properties of the output.
//
// Prints one line per test: PASS or FAIL and its name, followed on a failure
// by the measurements that were out of range. -v prints every measurement.
//
// Usage: run_tests [-v] <path to lv2/presets.ttl>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

// --- Minimal Faust architecture ---------------------------------------------

struct Meta {
    virtual ~Meta() {}
    virtual void declare(const char*, const char*) {}
};

struct UI {
    struct Control { std::string label; float* zone; float init, min, max; };
    std::vector<Control> controls;  // in buildUserInterface order
    virtual ~UI() {}
    virtual void openTabBox(const char*) {}
    virtual void openHorizontalBox(const char*) {}
    virtual void openVerticalBox(const char*) {}
    virtual void closeBox() {}
    virtual void addButton(const char* l, float* z) { controls.push_back({l, z, 0, 0, 1}); }
    virtual void addCheckButton(const char* l, float* z) { controls.push_back({l, z, 0, 0, 1}); }
    virtual void addVerticalSlider(const char* l, float* z, float i, float lo, float hi, float) { controls.push_back({l, z, i, lo, hi}); }
    virtual void addHorizontalSlider(const char* l, float* z, float i, float lo, float hi, float) { controls.push_back({l, z, i, lo, hi}); }
    virtual void addNumEntry(const char* l, float* z, float i, float lo, float hi, float) { controls.push_back({l, z, i, lo, hi}); }
    virtual void addHorizontalBargraph(const char*, float*, float, float) {}
    virtual void addVerticalBargraph(const char*, float*, float, float) {}
    virtual void addSoundfile(const char*, const char*, void**) {}
    virtual void declare(float*, const char*, const char*) {}
    float* zone(const std::string& label) {
        for (auto& c : controls) if (c.label == label) return c.zone;
        return nullptr;
    }
};

struct dsp {
    virtual ~dsp() {}
};

#include "doubletracker_dsp.h"
#undef FAUSTCLASS
#include "sincdelay_dsp.h"  // dsp/sincdelay.lib alone, from tests/sincdelay_test.dsp

// --- Test framework ----------------------------------------------------------

static bool g_verbose = false;
static std::vector<std::string> g_failures;  // failed checks of the current test

static std::string vformat(const char* fmt, va_list ap) {
    char buf[512];
    vsnprintf(buf, sizeof buf, fmt, ap);
    return buf;
}

// Records one measured property; a failure fails the current test.
static void check(bool ok, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
static void check(bool ok, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    std::string msg = vformat(fmt, ap);
    va_end(ap);
    if (!ok && std::find(g_failures.begin(), g_failures.end(), msg) == g_failures.end())
        g_failures.push_back(msg);
    if (g_verbose) printf("      [%s] %s\n", ok ? "ok" : "FAIL", msg.c_str());
}

// A measurement shown with -v only.
static void info(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void info(const char* fmt, ...) {
    if (!g_verbose) return;
    va_list ap;
    va_start(ap, fmt);
    printf("      %s\n", vformat(fmt, ap).c_str());
    va_end(ap);
}

// --- Running the DSP ---------------------------------------------------------

static const int SR = 48000;

struct Params {
    float timing = 0.5f, push = 0.5f, sensitivity = 0.5f, drift = 0.5f, output = 0.0f;
};

struct Stereo {
    std::vector<float> L, R;  // L = dry, R = wet
};

static Stereo run(const std::vector<float>& in, const Params& p, int sr = SR) {
    DoubleTrackerDSP d;
    d.init(sr);
    UI ui;
    d.buildUserInterface(&ui);
    // Faust drops a control from the UI when nothing uses it, so a missing one
    // means the knob has no effect.
    const std::pair<const char*, float> values[] = {{"Timing", p.timing}, {"Push", p.push},
        {"Sensitivity", p.sensitivity}, {"Drift", p.drift}, {"Output", p.output}};
    for (auto& v : values) {
        if (float* z = ui.zone(v.first)) *z = v.second;
        else check(false, "control '%s' exists (Faust drops controls nothing uses)", v.first);
    }
    Stereo out;
    out.L.resize(in.size());
    out.R.resize(in.size());
    const size_t B = 256;
    for (size_t i = 0; i < in.size(); i += B) {
        int n = (int)std::min(B, in.size() - i);
        float* ib[1] = {const_cast<float*>(in.data()) + i};
        float* ob[2] = {out.L.data() + i, out.R.data() + i};
        d.compute(n, ib, ob);
    }
    return out;
}

// The resampler alone: x delayed by d[n] samples. The test DSP takes the delay
// in units of SD_MAX samples, because Faust sizes delay lines assuming inputs
// lie in [-1, 1]. Returns the output, and in dq the delays the DSP actually
// received after rounding to float, so references can use exactly those.
static const int SD_MAX = 4096;  // keep in sync with tests/sincdelay_test.dsp
static std::vector<float> runSincDelay(const std::vector<float>& x, const std::vector<double>& d,
                                       std::vector<double>* dq = nullptr) {
    SincDelayDSP s;
    s.init(SR);
    std::vector<float> dn(d.size()), y(x.size());
    for (size_t i = 0; i < d.size(); i++) dn[i] = (float)(d[i] / SD_MAX);
    if (dq) {
        dq->resize(d.size());
        for (size_t i = 0; i < d.size(); i++) (*dq)[i] = (double)dn[i] * SD_MAX;
    }
    const size_t B = 256;
    for (size_t i = 0; i < x.size(); i += B) {
        int n = (int)std::min(B, x.size() - i);
        float* ib[2] = {const_cast<float*>(x.data()) + i, dn.data() + i};
        float* ob[1] = {y.data() + i};
        s.compute(n, ib, ob);
    }
    return y;
}

// --- Test signals ------------------------------------------------------------

static size_t secs(double s, int sr = SR) { return (size_t)std::llround(s * sr); }

static std::vector<float> whiteNoise(size_t n, float amp, uint32_t seed = 12345) {
    std::vector<float> v(n);
    uint32_t s = seed;
    for (auto& x : v) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;  // xorshift32
        x = amp * (float)((s / 4294967295.0) * 2.0 - 1.0);
    }
    return v;
}

static std::vector<float> sine(size_t n, double f, double amp, int sr = SR) {
    std::vector<float> v(n);
    for (size_t i = 0; i < n; i++) v[i] = (float)(amp * std::sin(2 * M_PI * f * i / sr));
    return v;
}

// Tone bursts: `count` bursts of `on` seconds, each preceded by `off` seconds of silence.
// The tone starts at zero phase with no fade, i.e. an instant attack.
static std::vector<float> bursts(int count, double off, double on, double f, double amp,
                                 std::vector<size_t>* starts = nullptr) {
    std::vector<float> v;
    for (int b = 0; b < count; b++) {
        v.resize(v.size() + secs(off), 0.0f);
        if (starts) starts->push_back(v.size());
        auto t = sine(secs(on), f, amp);
        v.insert(v.end(), t.begin(), t.end());
    }
    return v;
}

// --- Measurements ------------------------------------------------------------

static double db(double r) { return 20.0 * std::log10(r); }

static double rms(const std::vector<float>& v, size_t a, size_t b) {
    double s = 0;
    for (size_t i = a; i < b; i++) s += (double)v[i] * v[i];
    return std::sqrt(s / (double)(b - a));
}

static double rmsOf(const std::vector<double>& v) {
    double s = 0;
    for (double x : v) s += x * x;
    return v.empty() ? 0 : std::sqrt(s / v.size());
}

static double maxAbsOf(const std::vector<double>& v) {
    double m = 0;
    for (double x : v) m = std::max(m, std::fabs(x));
    return m;
}

static double meanOf(const std::vector<double>& v) {
    double s = 0;
    for (double x : v) s += x;
    return v.empty() ? 0 : s / v.size();
}

// Pitch of a near-sinusoid relative to f0, in cents, from upward zero crossings
// averaged over `periods` cycles (averaging suppresses saturation harmonics).
static std::vector<double> pitchCents(const std::vector<float>& y, double f0, size_t a, size_t b,
                                      int periods = 20) {
    std::vector<double> zc;
    for (size_t i = a; i + 1 < b; i++)
        if (y[i] <= 0 && y[i + 1] > 0) zc.push_back(i + y[i] / (double)(y[i] - y[i + 1]));
    std::vector<double> c;
    for (size_t k = 0; k + periods < zc.size(); k += periods) {
        double f = periods * (double)SR / (zc[k + periods] - zc[k]);
        double cents = 1200.0 * std::log2(f / f0);
        if (std::fabs(cents) < 200) c.push_back(cents);  // skip gaps between bursts
    }
    return c;
}

// Lag (ms) of y relative to x that maximises the normalised cross-correlation
// over a window, and that correlation's value.
struct Lag { double ms, corr; };
static Lag bestLag(const std::vector<float>& x, const std::vector<float>& y, size_t start,
                   size_t len, double minMs, double maxMs) {
    int dmin = (int)std::floor(minMs * 0.001 * SR), dmax = (int)std::ceil(maxMs * 0.001 * SR);
    double ex = 0;
    for (size_t i = 0; i < len; i++) ex += (double)x[start + i] * x[start + i];
    Lag best{0, -2};
    for (int d = dmin; d <= dmax; d++) {
        double s = 0, ey = 0;
        for (size_t i = 0; i < len; i++) {
            double yv = y[start + i + d];
            s += x[start + i] * yv;
            ey += yv * yv;
        }
        double c = s / std::sqrt(ex * ey + 1e-30);
        if (c > best.corr) best = {d * 1000.0 / SR, c};
    }
    return best;
}

// Amplitude of the component at f over [a, a+n), Hann-windowed.
static double toneAmp(const std::vector<float>& y, size_t a, size_t n, double f) {
    double re = 0, im = 0, wsum = 0;
    for (size_t i = 0; i < n; i++) {
        double w = 0.5 - 0.5 * std::cos(2 * M_PI * i / (n - 1));
        double ph = 2 * M_PI * f * (a + i) / SR;
        re += w * y[a + i] * std::cos(ph);
        im -= w * y[a + i] * std::sin(ph);
        wsum += w;
    }
    return 2.0 * std::sqrt(re * re + im * im) / wsum;
}

// Power spectrum of y[a, a+n), n a power of two, Blackman-Harris window
// (sidelobes below -92 dB). Bin k is at k * SR / n Hz.
static std::vector<double> powerSpectrum(const std::vector<float>& y, size_t a, size_t n) {
    std::vector<double> re(n), im(n, 0.0);
    for (size_t i = 0; i < n; i++) {
        double t = 2 * M_PI * i / (n - 1);
        re[i] = y[a + i] * (0.35875 - 0.48829 * std::cos(t) + 0.14128 * std::cos(2 * t) -
                            0.01168 * std::cos(3 * t));
    }
    for (size_t i = 1, j = 0; i < n; i++) {  // bit-reversal permutation
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { std::swap(re[i], re[j]); std::swap(im[i], im[j]); }
    }
    for (size_t len = 2; len <= n; len <<= 1) {  // iterative radix-2 FFT
        double ang = -2 * M_PI / len;
        for (size_t i = 0; i < n; i += len)
            for (size_t k = 0; k < len / 2; k++) {
                double c = std::cos(ang * k), s = std::sin(ang * k);
                size_t p = i + k, q = p + len / 2;
                double tr = re[q] * c - im[q] * s, ti = re[q] * s + im[q] * c;
                re[q] = re[p] - tr; im[q] = im[p] - ti;
                re[p] += tr; im[p] += ti;
            }
    }
    std::vector<double> pw(n / 2);
    for (size_t k = 0; k < n / 2; k++) pw[k] = re[k] * re[k] + im[k] * im[k];
    return pw;
}

// Two cascaded one-pole lowpasses; highpass = input minus that.
static std::vector<float> lowpass2(const std::vector<float>& x, double fc) {
    double a = 1 - std::exp(-2 * M_PI * fc / SR), y1 = 0, y2 = 0;
    std::vector<float> y(x.size());
    for (size_t i = 0; i < x.size(); i++) {
        y1 += a * (x[i] - y1);
        y2 += a * (y1 - y2);
        y[i] = (float)y2;
    }
    return y;
}
static std::vector<float> highpass2(const std::vector<float>& x, double fc) {
    auto lp = lowpass2(x, fc), lp2 = lowpass2(lp, fc);
    std::vector<float> y(x.size());
    for (size_t i = 0; i < x.size(); i++) y[i] = x[i] - lp2[i];  // 4th-order-ish split
    return y;
}

// --- Tests -------------------------------------------------------------------

static std::string g_presetsPath;

// Output knob: dry channel is the input times the Output gain, wet scales by the same gain.
static void testDryAndOutputGain() {
    auto x = whiteNoise(secs(2), 0.3f);
    Params p0, p6;
    p6.output = -6.0f;
    auto a = run(x, p0), b = run(x, p6);
    double g = std::pow(10.0, -6.0 / 20.0), dryErr0 = 0, dryErr6 = 0, wetErr = 0;
    for (size_t i = 0; i < x.size(); i++) {
        dryErr0 = std::max(dryErr0, (double)std::fabs(a.L[i] - x[i]));
        dryErr6 = std::max(dryErr6, std::fabs(b.L[i] - g * x[i]));
        wetErr = std::max(wetErr, std::fabs(b.R[i] - g * a.R[i]));
    }
    check(dryErr0 < 1e-6, "Output 0 dB: dry channel equals input (max error %.2e)", dryErr0);
    check(dryErr6 < 1e-5, "Output -6 dB: dry channel is input x %.4f (max error %.2e)", g, dryErr6);
    check(wetErr < 1e-5, "Output -6 dB: wet channel scaled by the same gain (max error %.2e)", wetErr);
}

// Micro-delay (Timing): the wet copy lags the dry by a slowly wandering amount
// whose range follows the documented formula and grows with Timing.
static void testMicroDelayTiming() {
    auto x = whiteNoise(secs(60), 0.1f);
    double prevMean = -1;
    for (float t : {0.0f, 0.5f, 1.0f}) {
        Params p;
        p.timing = t;
        p.push = 0;   // allpasses reduce to a fixed 8-sample delay
        p.drift = 0;  // pitch delay fixed at its 5 ms centre
        auto y = run(x, p);
        double minMs = 5 + t * 15, maxMs = 15 + t * 45;
        double fixedMs = 5.0 + 8000.0 / SR;  // pitch-delay centre + allpass delay
        double lo = minMs + 0.1 * (maxMs - minMs) - 2 + fixedMs;
        double hi = minMs + 0.9 * (maxMs - minMs) + 2 + fixedMs;
        std::vector<double> lags;
        for (double s = 1; s + 0.2 < 60; s += 1) lags.push_back(bestLag(y.L, y.R, secs(s), 2048, 0, 80).ms);
        double mn = *std::min_element(lags.begin(), lags.end());
        double mx = *std::max_element(lags.begin(), lags.end());
        double mean = meanOf(lags);
        check(mn >= lo - 1 && mx <= hi + 1,
              "Timing %.1f: wet lag %.1f-%.1f ms (mean %.1f) within model range %.1f-%.1f ms", t, mn,
              mx, mean, lo, hi);
        check(mx - mn > 2.0, "Timing %.1f: lag wanders over time (%.1f ms span)", t, mx - mn);
        if (prevMean >= 0) check(mean > prevMean + 3, "Timing %.1f: mean lag above lower Timing's", t);
        prevMean = mean;
    }
}

// Allpass phase shifting (Push): the allpass chain smears the wet copy's
// phase, more so as Push rises. Compared against the wet output at Push 0:
// Timing and Drift follow the same deterministic path in both runs, so the
// allpass chain is the only difference (at Push 0 it is a plain 8-sample delay).
static void testAllpassPush() {
    auto x = whiteNoise(secs(30), 0.1f);
    Params p0;
    p0.push = 0;
    auto ref = run(x, p0).R;
    std::vector<double> corr;
    for (float push : {0.0f, 0.25f, 0.5f, 1.0f}) {
        Params p;
        p.push = push;
        auto y = run(x, p);
        std::vector<double> c;
        for (double s = 1; s + 0.2 < 30; s += 0.5) c.push_back(bestLag(ref, y.R, secs(s), 2048, -2, 2).corr);
        corr.push_back(meanOf(c));
        info("Push %.2f: wet correlation with the Push 0 wet %.3f (min %.3f)", push, corr.back(),
             *std::min_element(c.begin(), c.end()));
    }
    check(corr[0] > 0.9999, "Push 0 reproduces itself (%.5f)", corr[0]);
    check(corr[1] < 0.98, "Push 0.25 already changes the phase (correlation %.3f < 0.98)", corr[1]);
    check(corr[2] < corr[1] - 0.05 && corr[3] < corr[2] - 0.05,
          "phase smearing grows with Push (correlation %.3f > %.3f > %.3f)", corr[1], corr[2], corr[3]);
}

// Pitch modulation (Drift): pitch wobble of the wet copy of a steady sine
// scales with Drift; at 0 only the micro-delay's slow wander remains.
static void testPitchDrift() {
    auto x = sine(secs(40), 1000, 0.3);
    std::vector<double> r;
    for (float d : {0.0f, 0.5f, 1.0f}) {
        Params p;
        p.drift = d;
        p.push = 0;
        auto y = run(x, p);
        auto c = pitchCents(y.R, 1000, secs(2), x.size());
        r.push_back(rmsOf(c));
        info("Drift %.1f: wet pitch wobble %.1f cents RMS, %.1f peak", d, r.back(), maxAbsOf(c));
    }
    check(r[0] < 2.5, "Drift 0: little pitch wobble left (%.1f cents RMS < 2.5)", r[0]);
    check(r[1] > 3.5 && r[1] < 8, "Drift 0.5: %.1f cents RMS, within 3.5-8", r[1]);
    check(r[2] > 1.5 * r[1], "Drift 1: wobble well above Drift 0.5 (%.1f vs %.1f cents RMS)", r[2], r[1]);
}

// Onset detection (Sensitivity, dB scale) and sustain-dependent drift: when
// attacks are detected, pitch drift is gentler just after them. A -20 dBFS tone
// is above the -30 dBFS threshold at Sensitivity 0.5, below -12 dBFS at 0.2.
static void testSensitivityAndSustainDrift() {
    std::vector<size_t> starts;
    auto x = bursts(20, 1.5, 1.5, 1000, 0.1, &starts);
    std::vector<double> early;
    for (float s : {0.2f, 0.5f}) {
        Params p;
        p.sensitivity = s;
        p.drift = 1;
        p.push = 0;
        p.timing = 0;
        auto y = run(x, p);
        std::vector<double> e;
        for (size_t st : starts) {
            auto c = pitchCents(y.R, 1000, st + secs(0.05), st + secs(0.3));
            e.insert(e.end(), c.begin(), c.end());
        }
        early.push_back(rmsOf(e));
        info("Sensitivity %.1f (threshold %.0f dBFS): drift 50-300 ms after attacks %.2f cents RMS", s,
             -60.0 * s, early.back());
    }
    check(early[1] < 0.85 * early[0],
          "detected attacks ease the drift right after them (%.2f < 0.85 x %.2f cents RMS)", early[1],
          early[0]);
}

// Spectral tilt: the wet copy's high band wanders against its low band by up to
// about +/-1.1 dB, slowly; the tilt takes 14-32 s per cycle, so 2 s windows
// follow it. The wander is measured around its mean, which itself must be near
// 0 dB: the band-limited delay lines keep the high band intact. (Linear
// interpolation lost about 1.7 dB above 2.5 kHz, varying with the fractional
// delay.)
static void testSpectralTilt() {
    auto x = whiteNoise(secs(120), 0.05f);
    Params p;
    p.push = 0;
    p.drift = 0;
    auto y = run(x, p);
    auto dh = highpass2(y.L, 2500), wh = highpass2(y.R, 2500);
    auto dl = lowpass2(y.L, 200), wl = lowpass2(y.R, 200);
    std::vector<double> tilt;
    for (double s = 1; s + 2 <= 120; s += 2) {
        size_t a = secs(s), b = secs(s + 2);
        tilt.push_back(db(rms(wh, a, b) / rms(dh, a, b)) - db(rms(wl, a, b) / rms(dl, a, b)));
    }
    double mean = meanOf(tilt);
    check(std::fabs(mean) < 0.4, "no high-band loss in the wet path (mean tilt %+.2f dB, limit +/-0.4)", mean);
    double mn = *std::min_element(tilt.begin(), tilt.end()) - mean;
    double mx = *std::max_element(tilt.begin(), tilt.end()) - mean;
    check(mx - mn > 0.8, "high band wanders against the low band (span %.2f dB > 0.8)", mx - mn);
    check(mn > -1.4 && mx < 1.4, "wander stays within about +/-1.1 dB of its mean (%.2f..%+.2f dB)", mn, mx);
}

// Asymmetric saturation: x - 0.15x^2 - 0.2x^3 adds a 2nd harmonic at 0.075*A
// and a 3rd at 0.05*A^2 relative to the fundamental; the dry channel has none.
// The transient softener also adds a level-independent 3rd harmonic (its 1 ms
// envelope ripples with the waveform; about -44 dB at 500 Hz, -30 dB at 82 Hz),
// so the 3rd is only checked at a level where the saturation dominates. The
// 2nd harmonic comes from the saturation alone. A 0.1 s window tolerates the
// wet copy's slight pitch wander.
static void testSaturation() {
    double h2[2], h3[2];
    double amps[2] = {0.5, 0.25};
    for (int k = 0; k < 2; k++) {
        double A = amps[k];
        auto x = sine(secs(3), 500, A);
        Params p;
        p.push = 0;
        p.drift = 0;
        p.timing = 0;
        auto y = run(x, p);
        size_t a = secs(2), n = secs(0.1);
        double f1 = toneAmp(y.R, a, n, 500);
        h2[k] = db(toneAmp(y.R, a, n, 1000) / f1);
        h3[k] = db(toneAmp(y.R, a, n, 1500) / f1);
        double e2 = db(0.075 * A), e3 = db(0.05 * A * A);
        check(std::fabs(h2[k] - e2) < 2.5, "A=%.2f: 2nd harmonic %.1f dB (model %.1f)", A, h2[k], e2);
        if (k == 0) check(std::fabs(h3[k] - e3) < 2.0, "A=%.2f: 3rd harmonic %.1f dB (model %.1f)", A, h3[k], e3);
        else info("A=%.2f: 3rd harmonic %.1f dB (saturation alone %.1f; transient softener adds a floor)", A, h3[k], e3);
        double dry2 = db(toneAmp(y.L, a, n, 1000) / toneAmp(y.L, a, n, 500) + 1e-12);
        check(dry2 < -90, "A=%.2f: dry channel stays clean (2nd harmonic %.0f dB)", A, dry2);
    }
    check(std::fabs((h2[0] - h2[1]) - 6.0) < 1.5, "2nd harmonic grows 6 dB per 6 dB of level (%.1f dB)",
          h2[0] - h2[1]);
}

// Transient softener and the +1.5 dB wet bias: an instant attack is let
// through at 75% gain for its first ~10 ms, then the wet copy settles 1.5 dB
// above the dry.
static void testTransientSoftenerAndBias() {
    std::vector<size_t> starts;
    auto x = bursts(1, 1.0, 1.0, 1000, 0.05, &starts);
    Params p;
    p.push = 0;
    p.drift = 0;
    auto y = run(x, p);
    size_t on = starts[0];
    while (on < y.R.size() && std::fabs(y.R[on]) < 0.005) on++;  // wet onset (after its delay)
    double early = 0, late = 0;
    for (size_t i = on; i < on + secs(0.008); i++) early = std::max(early, (double)std::fabs(y.R[i]));
    for (size_t i = on + secs(0.3); i < on + secs(0.4); i++) late = std::max(late, (double)std::fabs(y.R[i]));
    check(early / late > 0.70 && early / late < 0.80, "first 8 ms of the attack at %.0f%% of sustained level (model 75%%)",
          100 * early / late);

    auto t = sine(secs(6), 500, 0.05);  // quiet, so saturation doesn't compress it
    auto z = run(t, p);
    double bias = db(rms(z.R, secs(2), secs(6)) / rms(z.L, secs(2), secs(6)));
    check(std::fabs(bias - 1.5) < 0.3, "wet sits %.2f dB above dry on a sustained 500 Hz tone (model +1.5)", bias);
}

// Mono compatibility 1: notes starting after silence must not make the wet copy
// glide in pitch. Summed with the dry signal, a glide beats like a chorus.
static void testMonoNoAttackGlide() {
    std::vector<size_t> starts;
    auto x = bursts(15, 2.0, 2.0, 1000, 0.3, &starts);
    Params p;  // defaults
    auto y = run(x, p);
    std::vector<double> post, sus;
    for (size_t st : starts) {
        auto a = pitchCents(y.R, 1000, st + secs(0.1), st + secs(0.5));
        auto b = pitchCents(y.R, 1000, st + secs(0.6), st + secs(1.9));
        post.insert(post.end(), a.begin(), a.end());
        sus.insert(sus.end(), b.begin(), b.end());
    }
    info("pitch offset 0.1-0.5 s after attacks: %.1f cents RMS, %.1f peak", rmsOf(post), maxAbsOf(post));
    info("pitch offset later in the notes:      %.1f cents RMS, %.1f peak", rmsOf(sus), maxAbsOf(sus));
    // Without onset detection the two are statistically equal; with it, drift is
    // gentler after attacks. The pre-fix glide measured 2.4x (RMS) and 2.7x (peak).
    check(rmsOf(post) <= 1.25 * rmsOf(sus), "no extra detune after attacks (RMS %.1f <= 1.25 x %.1f cents)",
          rmsOf(post), rmsOf(sus));
    check(maxAbsOf(post) <= 1.4 * maxAbsOf(sus), "no detune spike after attacks (peak %.1f <= 1.4 x %.1f cents)",
          maxAbsOf(post), maxAbsOf(sus));
}

// Mono compatibility 2: summing dry and wet must not cancel (or reinforce) on
// average, i.e. they must behave like two separate takes. Checked on noise
// below 300 Hz, where guitar fundamentals sit. (Broadband noise can't show it:
// with a delay of a sample or more, comb peaks and notches average out.)
static void testMonoSumLevel() {
    auto low = lowpass2(lowpass2(whiteNoise(secs(30), 0.3f, 777), 300), 300);
    Params def, realistic;
    realistic.timing = 0.3f; realistic.push = 0.15f; realistic.drift = 0.35f;
    const std::pair<const char*, Params> settings[] = {{"defaults", def}, {"Realistic", realistic}};
    for (auto& st : settings) {
        auto y = run(low, st.second);
        double el = 0, er = 0, em = 0;
        for (size_t i = secs(1); i < y.L.size(); i++) {
            el += (double)y.L[i] * y.L[i];
            er += (double)y.R[i] * y.R[i];
            double m = (double)y.L[i] + y.R[i];
            em += m * m;
        }
        double r = 10 * std::log10(em / (el + er));
        check(std::fabs(r) < 1.0, "%s: mono sum below 300 Hz %.2f dB from the sum of channel powers (within +/-1)",
              st.first, r);
    }
}

// Stability: finite, bounded output and silence after the input stops, at
// extreme settings and the common sample rates.
static void testStability() {
    Params lo, hi, def;
    lo.timing = lo.push = lo.sensitivity = lo.drift = 0; lo.output = -12;
    hi.timing = hi.push = hi.sensitivity = hi.drift = 1; hi.output = 6;
    const std::pair<const char*, Params> settings[] = {{"all min", lo}, {"defaults", def}, {"all max", hi}};
    for (int sr : {44100, 48000, 96000, 192000}) {
        for (auto& s : settings) {
            auto x = whiteNoise(secs(20, sr), 0.5f);
            x.resize(x.size() + secs(3, sr), 0.0f);
            auto y = run(x, s.second, sr);
            bool finite = true;
            double peak = 0, tail = 0;
            for (size_t i = 0; i < x.size(); i++) {
                if (!std::isfinite(y.L[i]) || !std::isfinite(y.R[i])) finite = false;
                peak = std::max(peak, (double)std::fabs(y.R[i]));
                if (i >= x.size() - secs(1, sr)) tail = std::max(tail, (double)std::fabs(y.R[i]));
            }
            check(finite && peak < 4 && tail < 1e-4, "%6d Hz, %-8s: finite, wet peak %.2f, silent tail %.1e",
                  sr, s.first, peak, tail);
        }
    }
}

// --- Resampler (sincDelay) ---------------------------------------------------
// The wet path reads both of its moving delay lines through a 32-tap
// Kaiser-windowed sinc. These tests drive it alone, with exact delays, and
// compare against the ideal band-limited delay.

// Error of the resampler against the ideal delay, for 0.5*cos(2*pi*fRel*n)
// delayed by d[n] samples: 10*log10(error power / signal power).
static double resamplerErrorDb(double fRel, const std::vector<double>& d) {
    std::vector<float> x(d.size());
    for (size_t n = 0; n < x.size(); n++) x[n] = (float)(0.5 * std::cos(2 * M_PI * fRel * n));
    std::vector<double> dq;
    auto y = runSincDelay(x, d, &dq);
    double e = 0, s = 0;
    for (size_t n = SD_MAX + 64; n < x.size(); n++) {  // after the buffer has filled
        double ref = 0.5 * std::cos(2 * M_PI * fRel * (n - dq[n]));
        e += (y[n] - ref) * (y[n] - ref);
        s += ref * ref;
    }
    return 10 * std::log10(e / s + 1e-30);
}

static const double kResamplerFreqs[] = {0.0, 0.002, 0.02, 0.1, 0.2, 0.3, 0.4};  // x SR

// Whole-sample delays need no interpolation: the kernel is 1 at the read point
// and 0 at every other tap, so the output is the input shifted.
static void testResamplerIntegerDelays() {
    auto x = whiteNoise(secs(0.5), 0.5f, 99);
    for (double d : {16.0, 100.0, 4000.0}) {
        auto y = runSincDelay(x, std::vector<double>(x.size(), d));
        double err = 0;
        for (size_t n = SD_MAX + 64; n < x.size(); n++) err = std::max(err, (double)std::fabs(y[n] - x[n - (size_t)d]));
        check(err < 1e-5, "delay %4.0f: output is the input %.0f samples earlier (max error %.1e)", d, d, err);
    }
}

// Fractional delays: flat and accurate from DC to 0.4 x SR (17.6 kHz at
// 44.1 kHz). Linear interpolation loses 3 dB at 0.25 x SR halfway between
// samples, which shows here as an error near -10 dB.
static void testResamplerFractionalDelays() {
    for (double d : {16.5, 100.25, 100.5, 100.77, 100.999}) {
        double worst = -999, worstF = 0;
        for (double f : kResamplerFreqs) {
            double e = resamplerErrorDb(f, std::vector<double>(secs(0.5), d));
            info("      delay %.3f, %.3f x SR: error %.1f dB", d, f, e);
            if (e > worst) { worst = e; worstF = f; }
        }
        check(worst < -70, "delay %.3f: error at most %.1f dB from DC to 0.4 x SR (worst at %.3f x SR; limit -70)",
              d, worst, worstF);
    }
}

// Moving delays, like the plugin's: the output must be the input read at the
// moving position, i.e. a clean Doppler shift. Linear interpolation leaves
// images that the motion shifts off the tone (about -26 dB at 0.19 x SR).
static void testResamplerMovingDelays() {
    const size_t n = secs(1.0);
    std::vector<double> up(n), down(n), wobble(n);
    for (size_t i = 0; i < n; i++) {
        up[i] = 200 + 0.005 * i;      // +0.005 samples per sample: about 9 cents flat
        down[i] = 1000 - 0.02 * i;    // -0.02: about 34 cents sharp, down to 40 samples
        wobble[i] = 300 + 250 * std::sin(2 * M_PI * 0.7 * i / SR);  // up to +/-0.023
    }
    const std::pair<const char*, std::vector<double>*> cases[] = {
        {"rising delay", &up}, {"falling delay", &down}, {"wobbling delay", &wobble}};
    for (auto& c : cases) {
        double worst = -999, worstF = 0;
        for (double f : kResamplerFreqs) {
            double e = resamplerErrorDb(f, *c.second);
            info("      %s, %.3f x SR: error %.1f dB", c.first, f, e);
            if (e > worst) { worst = e; worstF = f; }
        }
        check(worst < -70, "%s: error at most %.1f dB from DC to 0.4 x SR (worst at %.3f x SR; limit -70)",
              c.first, worst, worstF);
    }
}

// The kernel needs 16 samples on either side of the read point, so delays
// below 16 samples clamp to 16; delays past the line's length clamp to it.
static void testResamplerClamping() {
    auto x = whiteNoise(secs(0.5), 0.5f, 7);
    const std::pair<double, double> cases[] = {{0.0, 16}, {-50.0, 16}, {15.3, 16}, {5000.0, SD_MAX}};
    for (auto& c : cases) {
        auto y = runSincDelay(x, std::vector<double>(x.size(), c.first));
        double err = 0;
        for (size_t n = SD_MAX + 64; n < x.size(); n++)
            err = std::max(err, std::isfinite(y[n]) ? (double)std::fabs(y[n] - x[n - (size_t)c.second]) : 1e9);
        check(err < 1e-5, "delay %.1f clamps to %.0f samples (max error %.1e)", c.first, c.second, err);
    }
}

// In the plugin: with the modulation knobs at 0 the delays still wander a
// little. A pure high tone must come out as that tone with no inharmonic
// energy around it. Linear interpolation left -42 dB at 9 kHz and -37 dB at
// 13 kHz; the sinc leaves less than -60 dB.
static void testWetNoInterpolationImages() {
    Params p;
    p.timing = 0;
    p.push = 0;
    p.drift = 0;
    const size_t N = 32768;
    const double bin = (double)SR / N, guard = 120;  // Hz around each harmonic: the tone's own drift
    for (double f : {9000.0, 13000.0}) {
        auto y = run(sine(secs(3), f, 0.01), p);
        auto pw = powerSpectrum(y.R, secs(2), N);
        double tone = 0, other = 0;
        for (size_t k = 1; k < N / 2; k++) {
            double hz = k * bin;
            int h = 0;  // harmonic number this bin belongs to, folded at Nyquist; 0 = none
            for (int j = 1; j <= 5 && !h; j++) {
                double fh = std::fmod(j * f, (double)SR);
                if (fh > SR / 2.0) fh = SR - fh;
                if (std::fabs(hz - fh) < guard) h = j;
            }
            if (h == 1) tone += pw[k];
            else if (h == 0 && hz > 20) other += pw[k];
        }
        double rel = 10 * std::log10(other / tone);
        check(rel < -55, "%.0f Hz tone: inharmonic energy %.1f dB below the tone (limit -55)", f, rel);
    }
}

// The factory presets must name every control by the symbol faust2lv2 gives it
// (<label>_<index>, indexed in UI order) and stay within each control's range.
static void testPresetsMatchControls() {
    DoubleTrackerDSP d;
    d.init(SR);
    UI ui;
    d.buildUserInterface(&ui);
    std::map<std::string, std::pair<float, float>> ports;
    for (size_t i = 0; i < ui.controls.size(); i++)
        ports[ui.controls[i].label + "_" + std::to_string(i)] = {ui.controls[i].min, ui.controls[i].max};

    std::ifstream f(g_presetsPath);
    check((bool)f, "presets file %s readable", g_presetsPath.c_str());
    if (!f) return;
    std::stringstream ss;
    ss << f.rdbuf();
    std::string ttl = ss.str();
    std::regex presetRe(R"re(rdfs:label\s+"([^"]+)")re");
    std::regex portRe(R"re(lv2:symbol\s+"([^"]+)"\s*;\s*pset:value\s+([-+0-9.eE]+))re");
    // Split per preset at each rdfs:label.
    std::vector<std::pair<std::string, size_t>> presets;
    for (auto it = std::sregex_iterator(ttl.begin(), ttl.end(), presetRe); it != std::sregex_iterator(); ++it)
        presets.push_back({(*it)[1], (size_t)it->position()});
    check(!presets.empty(), "found %zu preset(s)", presets.size());
    for (size_t k = 0; k < presets.size(); k++) {
        size_t a = presets[k].second, b = k + 1 < presets.size() ? presets[k + 1].second : ttl.size();
        std::string body = ttl.substr(a, b - a);
        std::map<std::string, double> vals;
        for (auto it = std::sregex_iterator(body.begin(), body.end(), portRe); it != std::sregex_iterator(); ++it)
            vals[(*it)[1]] = std::stod((*it)[2]);
        bool same = vals.size() == ports.size();
        for (auto& v : vals) same = same && ports.count(v.first);
        std::string names;
        for (auto& pt : ports) names += pt.first + " ";
        check(same, "'%s' sets exactly the plugin's controls: %s", presets[k].first.c_str(), names.c_str());
        for (auto& v : vals)
            if (ports.count(v.first))
                check(v.second >= ports[v.first].first && v.second <= ports[v.first].second,
                      "'%s' %s = %g within %g..%g", presets[k].first.c_str(), v.first.c_str(), v.second,
                      ports[v.first].first, ports[v.first].second);
    }
}

int main(int argc, char** argv) {
    int arg = 1;
    if (arg < argc && std::string(argv[arg]) == "-v") { g_verbose = true; arg++; }
    if (arg >= argc) {
        fprintf(stderr, "usage: %s [-v] <lv2/presets.ttl>\n", argv[0]);
        return 2;
    }
    g_presetsPath = argv[arg];
    const std::pair<const char*, std::function<void()>> tests[] = {
        {"Output gain and dry passthrough", testDryAndOutputGain},
        {"Micro-delay follows Timing", testMicroDelayTiming},
        {"Allpass phase shifting follows Push", testAllpassPush},
        {"Pitch modulation follows Drift", testPitchDrift},
        {"Onset detection (Sensitivity) eases drift after attacks", testSensitivityAndSustainDrift},
        {"Spectral tilt", testSpectralTilt},
        {"Asymmetric saturation", testSaturation},
        {"Transient softener and wet gain bias", testTransientSoftenerAndBias},
        {"Mono: no pitch glide after attacks", testMonoNoAttackGlide},
        {"Mono: no average cancellation", testMonoSumLevel},
        {"Stability across settings and sample rates", testStability},
        {"Resampler: whole-sample delays are exact", testResamplerIntegerDelays},
        {"Resampler: fractional delays are flat and accurate", testResamplerFractionalDelays},
        {"Resampler: moving delays give a clean Doppler shift", testResamplerMovingDelays},
        {"Resampler: delays clamp to the line's range", testResamplerClamping},
        {"Wet path: no interpolation images around high tones", testWetNoInterpolationImages},
        {"Presets match the controls", testPresetsMatchControls},
    };
    int total = (int)(sizeof(tests) / sizeof(tests[0])), failed = 0;
    for (auto& t : tests) {
        if (g_verbose) printf("%s\n", t.first);
        g_failures.clear();
        t.second();
        if (g_failures.empty()) {
            printf("PASS  %s\n", t.first);
        } else {
            failed++;
            printf("FAIL  %s\n", t.first);
            for (auto& f : g_failures) printf("        %s\n", f.c_str());
        }
        fflush(stdout);
    }
    printf("\n%d/%d tests passed\n", total - failed, total);
    return failed ? 1 : 0;
}

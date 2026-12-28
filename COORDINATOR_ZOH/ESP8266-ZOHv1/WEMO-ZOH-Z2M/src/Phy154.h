// SPDX-License-Identifier: GPL-3.0-or-later
// 2.4 GHz IEEE 802.15.4 O-QPSK PHY. Build the waveform before entering the
// timing-critical transmit loop. No GPIO, driver or NimBLE dependencies.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace phy154 {

// Reflected x^16+x^12+x^5+1, initial remainder zero, low FCS octet first.
inline uint16_t crc(const uint8_t* p, size_t n) {
    uint16_t r = 0;
    while (n--) {
        r ^= *p++;
        for (unsigned k = 0; k < 8; ++k)
            r = uint16_t((r >> 1) ^ ((r & 1u) ? 0x8408u : 0u));
    }
    return r;
}

namespace detail {
// Table 24, IEEE 802.15.4-2006. Chip c0 is bit 31. Symbols 1..7 are
// four-chip rotations of symbol zero. Symbols 8..15 invert the odd chips.
inline uint32_t spread(unsigned symbol) {
    const unsigned shift = (symbol & 7u) * 4u;
    const uint32_t seq = 0xd9c3522eu;
    const uint32_t rotated = shift ? (seq >> shift) | (seq << (32 - shift)) : seq;
    return rotated ^ ((symbol & 8u) ? 0x55555555u : 0u);
}

inline unsigned chip(const uint8_t* psdu, unsigned len, unsigned k) {
    const unsigned i = k >> 6;
    const unsigned b = i < 4 ? 0 : i == 4 ? 0xa7 : i == 5 ? len : psdu[i - 6];
    return (spread((k & 32u) ? (b >> 4) : (b & 15u)) >> (31u - (k & 31u))) & 1u;
}

// One turn is 2^32. A quarter-wave suffices for a 7-bit DAC.
inline int sinQ14(uint32_t phase) {
    static const int16_t quarter[65] = {
        0, 402, 804, 1205, 1606, 2006, 2404, 2801, 3196, 3590,
        3981, 4370, 4756, 5139, 5520, 5897, 6270, 6639, 7005, 7366,
        7723, 8076, 8423, 8765, 9102, 9434, 9760, 10080, 10394, 10702,
        11003, 11297, 11585, 11866, 12140, 12406, 12665, 12916, 13160, 13395,
        13623, 13842, 14053, 14256, 14449, 14635, 14811, 14978, 15137, 15286,
        15426, 15557, 15679, 15791, 15893, 15986, 16069, 16143, 16207, 16261,
        16305, 16340, 16364, 16379, 16384
    };
    const unsigned n = (phase + (1u << 23)) >> 24;
    const unsigned i = n & 63u;
    const int v = quarter[(n & 64u) ? 64u - i : i];
    return (n & 128u) ? -v : v;
}

inline int scaled(int value, unsigned radius) {
    const int absValue = value < 0 ? -value : value;
    const int mag = (absValue * int(radius) + 8192) >> 14;
    return value < 0 ? -mag : mag;
}

// Even chips start a half-sine on I and odd chips on Q. During one chip
// the older axis decays as cos(theta), the new one rises as sin(theta).
// Their sum follows a quarter-circle. At the frame edges one axis is absent.
inline int component(const uint8_t* data, unsigned len, int k, uint32_t theta,
                     uint32_t carrier, unsigned radius, bool q) {
    const uint32_t right = 1u << 30;
    const int chips = int(64u * (len + 6u));
    if (k < 0 || k > chips) return 0;
    const uint32_t projection = carrier + (q ? 0u : right);
    if (k == 0 || k == chips) {
        const unsigned last = k ? unsigned(k - 1) : 0;
        const int weight = sinQ14(k ? right - theta : theta);
        const uint32_t axis = k ? right : 0u;
        const int v = (sinQ14(axis + projection) * weight) / 16384;
        return scaled(chip(data, len, last) ? v : -v, radius);
    }
    const unsigned prev = chip(data, len, unsigned(k - 1));
    const unsigned curr = chip(data, len, unsigned(k));
    const uint32_t axis = ((k & 1) ? 0u : right) + (prev ? 0u : 2u * right);
    const bool ccw = (k & 1) ? (prev == curr) : (prev != curr);
    return scaled(sinQ14(axis + (ccw ? theta : 0u - theta) + projection), radius);
}
} // namespace detail

// PSDU includes both FCS octets. maxPairs counts I/Q pairs, not uint32_t
// words. Each word is I0,Q0,I1,Q1, low byte first. A positive skew means
// the Q latch occurs later than I. polarity=+1 compensates the inverted Q DAC.
inline unsigned modulate(const uint8_t* psdu, unsigned len, uint32_t* packed,
                         unsigned maxPairs, unsigned cx, unsigned cy, unsigned radius,
                         int skewNs, int hz, int polarity) {
    if (!psdu || !packed || len < 2 || len > 127 || cx > 127 || cy > 127 ||
        !radius || radius > cx || radius > cy || radius > 127 - cx || radius > 127 - cy ||
        skewNs <= -500 || skewNs >= 500 || hz < -500000 || hz > 500000 ||
        (polarity != -1 && polarity != 1)) return 0;
    const unsigned pairs = (len + 6u) * 64u;
    if (pairs > maxPairs) return 0;
    const int64_t oneTurn = 4294967296LL;
    const uint32_t step = uint32_t(int64_t(hz) * oneTurn / 2000000);
    const uint32_t offset = uint32_t(int64_t(hz) * oneTurn * skewNs / 1000000000);
    const int qTime = 250 + skewNs;
    const int displacement = qTime < 0 ? -1 : qTime >= 500 ? 1 : 0;
    const uint32_t thetaQ = uint32_t((qTime - 500 * displacement) * (oneTurn / 4) / 500);
    uint32_t phase = 0;
    for (unsigned k = 0; k < pairs; k += 2) {
        uint32_t word = 0;
        for (unsigned j = 0; j < 2; ++j) {
            const int t = int(k + j);
            const int i = detail::component(psdu, len, t, 1u << 29, phase, radius, false);
            const int q = detail::component(psdu, len, t + displacement, thetaQ,
                                            phase + offset, radius, true);
            const uint32_t sample = uint32_t(int(cx) + i) | (uint32_t(int(cy) - polarity*q) << 8);
            word |= sample << (16u * j);
            phase += step;
        }
        packed[k / 2] = word;
    }
    return pairs;
}

namespace detail {
inline unsigned countBits(uint32_t x) {
    x -= (x >> 1) & 0x55555555u;
    x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
    x = (x + (x >> 4)) & 0x0f0f0f0fu;
    return (x * 0x01010101u) >> 24;
}
inline int adc(uint32_t v) { return int((v & 1023u) ^ 512u) - 512; }
struct IQ { int i, q; };

struct Receiver {
    const volatile uint32_t* raw;
    unsigned count, period;
    int dcI, dcQ;
    bool invert;
    uint32_t codes[16];

    void init(int ifMHz, int polarity) {
        // At a separation of Tc = 500 ns an integer MHz IF contributes
        // exactly 0 or pi. A conjugated Q axis flips the sign once more.
        invert = (polarity == 1) != ((ifMHz % 2) != 0);
        int si = 0, sq = 0;
        for (unsigned j = 0; j < count; ++j) {
            const uint32_t v = raw[j];
            si += adc(v);
            sq += adc(v >> 10);
        }
        dcI = (3 * si) / int(count);
        dcQ = (3 * sq) / int(count);
        for (unsigned s = 0; s < 16; ++s) {
            const uint32_t pn = spread(s);
            // Sign of the phase increment from chip k to chip k+1.
            // Drop the final increment because it crosses a symbol boundary.
            codes[s] = (pn ^ (pn << 1) ^ 0xaaaaaaaau) >> 1;
        }
    }

    IQ point(unsigned t) const {
        // Short boxcar. Caller guarantees 1 <= t < count - 1.
        const uint32_t a = raw[t-1], b = raw[t], c = raw[t+1];
        IQ p = {adc(a)+adc(b)+adc(c)-dcI,
                adc(a>>10)+adc(b>>10)+adc(c>>10)-dcQ};
        return p;
    }

    void advance(IQ &a, unsigned t, uint32_t &bits, uint32_t &valid) const {
        const IQ b = point(t);
        const int cross = a.i*b.q - a.q*b.i;
        const int dot = a.i*b.i + a.q*b.q;
        a = b;
        bits = (bits << 1) | unsigned((cross > 0) != invert);
        // Erase decisions closer to 0 or pi than to +/- pi/2. This also
        // handles signals from a DAC that holds samples for a whole chip.
        valid = (valid << 1) | unsigned((cross < 0 ? -cross : cross) > (dot < 0 ? -dot : dot));
    }

    int symbol(unsigned start, unsigned &matches, unsigned &total) const {
        unsigned t = start + period;
        IQ a = point(t);
        uint32_t bits = 0, valid = 0;
        // Ignore the last two chip transitions, allowing the last captured
        // sample to precede the end of the very last pulse.
        for (unsigned j = 0; j < 30; ++j) {
            t += period;
            advance(a, t, bits, valid);
        }
        unsigned best = 32;
        int winner = -1;
        for (unsigned s = 0; s < 16; ++s) {
            const unsigned d = countBits((bits ^ (codes[s] >> 1)) & valid);
            if (d < best) { winner = int(s); best = d; }
            else if (d == best) winner = -1;
        }
        const unsigned used = countBits(valid);
        if (winner < 0 || used < 8 || 4 * best > used) return -1;
        matches += used - best;
        total += used;
        return winner;
    }

    int octet(unsigned t, unsigned &matches, unsigned &total) const {
        if (t + 63 * period + 1 >= count) return -1;
        const int lo = symbol(t, matches, total);
        if (lo < 0) return -1;
        const int hi = symbol(t + 32 * period, matches, total);
        return hi < 0 ? -1 : (lo | (hi << 4));
    }

    bool read(unsigned phr, uint8_t* dst, unsigned& len, unsigned& matches, unsigned& total) const {
        const unsigned stride = 64 * period;
        const int n = octet(phr, matches, total);
        if (n < 2 || n > 127 || phr + stride * unsigned(n + 1) - period + 1 >= count)
            return false;
        uint8_t buf[127];
        for (int i = 0; i < n; ++i) {
            phr += stride;
            const int b = octet(phr, matches, total);
            if (b < 0) return false;
            buf[i] = uint8_t(b);
        }
        if (crc(buf, n) != 0) return false;
        for (int i = 0; i < n; ++i) dst[i] = buf[i];
        len = unsigned(n);
        return true;
    }
};
} // namespace detail

// Run after capture is stopped. raw contains two signed 10-bit components,
// I in bits 0..9, Q in 10..19. The caller provides room for 127 PSDU bytes.
// at estimates the first sample of the preamble and can be negative when
// capture begins mid-preamble. score is the percentage of usable differential
// decisions matching the packet (SFD alone if no valid frame is found).
inline bool decode(const volatile uint32_t* raw, unsigned count, unsigned fsMHz,
                   int ifMHz, int polarity, uint8_t* psdu, unsigned& len, int& at, int& score) {
    len = 0; at = 0; score = 0;
    if (!raw || !psdu || (fsMHz != 20 && fsMHz != 40) ||
        (polarity != -1 && polarity != 1) || count > 1048576u) return false;
    const unsigned tc = fsMHz / 2;
    if (count < 255 * tc + 2) return false;
    detail::Receiver r = {};
    r.raw = raw;
    r.period = tc;
    r.count = count;
    r.init(ifMHz, polarity);
    // Sweep timing from the middle of each chip first. Search the full SFD
    // (0xA7, low nibble first) rather than relying on an intact preamble.
    for (unsigned phase = 0; phase < 5; ++phase) {
        const unsigned idx = (phase & 1u) ? (phase + 1u) / 2u : 5u - phase / 2u;
        const unsigned start = tc * idx / 5;
        detail::IQ prev = r.point(start);
        uint32_t bits = 0, valid = 0, prior = 0, priorValid = 0;
        for (unsigned t = start + tc; t + 191 * tc + 1 < count; t += tc) {
            prior = (prior << 1) | (bits >> 31);
            priorValid = (priorValid << 1) | (valid >> 31);
            r.advance(prev, t, bits, valid);
            if (t < 63 * tc) continue;
            const uint32_t mask1 = priorValid & 0x7fffffffu;
            const uint32_t mask2 = valid & 0x7fffffffu;
            unsigned used = detail::countBits(mask1) + detail::countBits(mask2);
            if (used < 19) continue;
            const unsigned errors = detail::countBits((prior ^ r.codes[7]) & mask1)
                                  + detail::countBits((bits ^ r.codes[10]) & mask2);
            if (errors * 5 > used) continue;
            unsigned good = used - errors;
            const int quality = int(100 * good / used);
            const int pos = int(t) - int(320 * tc);
            if (quality > score) { score = quality; at = pos; }
            if (!r.read(t, psdu, len, good, used)) continue;
            at = pos;
            score = int(100 * good / used);
            return true;
        }
    }
    return false;
}
} // namespace phy154

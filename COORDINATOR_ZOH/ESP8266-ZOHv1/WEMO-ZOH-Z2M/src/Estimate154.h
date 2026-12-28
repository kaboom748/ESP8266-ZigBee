// SPDX-License-Identifier: GPL-3.0-or-later
// Offline decoder for the 2 MS/s integrating receiver. No RF register access.
#pragma once
#include "Phy154.h"

namespace phy154 {
namespace estimator {

struct Pair { int i, q; };
inline int mag(int x) { return x < 0 ? -x : x; }
inline int norm(Pair a) {
    // Approximate the Euclidean norm within 7%, without a square root.
    const int x = mag(a.i), y = mag(a.q);
    return x > y ? x + ((3*y) >> 3) : y + ((3*x) >> 3);
}
inline int clip(int x) {
    // Bound products for DC-subtracted signed 16-bit input.
    return x > 16383 ? 16383 : x < -16383 ? -16383 : x;
}
inline int unpack(uint32_t v) { return int((v & 65535u) ^ 32768u) - 32768; }
inline uint32_t transitions(unsigned sym) {
    const uint32_t pn = detail::spread(sym);
    return (pn ^ (pn << 1) ^ 0xaaaaaaaau) >> 1;
}

struct Decoder {
    const volatile uint32_t* raw;
    unsigned count;
    int dcI, dcQ;
    uint32_t step;
    int m0, m1, burstThreshold;
    unsigned previous, scaleShift, skip;
    bool confident;
    int16_t cosine[32], sine[32];

    Pair point(unsigned t) const {
        const uint32_t w = raw[t];
        Pair a = {clip(unpack(w)-dcI),clip(unpack(w>>16)-dcQ)};
        return a;
    }

    // Project even chips onto I and odd chips onto Q. Unknown absolute
    // phase remains a single complex multiplier over each symbol.
    static Pair rotate(Pair a, unsigned k, uint32_t inc) {
        const uint32_t phi = k*inc + ((k & 1u) << 30);
        const int c = detail::sinQ14(phi + (1u << 30));
        const int s = detail::sinQ14(phi);
        Pair v = {(a.i*c + a.q*s) >> 14, (a.q*c - a.i*s) >> 14};
        return v;
    }

    Pair sync(unsigned t, uint32_t inc) const {
        Pair sum = {0,0};
        uint32_t pn = detail::spread(7);
        for (unsigned k = 0; k < 64; ++k) {
            if (k == 32) pn = detail::spread(10);
            const Pair v = rotate(point(t+k),k,inc);
            if (pn & 0x80000000u) { sum.i += v.i; sum.q += v.q; }
            else { sum.i -= v.i; sum.q -= v.q; }
            pn <<= 1;
        }
        return sum;
    }

    // Signed phase, one revolution = 65536. The quadratic approximation has
    // less than 0.004 rad error and needs only one small integer division.
    static int phase(int re, int im) {
        int a = mag(re), b = mag(im);
        const bool swap = a < b;
        int hi = swap ? b : a, lo = swap ? a : b;
        if (!hi) return 0;
        while (hi >= 2097152) { hi >>= 1; lo >>= 1; }
        const int ratio = (lo << 10)/hi;
        int angle = (ratio*(8192 + (((1024-ratio)*2848) >> 10))) >> 10;
        if (swap) angle = 16384-angle;
        if (re < 0) angle = 32768-angle;
        return im < 0 ? -angle : angle;
    }

    // After removing the known SFD chips, the desired component is a
    // complex tone. Estimate rotation at lags of 4, 16 and 32 chips.
    static int lag(const Pair* block, unsigned d, int prediction) {
        int re = 0, im = 0;
        for (unsigned k=d; k<16; ++k) {
            const Pair a = block[k-d], b = block[k];
            re += b.i*a.i + b.q*a.q;
            im += b.q*a.i - b.i*a.q;
        }
        const int delta = phase(re,im)-prediction;
        return prediction+int((uint32_t(delta)+32768u)&65535u)-32768;
    }

    bool tune(unsigned t) {
        Pair block[16] = {};
        int total = 0, peak = 0;
        uint32_t pn = detail::spread(7);
        for (unsigned k=0; k<64; ++k) {
            if (k==32) pn = detail::spread(10);
            const Pair a = point(t+k);
            const int size = norm(a);
            total += size;
            if (size > peak) peak = size;
            const int x = (k&1) ? a.q : a.i;
            const int y = (k&1) ? -a.i : a.q;
            Pair& b = block[k>>2];
            if (pn & 0x80000000u) { b.i += x; b.q += y; }
            else { b.i -= x; b.q -= y; }
            pn <<= 1;
        }
        if (!total) return false;
        burstThreshold = total/32;
        // Scale for 32-bit lag products and packed signed 16-bit sums.
        unsigned shift = 0;
        while (peak > 480) { ++shift; peak >>= 1; }
        for (unsigned k=0; k<16; ++k) {
            block[k].i >>= shift;
            block[k].q >>= shift;
        }
        const int p4 = lag(block,1,0);
        const int p16 = lag(block,4,4*p4);
        const int p32 = lag(block,8,2*p16);
        if (mag(p32) > 150000) return false;
        step = uint32_t(p32) << 11;
        const Pair carrier = sync(t,step);
        const int best = norm(carrier);
        if (100*best < 42*total) return false;

        // At a fractional chip offset a half-sine spreads each chip across
        // two adjacent samples. Use the SFD to select the second tap.
        const int scale = 1 + (best >> 10);
        const int i = carrier.i / scale, q = carrier.q / scale;
        const int power = i*i + q*q;
        int weight = 0, direction = 0;
        for (int d = -1; d <= 1; d += 2) {
            if (d < 0 && !t) continue;
            const Pair b = sync(t+d,step);
            const int proj = (b.i/scale)*i + (b.q/scale)*q;
            if (power && proj > 0) {
                const int w = proj >= power ? 16 : 16*proj/power;
                if (w > weight) { weight = w; direction = d; }
            }
        }
        previous = direction<0;
        m0 = previous ? weight : 16;
        m1 = previous ? 16 : weight;
        scaleShift = 14 + shift;
        for (unsigned k=0; k<32; ++k) {
            const uint32_t phi = k*step + ((k & 1u) << 30);
            cosine[k] = int16_t(detail::sinQ14(phi + (1u << 30)));
            sine[k] = int16_t(detail::sinQ14(phi));
        }
        return true;
    }

    static int limit(int v) {
        return v > 1023 ? 1023 : v < -1023 ? -1023 : v;
    }
    static Pair split(uint32_t packed) {
        // Negative I borrows one from the Q lane. Round before extracting Q.
        Pair a = {unpack(packed),unpack((packed+32768u)>>16)};
        return a;
    }

    // A strong burst near the Nyquist frequency produces alternating
    // I/Q samples. Enable a local low-pass only on such symbols.
    bool alternating(unsigned p) const {
        const Pair a = point(p+16);
        if (norm(a) < burstThreshold) return false;
        int sum = 0;
        for (unsigned k=3; k<32; k+=4) {
            const Pair x=point(p+k-1), y=point(p+k);
            sum += (x.i*y.i + x.q*y.q) >> 3;
        }
        const int threshold = burstThreshold >> 1;
        return sum < -2*threshold*threshold;
    }

    Pair smooth(unsigned p) const {
        const Pair a=point(p-1), b=point(p), c=point(p+1);
        Pair v={(a.i+2*b.i+c.i)>>2,(a.q+2*b.q+c.q)>>2};
        return v;
    }

    template<bool filter>
    int mix(unsigned p, uint32_t* words) const {
        int total = 0;
        Pair a = filter ? smooth(p) : point(p);
        const int round = 1 << (scaleShift-1);
        for (unsigned k=0; k<32; ++k) {
            Pair b = {0,0};
            if (++p < count) b=filter ? smooth(p) : point(p);
            const int x = (m0*a.i + m1*b.i) >> 4;
            const int y = (m0*a.q + m1*b.q) >> 4;
            a = b;
            const int c = cosine[k], s = sine[k];
            const int i = limit((x*c+y*s+round) >> scaleShift);
            const int q = limit((y*c-x*s+round) >> scaleShift);
            // Add both components in one word. Every final correlation
            // is bounded by 32*1023 on each axis.
            words[k] = uint32_t(i) + (uint32_t(q)<<16);
            Pair v = {i,q};
            total += norm(v);
        }
        return total;
    }

    int symbol(unsigned t, unsigned& quality) {
        uint32_t words[32];
        const unsigned p = t-previous;
        const int total = p+33<count && alternating(p) ?
                          mix<true>(p,words) : mix<false>(p,words);
        if (!total) return -1;
        // All 16 codes are rotations by 4 chips, with the odd signs
        // inverted for the upper eight. Reuse four-chip partial sums.
        uint32_t summ[8], diff[8], plus[8], minus[8];
        for (unsigned j=0; j<8; ++j) {
            const uint32_t* w = words+4*j;
            summ[j] = w[0]+w[2]; diff[j] = w[0]-w[2];
            plus[j] = w[1]+w[3]; minus[j] = w[1]-w[3];
        }
        int best = -1, winner = -1;
        Pair peak = {};
        for (unsigned s=0; s<8; ++s) {
            const unsigned a1=(s+1)&7, a2=(s+2)&7, a3=(s+3)&7;
            const unsigned a4=(s+4)&7, a5=(s+5)&7, a6=(s+6)&7, a7=(s+7)&7;
            const uint32_t even = diff[s]+diff[a1]+diff[a2]-diff[a3]
                                - summ[a4]-diff[a5]-diff[a6]+summ[a7];
            const uint32_t odd = plus[s]-minus[a1]+minus[a2]-minus[a3]
                               + plus[a4]-plus[a5]-plus[a6]+minus[a7];
            const Pair l=split(even+odd), h=split(even-odd);
            const int lo=l.i*l.i+l.q*l.q, hi=h.i*h.i+h.q*h.q;
            if (lo>best) { winner=int(s); best=lo; peak=l; }
            if (hi>best) { winner=int(s)+8; best=hi; peak=h; }
        }
        const int matched = norm(peak);
        if (5*matched < 2*total) return -1;
        if (100*matched < 56*total) confident = false;
        quality += matched >= total ? 100u : unsigned(100*matched / total);
        return winner;
    }

    int octet(unsigned t, unsigned& quality) {
        const int lo = symbol(t,quality);
        if (lo < 0) return -1;
        const int hi = symbol(t+32,quality);
        return hi < 0 ? -1 : (hi << 4) | lo;
    }

    bool read(unsigned sfd, uint8_t* psdu, unsigned& len, int& score) {
        if (!tune(sfd)) return false;
        confident = true;
        unsigned quality = 0;
        const int n = octet(sfd+64,quality);
        if (n < 2 || n > 127 || sfd + (unsigned(n)+2)*64 > count+1) return false;
        uint8_t buf[127];
        for (int j = 0; j < n; ++j) {
            const int b = octet(sfd+128+64*j,quality);
            if (b < 0) return false;
            buf[j] = uint8_t(b);
        }
        if (crc(buf,n)) {
            // Two adjacent phases may lock onto the same waveform. If
            // every symbol was strong, don't decode the same bad frame twice.
            if (confident && quality >= 132u*(n+1)) skip = sfd+64;
            return false;
        }
        for (int j = 0; j < n; ++j) psdu[j] = buf[j];
        score = int(quality/(2*(n+1)));
        len = unsigned(n);
        return true;
    }
};
} // namespace estimator

// raw: signed I in bits 0..15 and positive Q in 16..31, one sample/chip.
// psdu has room for 127 bytes including FCS. Negative at = clipped preamble.
// score: mean symbol correlation in percent, or best SFD match on failure.
// searchEnd is exclusive and limits the SFD search, not the PSDU length.
inline bool decodeEstimate(const volatile uint32_t* raw, unsigned count,
                           uint8_t* psdu, unsigned& len, int& at, int& score,
                           unsigned searchEnd=65535) {
    len = 0; at = score = 0;
    if (!raw || !psdu || count < 255 || count > 65535 || searchEnd <= 63) return false;
    estimator::Decoder rx = {};
    rx.raw = raw;
    rx.count = count;
    // A full-size capture often contains quiet or unrelated samples
    // after the packet. Estimate baseband DC near the acquisition trigger.
    const unsigned dcCount = count > 1024 ? 1024 : count;
    for (unsigned n = 0; n < dcCount; ++n) {
        const uint32_t w = raw[n];
        rx.dcI += estimator::unpack(w);
        rx.dcQ += estimator::unpack(w >> 16);
    }
    rx.dcI /= int(dcCount);
    rx.dcQ /= int(dcCount);

    // One sliding SFD search over differential phase decisions. Ignore
    // ambiguous transitions near 0 or pi and the inter-symbol transition.
    estimator::Pair a = rx.point(0);
    const uint32_t lo = estimator::transitions(7), hi = estimator::transitions(10);
    uint32_t bits = 0, prior = 0, mask = 0, old = 0;
    for (unsigned t = 1; t + 191 < count && t < searchEnd; ++t) {
        const estimator::Pair b = rx.point(t);
        const int cross = a.i*b.q - a.q*b.i;
        const int dot = a.i*b.i + a.q*b.q;
        a = b;
        prior = (prior << 1) | (bits >> 31);
        bits = (bits << 1) | unsigned(cross > 0);
        old = (old << 1) | (mask >> 31);
        mask = (mask << 1) | unsigned(estimator::mag(cross) > estimator::mag(dot));
        if (t < 63 || t == rx.skip) continue;
        const uint32_t m0 = old & 0x7fffffffu, m1 = mask & 0x7fffffffu;
        unsigned used = detail::countBits(m0) + detail::countBits(m1);
        unsigned errors = detail::countBits((prior ^ lo)&m0)
                        + detail::countBits((bits ^ hi)&m1);
        if (errors > 12 || used < 18) continue;
        if (5*errors > used) {
            // When even the erased decisions agree, try the full SFD.
            // This covers I/Q amplitude imbalance at an otherwise good phase.
            used = 62;
            errors = detail::countBits((prior ^ lo) & 0x7fffffffu)
                   + detail::countBits((bits ^ hi) & 0x7fffffffu);
            if (5*errors > used) continue;
        }
        const int quality = int(100*(used-errors)/used);
        const int pos = int(t)-320;
        if (quality > score) { score = quality; at = pos; }
        if (rx.read(t-63,psdu,len,score)) { at = pos; return true; }
    }
    return false;
}
} // namespace phy154

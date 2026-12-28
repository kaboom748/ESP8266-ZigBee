// SPDX-License-Identifier: GPL-3.0-or-later
// LX106 call0. a2 = StreamState, a3 = inactive estimator command, a4 = ctl.
// One 160-cycle slot per chip. While the APB estimator integrates sample n,
// use sample n-1 for differential SFD detection and weighted despreading.
// All tables and scratch live in internal DRAM. Never wait for an IRQ here.
#include "ClockLab.h"
#ifdef RADIO154_CLOCK_LAB
.section .iram.text.stream154,"ax",@progbits
.align 4
.global stream154
.type stream154,@function
.macro sample
1:  rsr.ccount a10
    sub a10,a10,a5
    bltz a10,1b
    addi a11,a3,2
    s32i a11,a4,0
    l32i a11,a2,280
    l32i a0,a2,16
    sub a12,a11,a10
    movltz a11,a10,a12
    s32i a11,a2,280
    // Remove the DC estimate before differential detection.
    l32i a10,a2,936
    l32i a11,a2,940
    // Both offsets and estimator sums use six fractional bits.
    // Sign extend bits 6..21 of the residual after subtraction.
    sub a8,a8,a10
    sub a9,a9,a11
    slli a8,a8,10
    slli a9,a9,10
    srai a8,a8,16
    srai a9,a9,16
    beqz a0,8f
    add a10,a10,a8
    add a11,a11,a9
    s32i a10,a2,936
    s32i a11,a2,940
8:
.endm
.macro weight
    // Magnitude and signed weight, clipped at the preceding symbol's
    // limit. Keep both consistent for the existing quality threshold.
    srai a10,a10,5
    l32i a12,a1,56
    abs a11,a10
    sub a8,a12,a11
    movltz a11,a12,a8
    neg a12,a11
    movgez a10,a11,a10
    movltz a10,a12,a10
    add a13,a13,a11
.endm
.macro startchip
    sample
    extui a12,a15,0,5
    addx4 a12,a12,a2
    s16i a8,a12,296
    s16i a9,a12,298
    // a6 = Iprev - Qprev, a7 = Iprev + Qprev.
    mul16s a10,a6,a8
    mul16s a11,a7,a9
    mul16s a12,a7,a8
    mul16s a0,a6,a9
    sub a6,a8,a9
    add a7,a8,a9
    add a10,a10,a11
    sub a11,a12,a0
.endm
.macro finishchip
    l32i a8,a4,96
    l32i a9,a4,100
    s32i a3,a4,0
    addi a5,a5,80
    addi a5,a5,80
.endm
stream154:
    addi a1,a1,-128
    s32i a0,a1,0
    s32i a12,a1,4
    s32i a13,a1,8
    s32i a14,a1,12
    s32i a15,a1,16
    movi a6,0
    movi a7,0
    // No conversion has completed on entry. Seed the pipeline with the
    // current DC so the first synthetic residual is zero on every restart.
    l32i a8,a2,936
    l32i a9,a2,940
    movi a13,0
    movi a14,0
    l32i a15,a2,264
    s32i a6,a1,20
    s32i a6,a1,24
    s32i a6,a1,28
    s32i a6,a2,280
    s32i a6,a2,284
    s32i a6,a2,288
    s32i a6,a2,24
    s32i a6,a2,28
    ssai 31
    rsr.ccount a5
    addi a5,a5,100
    s32i a5,a2,268
.Lseek:
    startchip
    // Two 32-chip windows. Drop the transition across symbol boundaries.
    sub a8,a11,a10
    xor a10,a10,a11
    extui a10,a10,31,1
    extui a11,a8,31,1
    l32i a12,a1,20
    src a12,a12,a13
    addx2 a13,a13,a11
    s32i a12,a1,20
    l32i a11,a1,24
    l32i a8,a1,28
    extui a0,a11,31,1
    // Sliding number of reliable decisions over all 64 transitions.
    sub a8,a8,a0
    add a8,a8,a10
    s32i a8,a1,28
    src a11,a11,a14
    addx2 a14,a14,a10
    s32i a11,a1,24
    l32i a10,a2,256
    l32i a0,a2,260
    xor a12,a12,a10
    xor a0,a0,a13
    and a12,a12,a11
    and a0,a0,a14
    add a12,a12,a12
    add a0,a0,a0
    // Score = reliable decisions - twice the mismatches. Exclude
    // the two unknown transitions at the start of each SFD symbol.
    srli a11,a11,31
    sub a11,a8,a11
    srli a10,a14,31
    sub a11,a11,a10
    l32i a9,a2,32
    sub a9,a11,a9
    // Count the mismatches in parallel. Combine after each 4-bit
    // field holds a count 0..4 so no carry can cross a nibble.
    l32i a8,a2,0
    srli a10,a12,1
    srli a11,a0,1
    and a10,a10,a8
    and a11,a11,a8
    l32i a8,a2,4
    sub a12,a12,a10
    sub a0,a0,a11
    srli a10,a12,2
    srli a11,a0,2
    and a12,a12,a8
    and a0,a0,a8
    and a10,a10,a8
    and a11,a11,a8
    l32i a8,a2,8
    add a12,a12,a0
    add a10,a10,a11
    add a12,a12,a10
    srli a10,a12,4
    and a12,a12,a8
    and a10,a10,a8
    l32i a8,a2,12
    add a12,a12,a10
    mull a10,a12,a8
    srli a10,a10,24
    // The zero-symbol train has a correlation peak four chips off.
    // Require both a positive margin and at most five wrong decisions.
    addi a0,a10,-6
    add a10,a10,a10
    sub a12,a9,a10
    movi a10,-1
    movgez a12,a10,a0
    finishchip
    addi a15,a15,-1
    beqz a15,.Lmiss
    bltz a12,.Lseek
    l32i a10,a2,268
    sub a11,a5,a10
    movi a12,1300
    slli a12,a12,3
    bltu a11,a12,.Lseek
    extui a10,a13,0,7
    extui a11,a13,23,6
    add a10,a10,a2
    add a11,a11,a2
    l8ui a10,a10,36
    l8ui a11,a11,164
    add a10,a10,a11
    bgeui a10,6,.Lseek
    // SPDX-License-Identifier: GPL-3.0-or-later
    // One adjustment after SFD qualification, before deriving s.phr.
    // a14 = reliability of SFD symbol 10, [a1+24] = symbol 7.
    // Preserve the first PHR sample in a8:a9. Combine three signed
    // votes modulo 256 before sign extension. Maximum shift is 42 cycles.
    l32i a11,a1,24
    extui a10,a14,23,4
    extui a12,a11,3,4
    extui a11,a11,10,4
    add a10,a10,a2
    add a12,a12,a2
    add a11,a11,a2
    l8ui a10,a10,236
    l8ui a12,a12,236
    l8ui a11,a11,236
    add a10,a10,a12
    add a10,a10,a11
    slli a10,a10,24
    srai a10,a10,24
    add a5,a5,a10

    // a8,a9 now hold the first PHR chip.
    addi a10,a5,-80
    addi a10,a10,-80
    s32i a10,a2,272
    // Sentinel for the first chip of the PHR. At every symbol boundary
    // the inter-symbol transition is unused. Spend its slot on validation
    // and the previous symbol's byte/CRC update while sampling chip 1.
    movi a0,-2
.Lboundary:
    s32i a0,a1,60
    sample
    l32i a0,a1,60
    mov a6,a8
    mov a7,a9
    movi a11,0
    .irp off,20,24,28,32,36,40,44,48
    s32i a11,a1,\off
    .endr
    .irp off,84,88,92,96,100,104,108,112
    s32i a11,a1,\off
    .endr
    addi a10,a0,2
    beqz a10,.Lfirst
    bltz a0,.Lbad
    // Require 3 * floor(total absolute weight / 8) and a unique peak.
    // The upper eight codes reverse every sign.
    l32i a12,a2,20
    srli a10,a13,4
    l32i a8,a2,1016
    srli a11,a10,2
    srli a8,a8,16
    sub a11,a10,a11
    movnez a10,a11,a8
    movi a11,16
    addi a8,a10,-16
    movltz a10,a11,a8
    beqz a12,8f
    s32i a10,a1,56
8:
    srli a10,a13,3
    l32i a8,a2,232
    l32i a11,a2,284
    addi a11,a11,-2
    movi a12,3
    movltz a8,a12,a11
    mull a10,a10,a8
    bltu a14,a10,.Lbad
    addi a10,a0,8
    movgez a10,a0,a15
    l32i a11,a2,284
    addi a11,a11,1
    s32i a11,a2,284
    bbci a11,0,.Lbyte
    s32i a10,a1,52
    // 16 instruction slots formerly used for padding on low nibbles.
    // a0 is the winning code index 0..7 after the normal quality check.
    // Adjust the next sampling deadline only. Keep the cumulative signed
    // offset in [-64,63] and the original 160 cycles/chip within symbols.
    l32i a11,a2,228
    addx4 a12,a0,a2
    l32i a12,a12,944
    l32i a8,a2,252
    extui a12,a12,16,5
    ssr a12
    srl a11,a11
    extui a11,a11,0,4
    addx4 a11,a11,a2
    l32i a11,a11,944
    srai a11,a11,24
    add a8,a8,a11
    addi a12,a8,64
    bgeui a12,128,7f
    s32i a8,a2,252
    add a5,a5,a11
7:
    j .Lnext
.Lfirst:
    s32i a10,a2,252
    // No history before the first PHR symbol. 2^26 bounds abs(cross>>5).
    movi a10,1
    slli a10,a10,26
    s32i a10,a1,56
    .macro tap index ri rq
    addi a8,a15,32-\index
    extui a8,a8,0,5
    addx4 a8,a8,a2
    l16si \ri,a8,296
    l16si \rq,a8,298
    .endm
    tap 8,a9,a10
    tap 10,a11,a12
    sub a9,a9,a11
    sub a10,a10,a12
    tap 22,a13,a14
    tap 24,a11,a12
    sub a13,a13,a11
    sub a14,a14,a12
    // Fit signed differences into the low 16-bit multiplier inputs.
    srai a9,a9,1
    srai a10,a10,1
    srai a13,a13,1
    srai a14,a14,1
    mul16s a11,a9,a13
    mul16s a12,a9,a14
    mul16s a15,a10,a14
    mul16s a0,a10,a13
    add a11,a11,a15
    sub a12,a12,a0
    abs a8,a11
    abs a9,a12
    srli a10,a8,1
    srli a13,a9,1
    sub a10,a10,a9
    sub a13,a8,a13
    extui a10,a10,31,1
    extui a13,a13,31,1
    add a10,a10,a13
    movi a13,4
    sub a13,a13,a10
    movltz a10,a13,a11
    neg a13,a10
    movltz a10,a13,a12
    mov a14,a10
    l32i a12,a2,1008
    addi a14,a14,4
    mov a10,a14
    slli a12,a12,12
    srli a12,a12,12
    slli a11,a10,24
    or a12,a12,a11
    s32i a12,a2,1008
    slli a10,a10,8
    add a10,a10,a2
    addmi a10,a10,8192
    s32i a10,a1,64
    j .Lnext
.Lbyte:
    l32i a12,a1,52
    slli a10,a10,4
    or a10,a10,a12
    srli a11,a11,1
    movi a12,292
    add a12,a12,a2
    add a0,a12,a11
    s8i a10,a0,0
    bnei a11,1,.Lcrc
    bltui a10,2,.Lphr
    bgeui a10,128,.Lphr
    .rept 4
    nop
    .endr
    j .Lnext
.Lcrc:
    // Byte 1 = PHR, bytes 2..128 = PSDU. Incremental CRC-16.
    l8ui a12,a12,1
    addi a11,a11,-1
    l32i a0,a2,288
    xor a10,a10,a0
    extui a10,a10,0,8
    addx2 a10,a10,a2
    l16ui a10,a10,424
    srli a0,a0,8
    xor a0,a0,a10
    s32i a0,a2,288
    beq a11,a12,.Llast
.Lnext:
    movi a15,0
    movi a13,0
    movi a14,4
    l32i a11,a4,0
    bltz a11,9f
    movi a11,160
    s32i a11,a2,280
    movi a10,0
    j .Lexit
9:
    finishchip
    l32i a10,a2,284
    l32i a11,a2,1008
    bltui a10,2,.Lpayload
    bbci a11,16,.Lpayload
    j .Lcoherent
.Lpayload:
    sample
    // a10 = imag(conj(previous) * current). For 16-bit I/Q, a
    // 5-bit shift bounds the 31-term signed sums below 2^31.
    mul16s a10,a6,a9
    mul16s a11,a7,a8
    mul16s a0,a6,a8
    mul16s a12,a7,a9
    mov a6,a8
    mov a7,a9
    sub a10,a10,a11
    add a0,a0,a12
    abs a11,a10
    abs a0,a0
    sub a0,a11,a0
    extui a0,a0,31,1
    addx2 a15,a15,a0

    weight
    add a8,a2,a14
    l32i a8,a8,944
    addi a14,a14,4
    // Chips 1..30, accumulate +/- a10 for eight code hypotheses.
    // Each bit of the sign table is a predicted positive transition.
    .irp k,0,1,2,3,4,5,6,7
    extui a12,a8,\k,1
    l32i a11,a1,20+4*\k
    movnez a12,a10,a12
    subx2 a12,a12,a10
    add a11,a11,a12
    s32i a11,a1,20+4*\k
    .endr
    finishchip
    movi a10,124
    bltu a14,a10,.Lpayload
    s32i a15,a2,228
    // Fold the fixed signs of chip 31 into the peak search. The
    // final positive transitions are codes 4 and 5 (mask 0x30).
    sample
    mul16s a10,a6,a9
    mul16s a11,a7,a8
    sub a10,a10,a11
    weight
    movi a6,-1
    movi a8,0
    movi a0,-1
    .irp k,0,1,2,3,4,5,6,7
    l32i a11,a1,20+4*\k
    movi a15,\k
    .if (0x30 >> \k) & 1
    add a11,a11,a10
    .else
    sub a11,a11,a10
    .endif
    abs a12,a11
    sub a14,a8,a12
    movltz a8,a12,a14
    movltz a0,a15,a14
    movltz a9,a11,a14
    moveqz a0,a6,a14
    .endr
    mov a14,a8
    mov a15,a9
    finishchip
    j .Lboundary
.Llast:
    // Relative DSSS quality of the final symbol. Only two stores after
    // the last chip, outside the timed sampling and despreading loops.
    l32i a11,a2,1008
    bbsi a11,16,.LqualityDone
    s32i a13,a2,24
    s32i a14,a2,28
.LqualityDone:
    // One extra slot elapsed during the byte decision. Timestamp
    // the actual end of the PSDU to keep the original ACK deadline.
    addi a5,a5,-80
    addi a5,a5,-80
    movi a10,5
    beqz a0,.Lexit
    movi a10,4
    j .Lexit
.Lmiss:
    movi a10,0
    j .Lexit
.Lbad:
    movi a10,2
    j .Lexit
.Lphr:
    movi a10,3
.Lexit:
    s32i a3,a4,0
    s32i a5,a2,276
    mov a2,a10
    l32i a0,a1,0
    l32i a12,a1,4
    l32i a13,a1,8
    l32i a14,a1,12
    l32i a15,a1,16
    addi a1,a1,64
    addi a1,a1,64
    ret
.set ZOH_LQI,1
// SPDX-License-Identifier: GPL-3.0-or-later
// PHR remains differential. Correlate chips 1..28 of each following
// symbol. The last three chip slots collapse the 16 candidate scores.
// Keep the original symbol boundary, CRC, and PHY end timestamp.
.macro cstart
1:  rsr.ccount a10
    sub a10,a10,a5
    bltz a10,1b
    addi a11,a3,2
    s32i a11,a4,0
    l32i a11,a2,280
    sub a12,a11,a10
    movltz a11,a10,a12
    s32i a11,a2,280
.endm
.macro cpeak idx
    // a10 = 65536*I + Q. Biased upper half recovers I for negative Q.
    add a11,a10,a9
    mul16s a10,a10,a10
    srai a11,a11,16
    mul16s a11,a11,a11
    movi a8,\idx
    add a10,a10,a11
    sub a12,a14,a10
    .if ZOH_LQI
    // Candidate for second place is min(previous winner, new score).
    mov a11,a10
    movltz a11,a14,a12
    .endif
    movltz a14,a10,a12
    movltz a0,a8,a12
    .if ZOH_LQI
    sub a10,a15,a11
    movltz a15,a11,a10
    movi a11,-1
    moveqz a0,a11,a12
    .else
    moveqz a0,a15,a12
    .endif
.endm
.macro ccodes k
    l32i a6,a1,20+4*\k
    l32i a7,a1,84+4*\k
    add a10,a6,a7
    cpeak \k
    sub a10,a6,a7
    cpeak 8+\k
.endm
// The PN of codes 0..7 rotates one bit per four chips. Move the
// sums instead of fetching eight independent signs on every chip.
// At group g, lane j stands for code (j+1+g)%8. Chips 2,3 advance
// their bank by one. After chip 28 both banks are in natural order.
.macro update lane acc target mask
    .if ((\mask >> ((\lane+1)%8)) & 1)
    add \acc,\acc,a10
    .else
    sub \acc,\acc,a10
    .endif
    s32i \acc,a9,20+4*\target
.endm
.macro fixed mask
    .irp k,0,2,4,6
    l32i a11,a9,20+4*\k
    l32i a12,a9,24+4*\k
    update \k,a11,\k,\mask
    update (\k+1),a12,(\k+1),\mask
    .endr
.endm
.macro rotatebank mask
    l32i a8,a9,20
    l32i a11,a9,24
    l32i a12,a9,28
    update 1,a11,0,\mask
    .irp k,2,4,6
    l32i a11,a9,24+4*\k
    update \k,a12,(\k-1),\mask
    .if \k<6
    l32i a12,a9,28+4*\k
    .endif
    update (\k+1),a11,\k,\mask
    .endr
    update 0,a8,7,\mask
.endm
.Lcoherent:
    movi a14,8
.Lcorr:
    cstart
    l32i a10,a2,936
    l32i a11,a2,940
    sub a8,a8,a10
    sub a9,a9,a11
    srli a8,a8,6
    srli a9,a9,6
    // Same chip clock discriminator as the differential receiver.
    mul16s a10,a6,a9
    mul16s a11,a7,a8
    mul16s a0,a6,a8
    mul16s a12,a7,a9
    mov a6,a8
    mov a7,a9
    sub a10,a10,a11
    add a0,a0,a12
    abs a11,a10
    abs a0,a0
    sub a0,a11,a0
    extui a0,a0,31,1
    addx2 a15,a15,a0

    // Rotate by the carrier estimate and remove O-QPSK staggering.
    l32i a10,a1,64
    add a10,a10,a14
    l16si a11,a10,0
    l16si a12,a10,2
    mul16s a9,a6,a11
    mul16s a10,a7,a12
    mul16s a11,a7,a11
    mul16s a12,a6,a12
    sub a9,a9,a10
    add a10,a11,a12
    srai a9,a9,21
    srai a10,a10,21
    abs a11,a9
    abs a12,a10
    slli a9,a9,16
    add a10,a10,a9
    add a11,a11,a12
    add a13,a13,a11
    // A component is bounded by 725. 28 terms fit in a signed lane.
    bbsi a14,4,.Ladvance
    bbsi a14,3,.Lodd
    mov a9,a1
    fixed 0xc3
    j .Lstep
.Lodd:
    addi a9,a1,64
    fixed 0x53
    j .Lstep
.Ladvance:
    bbsi a14,3,.Loddadvance
    mov a9,a1
    rotatebank 0x2e
    j .Lstep
.Loddadvance:
    addi a9,a1,64
    rotatebank 0xb1
.Lstep:
    addi a14,a14,8
    finishchip
    movi a10,232
    bltu a14,a10,.Lcorr
    slli a15,a15,2
    s32i a15,a2,228

    cstart
    movi a0,-1
    movi a14,0
    .if ZOH_LQI
    movi a15,0
    .else
    movi a15,-1
    .endif
    movi a9,1
    slli a9,a9,15
    ccodes 0
    ccodes 1
    ccodes 2
    finishchip
    cstart
    movi a9,1
    slli a9,a9,15
    ccodes 3
    ccodes 4
    ccodes 5
    finishchip
    cstart
    movi a9,1
    slli a9,a9,15
    ccodes 6
    ccodes 7
    // Normalize by L1 amplitude, less dominated by a single impulse.
    // Cut=2 requires peak^2 >= 2*floor(L1^2/32). L1 < 28*1027.
    mull a13,a13,a13
    srli a13,a13,2
    .if ZOH_LQI
    // Both complex components <= 28*725. With 254 symbols, even
    // 2*(28*725)^2 / 64 * 254 fits uint32_t. FCS symbols included.
    l32i a6,a2,24
    l32i a7,a2,28
    srli a10,a15,6
    srli a11,a14,6
    add a6,a6,a10
    add a7,a7,a11
    s32i a6,a2,24
    s32i a7,a2,28
    .endif
    slli a15,a0,28
    extui a10,a0,0,3
    movgez a0,a10,a0
    .rept 27-27*ZOH_LQI
    nop
    .endr
    finishchip
    j .Lboundary

.size stream154,.-stream154
#endif


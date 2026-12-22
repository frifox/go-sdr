//go:build arm64 && !(goexperiment.simd && ((darwin && !asmkernels) || simdkernels))

#include "textflag.h"

// The vector kernels in assembly (NEON); kernels_asm.go says when they are
// used. Vector float add, subtract and multiply and the int-to-float
// conversions are given as encodings, as the assembler had no mnemonics for
// them before Go 1.27. Operands are (m, n, d) register numbers: d = n op m.
#define FADD(m, n, d) WORD $(0x4E20D400 | (m)<<16 | (n)<<5 | (d))
#define FSUB(m, n, d) WORD $(0x4EA0D400 | (m)<<16 | (n)<<5 | (d))
#define FMUL(m, n, d) WORD $(0x6E20DC00 | (m)<<16 | (n)<<5 | (d))
// Sign-extend the low (SXTL) or high (SXTL2) half: bytes to 16 bits (H) and
// 16 bits to 32 (S). Then int32 to float32.
#define SXTLH(n, d) WORD $(0x0F08A400 | (n)<<5 | (d))
#define SXTL2H(n, d) WORD $(0x4F08A400 | (n)<<5 | (d))
#define SXTLS(n, d) WORD $(0x0F10A400 | (n)<<5 | (d))
#define SXTL2S(n, d) WORD $(0x4F10A400 | (n)<<5 | (d))
#define SCVTF(n, d) WORD $(0x4E21D800 | (n)<<5 | (d))

// func polyphaseNEON(accRe, accIm, taps, xr, xi *float32, m, p int)
//
// accRe[i] = sum over s < p of taps[s*m+i] * xr[s*m+i], and the same for
// accIm with xi, four columns at a time. m must be a multiple of 4.
TEXT ·polyphaseNEON(SB), NOSPLIT, $0-56
	MOVD accRe+0(FP), R0
	MOVD accIm+8(FP), R1
	MOVD taps+16(FP), R2
	MOVD xr+24(FP), R3
	MOVD xi+32(FP), R4
	MOVD m+40(FP), R5
	MOVD p+48(FP), R6
	LSL  $2, R5, R7 // bytes from one segment to the next

polycol:
	VEOR V0.B16, V0.B16, V0.B16
	VEOR V1.B16, V1.B16, V1.B16
	MOVD R2, R8
	MOVD R3, R9
	MOVD R4, R10
	MOVD R6, R11

polyseg:
	VLD1  (R8), [V2.S4]
	VLD1  (R9), [V3.S4]
	VLD1  (R10), [V4.S4]
	VFMLA V2.S4, V3.S4, V0.S4
	VFMLA V2.S4, V4.S4, V1.S4
	ADD   R7, R8
	ADD   R7, R9
	ADD   R7, R10
	SUBS  $1, R11
	BNE   polyseg

	VST1.P [V0.S4], 16(R0)
	VST1.P [V1.S4], 16(R1)
	ADD    $16, R2
	ADD    $16, R3
	ADD    $16, R4
	SUBS   $4, R5
	BNE    polycol
	RET

// func transposeNEON(src, dst *float32, off *uint32, m int)
//
// src holds four rows of m values (four frames). Column i of them, as one
// vector, is stored at dst[off[i]]: the frames end up side by side in the
// lanes, already in the FFT's input order. m must be a multiple of 4.
TEXT ·transposeNEON(SB), NOSPLIT, $0-32
	MOVD src+0(FP), R0
	MOVD dst+8(FP), R1
	MOVD off+16(FP), R2
	MOVD m+24(FP), R3
	LSL  $2, R3, R4
	ADD  R4, R0, R5
	ADD  R4, R5, R6
	ADD  R4, R6, R7

transloop:
	VLD1.P 16(R0), [V0.S4]
	VLD1.P 16(R5), [V1.S4]
	VLD1.P 16(R6), [V2.S4]
	VLD1.P 16(R7), [V3.S4]
	VZIP1  V2.S4, V0.S4, V4.S4   // a0 c0 a1 c1
	VZIP2  V2.S4, V0.S4, V5.S4   // a2 c2 a3 c3
	VZIP1  V3.S4, V1.S4, V6.S4   // b0 d0 b1 d1
	VZIP2  V3.S4, V1.S4, V7.S4   // b2 d2 b3 d3
	VZIP1  V6.S4, V4.S4, V16.S4  // a0 b0 c0 d0
	VZIP2  V6.S4, V4.S4, V17.S4  // a1 b1 c1 d1
	VZIP1  V7.S4, V5.S4, V18.S4
	VZIP2  V7.S4, V5.S4, V19.S4
	MOVWU.P 4(R2), R8
	ADD    R8<<2, R1, R8
	VST1   [V16.S4], (R8)
	MOVWU.P 4(R2), R8
	ADD    R8<<2, R1, R8
	VST1   [V17.S4], (R8)
	MOVWU.P 4(R2), R8
	ADD    R8<<2, R1, R8
	VST1   [V18.S4], (R8)
	MOVWU.P 4(R2), R8
	ADD    R8<<2, R1, R8
	VST1   [V19.S4], (R8)
	SUBS   $4, R3
	BNE    transloop
	RET

// func r2firstNEON(re, im *float32, pairs int)
//
// The first FFT stage: neighbours a, b become a+b, a-b. Every element is a
// vector of four lanes.
TEXT ·r2firstNEON(SB), NOSPLIT, $0-24
	MOVD re+0(FP), R0
	MOVD im+8(FP), R1
	MOVD pairs+16(FP), R2

r2firstloop:
	VLD1 (R0), [V0.S4, V1.S4]
	VLD1 (R1), [V2.S4, V3.S4]
	FADD(1, 0, 4)
	FSUB(1, 0, 5)
	FADD(3, 2, 6)
	FSUB(3, 2, 7)
	VST1.P [V4.S4, V5.S4], 32(R0)
	VST1.P [V6.S4, V7.S4], 32(R1)
	SUBS   $1, R2
	BNE    r2firstloop
	RET

// func r2NEON(re, im, tw *float32, prev, blocks int)
//
// A radix-2 stage: blocks of prev elements pair up. tw holds, for each k
// below prev, the twiddle's real part four times and then its imaginary
// part four times.
TEXT ·r2NEON(SB), NOSPLIT, $0-40
	MOVD re+0(FP), R0
	MOVD im+8(FP), R1
	MOVD tw+16(FP), R2
	MOVD prev+24(FP), R3
	MOVD blocks+32(FP), R4
	LSL  $4, R3, R5 // bytes from an element to its partner

r2block:
	MOVD R2, R7
	MOVD R3, R8

r2inner:
	VLD1.P 32(R7), [V16.S4, V17.S4] // wr, wi
	ADD    R5, R0, R9
	ADD    R5, R1, R10
	VLD1   (R9), [V2.S4]            // xr
	VLD1   (R10), [V3.S4]           // xi
	VLD1   (R0), [V0.S4]            // ar
	VLD1   (R1), [V1.S4]            // ai
	FMUL(16, 2, 4)                  // xr*wr
	VFMLS  V17.S4, V3.S4, V4.S4     // - xi*wi
	FMUL(17, 2, 5)                  // xr*wi
	VFMLA  V16.S4, V3.S4, V5.S4     // + xi*wr
	FADD(4, 0, 6)
	FSUB(4, 0, 7)
	FADD(5, 1, 18)
	FSUB(5, 1, 19)
	VST1   [V6.S4], (R0)
	VST1   [V18.S4], (R1)
	VST1   [V7.S4], (R9)
	VST1   [V19.S4], (R10)
	ADD    $16, R0
	ADD    $16, R1
	SUBS   $1, R8
	BNE    r2inner

	ADD  R5, R0
	ADD  R5, R1
	SUBS $1, R4
	BNE  r2block
	RET

// func r3NEON(re, im, tw, consts *float32, prev, blocks int)
//
// A radix-3 stage: blocks of prev elements combine in threes. tw holds, for
// each k below prev, four copies each of w1's real and imaginary part and
// then of w2's. consts is sin(60 degrees) four times, then 0.5 four times.
TEXT ·r3NEON(SB), NOSPLIT, $0-48
	MOVD re+0(FP), R0
	MOVD im+8(FP), R1
	MOVD tw+16(FP), R2
	MOVD consts+24(FP), R3
	MOVD prev+32(FP), R4
	MOVD blocks+40(FP), R5
	LSL  $4, R4, R6
	VLD1 (R3), [V30.S4, V31.S4] // sin60, half

r3block:
	MOVD R2, R7
	MOVD R4, R8

r3inner:
	VLD1.P 64(R7), [V16.S4, V17.S4, V18.S4, V19.S4] // w1r w1i w2r w2i
	ADD    R6, R0, R9   // a1 re
	ADD    R6, R9, R10  // a2 re
	ADD    R6, R1, R11  // a1 im
	ADD    R6, R11, R12 // a2 im
	VLD1   (R9), [V2.S4]
	VLD1   (R11), [V3.S4]
	VLD1   (R10), [V4.S4]
	VLD1   (R12), [V5.S4]
	VLD1   (R0), [V0.S4]
	VLD1   (R1), [V1.S4]
	FMUL(16, 2, 6)                // t1r = a1r*w1r - a1i*w1i
	VFMLS  V17.S4, V3.S4, V6.S4
	FMUL(17, 2, 7)                // t1i = a1r*w1i + a1i*w1r
	VFMLA  V16.S4, V3.S4, V7.S4
	FMUL(18, 4, 20)               // t2r
	VFMLS  V19.S4, V5.S4, V20.S4
	FMUL(19, 4, 21)               // t2i
	VFMLA  V18.S4, V5.S4, V21.S4
	FADD(20, 6, 22)               // sr = t1r + t2r
	FADD(21, 7, 23)               // si
	FSUB(20, 6, 24)               // dr = t1r - t2r
	FSUB(21, 7, 25)               // di
	FADD(22, 0, 26)               // first output: a0 + s
	FADD(23, 1, 27)
	VFMLS  V31.S4, V22.S4, V0.S4  // mr = a0r - sr/2
	VFMLS  V31.S4, V23.S4, V1.S4  // mi
	VORR   V0.B16, V0.B16, V28.B16
	VFMLA  V30.S4, V25.S4, V28.S4 // second: mr + sin60*di
	VFMLS  V30.S4, V25.S4, V0.S4  // third:  mr - sin60*di
	VORR   V1.B16, V1.B16, V29.B16
	VFMLS  V30.S4, V24.S4, V29.S4 // second: mi - sin60*dr
	VFMLA  V30.S4, V24.S4, V1.S4  // third:  mi + sin60*dr
	VST1   [V26.S4], (R0)
	VST1   [V27.S4], (R1)
	VST1   [V28.S4], (R9)
	VST1   [V29.S4], (R11)
	VST1   [V0.S4], (R10)
	VST1   [V1.S4], (R12)
	ADD    $16, R0
	ADD    $16, R1
	SUBS   $1, R8
	BNE    r3inner

	ADD  R6, R0
	ADD  R6, R0
	ADD  R6, R1
	ADD  R6, R1
	SUBS $1, R5
	BNE  r3block
	RET

// func powerNEON(re, im *float32, rows **float32, off, m int)
//
// For each of the m channels: re^2 + im^2 of its four lanes (four frames in
// a row) is stored at rows[ch] + off bytes.
TEXT ·powerNEON(SB), NOSPLIT, $0-40
	MOVD re+0(FP), R0
	MOVD im+8(FP), R1
	MOVD rows+16(FP), R2
	MOVD off+24(FP), R3
	MOVD m+32(FP), R4

powerloop:
	VLD1.P 16(R0), [V0.S4]
	VLD1.P 16(R1), [V1.S4]
	FMUL(0, 0, 2)
	VFMLA  V1.S4, V1.S4, V2.S4
	MOVD.P 8(R2), R5
	ADD    R3, R5
	VST1   [V2.S4], (R5)
	SUBS   $1, R4
	BNE    powerloop
	RET

// func convertNEON(iq *int8, re, im *float32, n int, dc, sums *float32)
//
// Splits n interleaved signed 8-bit I/Q samples (a multiple of 16) into
// float32 re and im with the offsets dc[0:4] (four copies, for I) and
// dc[4:8] (for Q) subtracted. The raw I and Q values are also added up, by
// lane, into sums[0:4] and sums[4:8].
TEXT ·convertNEON(SB), NOSPLIT, $0-48
	MOVD iq+0(FP), R0
	MOVD re+8(FP), R1
	MOVD im+16(FP), R2
	MOVD n+24(FP), R3
	MOVD dc+32(FP), R4
	MOVD sums+40(FP), R5
	VLD1 (R4), [V28.S4, V29.S4]
	VEOR V30.B16, V30.B16, V30.B16
	VEOR V31.B16, V31.B16, V31.B16

convloop:
	VLD1.P 32(R0), [V0.B16, V1.B16]
	VUZP1  V1.B16, V0.B16, V2.B16 // the 16 I bytes
	VUZP2  V1.B16, V0.B16, V3.B16 // the 16 Q bytes

	SXTLH(2, 4)
	SXTL2H(2, 5)
	SXTLS(4, 8)
	SXTL2S(4, 9)
	SXTLS(5, 10)
	SXTL2S(5, 11)
	SCVTF(8, 8)
	SCVTF(9, 9)
	SCVTF(10, 10)
	SCVTF(11, 11)
	FADD(9, 8, 6)
	FADD(11, 10, 7)
	FADD(7, 6, 6)
	FADD(6, 30, 30)
	FSUB(28, 8, 8)
	FSUB(28, 9, 9)
	FSUB(28, 10, 10)
	FSUB(28, 11, 11)
	VST1.P [V8.S4, V9.S4, V10.S4, V11.S4], 64(R1)

	SXTLH(3, 4)
	SXTL2H(3, 5)
	SXTLS(4, 22)
	SXTL2S(4, 23)
	SXTLS(5, 24)
	SXTL2S(5, 25)
	SCVTF(22, 22)
	SCVTF(23, 23)
	SCVTF(24, 24)
	SCVTF(25, 25)
	FADD(23, 22, 6)
	FADD(25, 24, 7)
	FADD(7, 6, 6)
	FADD(6, 31, 31)
	FSUB(29, 22, 22)
	FSUB(29, 23, 23)
	FSUB(29, 24, 24)
	FSUB(29, 25, 25)
	VST1.P [V22.S4, V23.S4, V24.S4, V25.S4], 64(R2)

	SUBS $16, R3
	BNE  convloop

	VST1 [V30.S4, V31.S4], (R5)
	RET

// func chipDiffNEON(x, f, e *float32, n, spc int)
//
// For i < n (a multiple of 4): with second the sum of the spc values ending
// at x[i] and first the sum of the spc values before those, f[i] is
// first - second and e[i] is first + second. Both sums start from x[i] (or
// x[i-spc]) and add going backwards, as the plain code does.
TEXT ·chipDiffNEON(SB), NOSPLIT, $0-40
	MOVD x+0(FP), R0
	MOVD f+8(FP), R1
	MOVD e+16(FP), R2
	MOVD n+24(FP), R3
	MOVD spc+32(FP), R4
	LSL  $2, R4, R8

cdloop:
	VEOR V0.B16, V0.B16, V0.B16
	VEOR V1.B16, V1.B16, V1.B16
	MOVD R0, R5
	SUB  R8, R0, R6
	MOVD R4, R7

cdinner:
	VLD1 (R5), [V2.S4]
	VLD1 (R6), [V3.S4]
	FADD(2, 0, 0)
	FADD(3, 1, 1)
	SUB  $4, R5
	SUB  $4, R6
	SUBS $1, R7
	BNE  cdinner

	FSUB(0, 1, 4)
	FADD(0, 1, 5)
	VST1.P [V4.S4], 16(R1)
	VST1.P [V5.S4], 16(R2)
	ADD    $16, R0
	SUBS   $4, R3
	BNE    cdloop
	RET

// func chipDiff4NEON(x, f, e *float32, n int)
//
// chipDiffNEON for spc = 4, the usual case. A bit's first chip is the second
// chip of the bit that ended four samples earlier, which is the vector the
// previous round of the loop summed, so each round adds up only one chip.
TEXT ·chipDiff4NEON(SB), NOSPLIT, $0-32
	MOVD x+0(FP), R0
	MOVD f+8(FP), R1
	MOVD e+16(FP), R2
	MOVD n+24(FP), R3
	SUB  $4, R0, R5
	SUB  $8, R0, R6
	SUB  $12, R0, R7

	// The chip that ends just before x[0..3]: sums ending at x[-4..-1].
	SUB  $16, R0, R8
	VLD1 (R8), [V1.S4]
	SUB  $4, R8
	VLD1 (R8), [V2.S4]
	FADD(2, 1, 1)
	SUB  $4, R8
	VLD1 (R8), [V2.S4]
	FADD(2, 1, 1)
	SUB  $4, R8
	VLD1 (R8), [V2.S4]
	FADD(2, 1, 1)

cd4loop:
	VLD1.P 16(R0), [V0.S4]
	VLD1.P 16(R5), [V2.S4]
	VLD1.P 16(R6), [V3.S4]
	VLD1.P 16(R7), [V6.S4]
	FADD(2, 0, 0)
	FADD(3, 0, 0)
	FADD(6, 0, 0)
	FSUB(0, 1, 4)
	FADD(0, 1, 5)
	VST1.P [V4.S4], 16(R1)
	VST1.P [V5.S4], 16(R2)
	VORR   V0.B16, V0.B16, V1.B16
	SUBS   $4, R3
	BNE    cd4loop
	RET

// Lanes greater than zero become all ones.
#define FCMGTZ(n, d) WORD $(0x4EA0C800 | (n)<<5 | (d))

// func sliceNEON(f *float32, sr *uint32, groups, vecs int, pat *uint32) (done int, hit bool)
//
// Slices groups of 4*vecs values of f into bits, one shift register (a lane
// of sr) per position in the group: each register is shifted left and takes
// a 1 if its value is above zero. pat is four vectors: mask1, value1,
// mask2, value2. It stops after the first group in which a register matches
// either pattern, and returns the number of groups sliced and whether the
// last of them matched.
TEXT ·sliceNEON(SB), NOSPLIT, $0-49
	MOVD f+0(FP), R0
	MOVD sr+8(FP), R1
	MOVD groups+16(FP), R2
	MOVD vecs+24(FP), R3
	MOVD pat+32(FP), R4
	VLD1 (R4), [V24.S4, V25.S4, V26.S4, V27.S4]
	MOVD $0, R10 // groups done
	MOVD $0, R11 // hit
	CBZ  R2, slicedone

slicegroup:
	VEOR V20.B16, V20.B16, V20.B16
	MOVD R1, R6
	MOVD R3, R7

slicevec:
	VLD1.P 16(R0), [V0.S4]
	VLD1   (R6), [V1.S4]
	FCMGTZ(0, 2)
	VUSHR  $31, V2.S4, V2.S4
	VSHL   $1, V1.S4, V1.S4
	VORR   V2.B16, V1.B16, V1.B16
	VST1.P [V1.S4], 16(R6)
	VAND   V24.B16, V1.B16, V3.B16
	VCMEQ  V25.S4, V3.S4, V3.S4
	VAND   V26.B16, V1.B16, V4.B16
	VCMEQ  V27.S4, V4.S4, V4.S4
	VORR   V3.B16, V4.B16, V3.B16
	VORR   V3.B16, V20.B16, V20.B16
	SUBS   $1, R7
	BNE    slicevec

	ADD  $1, R10
	VMOV V20.D[0], R8
	VMOV V20.D[1], R9
	ORR  R8, R9
	CBNZ R9, slicehit
	CMP  R2, R10
	BLT  slicegroup
	B    slicedone

slicehit:
	MOVD $1, R11

slicedone:
	MOVD  R10, done+40(FP)
	MOVB  R11, hit+48(FP)
	RET

// Add neighbouring lanes (FADDP on vectors), and the two low lanes into a
// scalar: together the sum of four lanes.
#define FADDPV(m, n, d) WORD $(0x6E20D400 | (m)<<16 | (n)<<5 | (d))
#define FADDPS(n, d) WORD $(0x7E30D800 | (n)<<5 | (d))

// func resampleNEON(dstRe, dstIm, xr, xi, taps *float32, n, p, l, m, t, count int) (n2, p2 int)
//
// resamplePlain with the filter applied four taps at a time; t must be a
// multiple of 4.
TEXT ·resampleNEON(SB), NOSPLIT, $0-104
	MOVD dstRe+0(FP), R0
	MOVD dstIm+8(FP), R1
	MOVD xr+16(FP), R2
	MOVD xi+24(FP), R3
	MOVD taps+32(FP), R4
	MOVD n+40(FP), R5
	MOVD p+48(FP), R6
	MOVD l+56(FP), R7
	MOVD m+64(FP), R8
	MOVD t+72(FP), R9
	MOVD count+80(FP), R10
	CBZ  R10, rsdone

rsloop:
	MUL  R6, R9, R11
	ADD  R11<<2, R4, R11 // the phase's row of taps
	ADD  R5<<2, R2, R12
	ADD  R5<<2, R3, R13
	VEOR V0.B16, V0.B16, V0.B16
	VEOR V1.B16, V1.B16, V1.B16
	MOVD R9, R14

rsinner:
	VLD1.P 16(R11), [V2.S4]
	VLD1.P 16(R12), [V3.S4]
	VLD1.P 16(R13), [V4.S4]
	VFMLA  V2.S4, V3.S4, V0.S4
	VFMLA  V2.S4, V4.S4, V1.S4
	SUBS   $4, R14
	BNE    rsinner

	FADDPV(0, 0, 0)
	FADDPS(0, 0)
	FADDPV(1, 1, 1)
	FADDPS(1, 1)
	FMOVS F0, (R0)
	FMOVS F1, (R1)
	ADD   $4, R0
	ADD   $4, R1
	ADD   R8, R6

rsstep:
	CMP R7, R6
	BLT rsnext
	SUB R7, R6
	ADD $1, R5
	B   rsstep

rsnext:
	SUBS $1, R10
	BNE  rsloop

rsdone:
	MOVD R5, n2+88(FP)
	MOVD R6, p2+96(FP)
	RET

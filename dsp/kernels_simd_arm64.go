//go:build goexperiment.simd && arm64

package dsp

import (
	"simd/archsimd"
	"unsafe"
)

// The vector kernels in Go's SIMD package on 64-bit ARM, where the vectors
// are NEON's and always there. They are the faster set on Apple processors,
// and the slower on a Raspberry Pi (see kernels_asm.go).
func init() {
	register(simdSet("Go SIMD"))
}

// polyphaseSimd is the filter of one frame: for i < m, accRe[i] is the sum
// over s < p of taps[s*m+i] * xr[s*m+i], and accIm the same with xi. m is a
// multiple of 4.
func polyphaseSimd(accRe, accIm, taps, xr, xi []float32, m, p int) {
	_, _, _, _, _ = accRe[m-1], accIm[m-1], taps[m*p-1], xr[m*p-1], xi[m*p-1]
	polyphase4(&accRe[0], &accIm[0], &taps[0], &xr[0], &xi[0], 0, m, p)
}

// convertSimd splits n interleaved signed 8-bit I/Q samples (a multiple of
// 16) into float32 re and im with the offsets dcRe and dcIm subtracted, and
// returns the sums of the raw I and of the raw Q values. The sums are kept
// in float32 lanes, which is exact as long as n is at most 2^15.
func convertSimd(iq []byte, re, im []float32, n int, dcRe, dcIm float32) (sumRe, sumIm float32) {
	_, _, _ = iq[2*n-1], re[n-1], im[n-1]
	p, r, i := unsafe.Pointer(&iq[0]), &re[0], &im[0]
	offRe, offIm := archsimd.BroadcastFloat32x4(dcRe), archsimd.BroadcastFloat32x4(dcIm)
	var accRe, accIm f32x4
	// widen turns sixteen bytes into four vectors of four floats.
	widen := func(b archsimd.Int8x16) (f32x4, f32x4, f32x4, f32x4) {
		lo, hi := b.ExtendLo8ToInt16(), b.HiToLo().ExtendLo8ToInt16()
		return lo.ExtendLo4ToInt32().ConvertToFloat32(), lo.HiToLo().ExtendLo4ToInt32().ConvertToFloat32(),
			hi.ExtendLo4ToInt32().ConvertToFloat32(), hi.HiToLo().ExtendLo4ToInt32().ConvertToFloat32()
	}
	for k := 0; k < n; k += 16 {
		a := archsimd.LoadInt8x16Array((*[16]int8)(unsafe.Add(p, 2*k)))
		b := archsimd.LoadInt8x16Array((*[16]int8)(unsafe.Add(p, 2*k+16)))
		v0, v1, v2, v3 := widen(a.ConcatEven(b)) // the sixteen I values
		accRe = accRe.Add(v0.Add(v1).Add(v2.Add(v3)))
		st(v0.Sub(offRe), r, k)
		st(v1.Sub(offRe), r, k+4)
		st(v2.Sub(offRe), r, k+8)
		st(v3.Sub(offRe), r, k+12)
		v0, v1, v2, v3 = widen(a.ConcatOdd(b)) // the sixteen Q values
		accIm = accIm.Add(v0.Add(v1).Add(v2.Add(v3)))
		st(v0.Sub(offIm), i, k)
		st(v1.Sub(offIm), i, k+4)
		st(v2.Sub(offIm), i, k+8)
		st(v3.Sub(offIm), i, k+12)
	}
	sum := func(v f32x4) float32 { return v.GetElem(0) + v.GetElem(1) + v.GetElem(2) + v.GetElem(3) }
	return sum(accRe), sum(accIm)
}

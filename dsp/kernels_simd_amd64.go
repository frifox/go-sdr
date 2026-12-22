//go:build goexperiment.simd && amd64

package dsp

import (
	"simd/archsimd"
	"unsafe"
)

// The vector kernels in Go's SIMD package on x64. They need AVX2 and FMA,
// which Intel processors have had since 2013 (Haswell) and AMD's since 2015
// (Excavator; all Ryzen). A processor without them runs the plain loops:
// the check is made once, when the program starts, and the kernels are
// only offered where it passes. Rosetta, which runs x64
// programs on Apple processors, has AVX2 but not FMA, so it runs the plain
// loops too.
//
// The filter and the sample conversion work in vectors of eight float32;
// the FFT stages keep the four lanes they have on ARM, one frame to a lane
// (kernels_simd.go), in the 128-bit forms of the same instructions.
func init() {
	if archsimd.X86.AVX2() && archsimd.X86.FMA() {
		register(simdSet("Go SIMD (AVX2)"))
	}
}

type f32x8 = archsimd.Float32x8

func ld8(p *float32, i int) f32x8 {
	return archsimd.LoadFloat32x8Array((*[8]float32)(unsafe.Add(unsafe.Pointer(p), i*4)))
}

func st8(v f32x8, p *float32, i int) {
	v.StoreArray((*[8]float32)(unsafe.Add(unsafe.Pointer(p), i*4)))
}

// polyphaseSimd is the filter of one frame: for i < m, accRe[i] is the sum
// over s < p of taps[s*m+i] * xr[s*m+i], and accIm the same with xi. m is a
// multiple of 4: eight columns are taken at a time, and a last four where
// it is not a multiple of 8.
func polyphaseSimd(accRe, accIm, taps, xr, xi []float32, m, p int) {
	_, _, _, _, _ = accRe[m-1], accIm[m-1], taps[m*p-1], xr[m*p-1], xi[m*p-1]
	ar, ai, t, r, i := &accRe[0], &accIm[0], &taps[0], &xr[0], &xi[0]
	c := 0
	for ; c+8 <= m; c += 8 {
		var sr, si f32x8
		for o := c; o < m*p; o += m {
			w := ld8(t, o)
			sr = w.MulAdd(ld8(r, o), sr)
			si = w.MulAdd(ld8(i, o), si)
		}
		st8(sr, ar, c)
		st8(si, ai, c)
	}
	polyphase4(ar, ai, t, r, i, c, m, p)
}

// convertSimd splits n interleaved signed 8-bit I/Q samples (a multiple of
// 16) into float32 re and im with the offsets dcRe and dcIm subtracted, and
// returns the sums of the raw I and of the raw Q values. The sums are kept
// in float32 lanes, which is exact as long as n is at most 2^15.
func convertSimd(iq []byte, re, im []float32, n int, dcRe, dcIm float32) (sumRe, sumIm float32) {
	_, _, _ = iq[2*n-1], re[n-1], im[n-1]
	p, r, i := unsafe.Pointer(&iq[0]), &re[0], &im[0]
	offRe, offIm := archsimd.BroadcastFloat32x8(dcRe), archsimd.BroadcastFloat32x8(dcIm)
	var accRe, accIm f32x8
	for k := 0; k < n; k += 8 {
		// Eight samples are sixteen bytes, I before Q: read as eight 16-bit
		// values, each has its I in the low byte and its Q in the high one.
		// The shifts are arithmetic, so both come out with their signs.
		w := archsimd.LoadInt8x16Array((*[16]int8)(unsafe.Add(p, 2*k))).AsInt16x8()
		vi := w.ShiftAllLeft(8).ShiftAllRight(8).ExtendToInt32().ConvertToFloat32()
		vq := w.ShiftAllRight(8).ExtendToInt32().ConvertToFloat32()
		accRe = accRe.Add(vi)
		accIm = accIm.Add(vq)
		st8(vi.Sub(offRe), r, k)
		st8(vq.Sub(offIm), i, k)
	}
	sum := func(v f32x8) float32 {
		s := v.GetLo().Add(v.GetHi())
		return s.GetElem(0) + s.GetElem(1) + s.GetElem(2) + s.GetElem(3)
	}
	return sum(accRe), sum(accIm)
}

//go:build goexperiment.simd && arm64 && ((darwin && !asmkernels) || simdkernels)

package dsp

import (
	"simd/archsimd"
	"unsafe"
)

// The vector kernels written with Go's SIMD package (experimental in Go
// 1.27: build with GOEXPERIMENT=simd, as the Makefile does). Four float32
// lanes per vector, which on 64-bit ARM is NEON and always there. A macOS
// build uses these; a Linux build uses the same kernels in assembly, which
// were faster on a Raspberry Pi 4 (see kernels_asm.go).
//
// Every kernel checks the lengths of its slices once and then loads and
// stores through ld and st, which do not check again: with a check on each
// access the filter bank ran a quarter slower.
const (
	haveVector = true
	kernels    = "Go SIMD"
)

type (
	f32x4 = archsimd.Float32x4
	u32x4 = archsimd.Uint32x4
)

// ld returns the four values from p[i] on as a vector.
func ld(p *float32, i int) f32x4 {
	return archsimd.LoadFloat32x4Array((*[4]float32)(unsafe.Add(unsafe.Pointer(p), i*4)))
}

// st stores v at p[i] and the three places after it.
func st(v f32x4, p *float32, i int) {
	v.StoreArray((*[4]float32)(unsafe.Add(unsafe.Pointer(p), i*4)))
}

// polyphaseVec is the filter of one frame: for i < m, accRe[i] is the sum
// over s < p of taps[s*m+i] * xr[s*m+i], and accIm the same with xi. m is a
// multiple of 4.
func polyphaseVec(accRe, accIm, taps, xr, xi []float32, m, p int) {
	_, _, _, _, _ = accRe[m-1], accIm[m-1], taps[m*p-1], xr[m*p-1], xi[m*p-1]
	ar, ai, t, r, i := &accRe[0], &accIm[0], &taps[0], &xr[0], &xi[0]
	for c := 0; c < m; c += 4 {
		var sr, si f32x4
		for o := c; o < m*p; o += m {
			w := ld(t, o)
			sr = w.MulAdd(ld(r, o), sr)
			si = w.MulAdd(ld(i, o), si)
		}
		st(sr, ar, c)
		st(si, ai, c)
	}
}

// transposeVec turns four frames into lanes. src holds four rows of m
// values; column i of them becomes the vector at dst[off[i]], which puts
// the columns in the FFT's input order on the way. m is a multiple of 4.
func transposeVec(src, dst []float32, off []uint32, m int) {
	_, _, _ = src[4*m-1], dst[4*m-1], off[m-1]
	s, d := &src[0], &dst[0]
	for c := 0; c < m; c += 4 {
		r0, r1 := ld(s, c).ToBits(), ld(s, m+c).ToBits()
		r2, r3 := ld(s, 2*m+c).ToBits(), ld(s, 3*m+c).ToBits()
		a, b := r0.InterleaveLo(r2), r0.InterleaveHi(r2) // a0 c0 a1 c1, a2 c2 a3 c3
		e, f := r1.InterleaveLo(r3), r1.InterleaveHi(r3) // b0 d0 b1 d1, b2 d2 b3 d3
		st(a.InterleaveLo(e).BitsToFloat32(), d, int(off[c]))
		st(a.InterleaveHi(e).BitsToFloat32(), d, int(off[c+1]))
		st(b.InterleaveLo(f).BitsToFloat32(), d, int(off[c+2]))
		st(b.InterleaveHi(f).BitsToFloat32(), d, int(off[c+3]))
	}
}

// The FFT stages work on elements that are vectors of four lanes, one frame
// per lane: element k of re is re[4k:4k+4].

// r2firstVec is the first stage: neighbours a, b become a+b, a-b.
func r2firstVec(re, im []float32, pairs int) {
	_, _ = re[8*pairs-1], im[8*pairs-1]
	r, i := &re[0], &im[0]
	for k := 0; k < 8*pairs; k += 8 {
		ar, br := ld(r, k), ld(r, k+4)
		ai, bi := ld(i, k), ld(i, k+4)
		st(ar.Add(br), r, k)
		st(ar.Sub(br), r, k+4)
		st(ai.Add(bi), i, k)
		st(ai.Sub(bi), i, k+4)
	}
}

// r2Vec is a radix-2 stage: blocks of prev elements pair up. tw holds, for
// each k below prev, the twiddle's real part four times and then its
// imaginary part four times.
func r2Vec(re, im, tw []float32, prev, blocks int) {
	n := 8 * prev * blocks
	_, _, _ = re[n-1], im[n-1], tw[8*prev-1]
	r, i, w := &re[0], &im[0], &tw[0]
	for b := 0; b < n; b += 8 * prev {
		for k := 0; k < prev; k++ {
			wr, wi := ld(w, 8*k), ld(w, 8*k+4)
			lo, hi := b+4*k, b+4*k+4*prev
			xr, xi := ld(r, hi), ld(i, hi)
			br := xr.Mul(wr).Sub(xi.Mul(wi))
			bi := xr.MulAdd(wi, xi.Mul(wr))
			ar, ai := ld(r, lo), ld(i, lo)
			st(ar.Add(br), r, lo)
			st(ai.Add(bi), i, lo)
			st(ar.Sub(br), r, hi)
			st(ai.Sub(bi), i, hi)
		}
	}
}

// r3Vec is a radix-3 stage: blocks of prev elements combine in threes. tw
// holds, for each k below prev, four copies each of w1's real and imaginary
// part and then of w2's.
func r3Vec(re, im, tw []float32, prev, blocks int) {
	n := 12 * prev * blocks
	_, _, _ = re[n-1], im[n-1], tw[16*prev-1]
	r, i, w := &re[0], &im[0], &tw[0]
	sin60 := archsimd.BroadcastFloat32x4(0.8660254037844386)
	half := archsimd.BroadcastFloat32x4(0.5)
	for b := 0; b < n; b += 12 * prev {
		for k := 0; k < prev; k++ {
			w1r, w1i, w2r, w2i := ld(w, 16*k), ld(w, 16*k+4), ld(w, 16*k+8), ld(w, 16*k+12)
			i0 := b + 4*k
			i1 := i0 + 4*prev
			i2 := i1 + 4*prev
			a1r, a1i := ld(r, i1), ld(i, i1)
			a2r, a2i := ld(r, i2), ld(i, i2)
			t1r := a1r.Mul(w1r).Sub(a1i.Mul(w1i))
			t1i := a1r.MulAdd(w1i, a1i.Mul(w1r))
			t2r := a2r.Mul(w2r).Sub(a2i.Mul(w2i))
			t2i := a2r.MulAdd(w2i, a2i.Mul(w2r))
			sr, si := t1r.Add(t2r), t1i.Add(t2i)
			// -j * sin(60) * (t1 - t2)
			nr, ni := t1i.Sub(t2i).Mul(sin60), t1r.Sub(t2r).Mul(sin60)
			a0r, a0i := ld(r, i0), ld(i, i0)
			mr, mi := a0r.Sub(sr.Mul(half)), a0i.Sub(si.Mul(half))
			st(a0r.Add(sr), r, i0)
			st(a0i.Add(si), i, i0)
			st(mr.Add(nr), r, i1)
			st(mi.Sub(ni), i, i1)
			st(mr.Sub(nr), r, i2)
			st(mi.Add(ni), i, i2)
		}
	}
}

// powerVec stores, for each of the m channels, re^2 + im^2 of its four
// lanes (four frames in a row) at rows[ch][off:off+4].
func powerVec(re, im []float32, rows []*float32, off, m int) {
	_, _, _ = re[4*m-1], im[4*m-1], rows[m-1]
	r, i := &re[0], &im[0]
	for ch := 0; ch < m; ch++ {
		x, y := ld(r, 4*ch), ld(i, 4*ch)
		st(y.MulAdd(y, x.Mul(x)), rows[ch], off)
	}
}

// convertVec splits n interleaved signed 8-bit I/Q samples (a multiple of
// 16) into float32 re and im with the offsets dcRe and dcIm subtracted, and
// returns the sums of the raw I and of the raw Q values. The sums are kept
// in float32 lanes, which is exact as long as n is at most 2^15.
func convertVec(iq []byte, re, im []float32, n int, dcRe, dcIm float32) (sumRe, sumIm float32) {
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

// chipDiffVec is ChipDiff for n values (a multiple of 4), adding in the
// same order as the plain code so that both give the same bits.
func chipDiffVec(x []float32, off int, f, e []float32, n, spc int) {
	_, _, _, _ = x[off-2*spc+1], x[off+n-1], f[n-1], e[n-1]
	p, pf, pe := &x[0], &f[0], &e[0]
	if spc == 4 {
		// A bit's first chip is the second chip of the bit that ended four
		// samples earlier, which is the vector the previous round summed.
		first := ld(p, off-4).Add(ld(p, off-5)).Add(ld(p, off-6)).Add(ld(p, off-7))
		for i := 0; i < n; i += 4 {
			t := off + i
			second := ld(p, t).Add(ld(p, t-1)).Add(ld(p, t-2)).Add(ld(p, t-3))
			st(first.Sub(second), pf, i)
			st(first.Add(second), pe, i)
			first = second
		}
		return
	}
	for i := 0; i < n; i += 4 {
		var first, second f32x4
		for j := 0; j < spc; j++ {
			second = second.Add(ld(p, off+i-j))
			first = first.Add(ld(p, off+i-spc-j))
		}
		st(first.Sub(second), pf, i)
		st(first.Add(second), pe, i)
	}
}

// sliceVec is SliceGroups for registers in whole vectors (len(sr) a
// multiple of 4).
func sliceVec(f []float32, sr []uint32, groups int, pat *Patterns) (done int, hit bool) {
	n := len(sr)
	_ = f[groups*n-1]
	pf, ps := &f[0], unsafe.Pointer(&sr[0])
	var zero f32x4
	one := archsimd.BroadcastUint32x4(1)
	mask1, value1 := archsimd.BroadcastUint32x4(pat.Mask1), archsimd.BroadcastUint32x4(pat.Value1)
	mask2, value2 := archsimd.BroadcastUint32x4(pat.Mask2), archsimd.BroadcastUint32x4(pat.Value2)
	for g := 0; g < groups; g++ {
		var any u32x4
		for k := 0; k < n; k += 4 {
			reg := (*[4]uint32)(unsafe.Add(ps, 4*k))
			bit := one.Masked(ld(pf, g*n+k).Greater(zero))
			v := archsimd.LoadUint32x4Array(reg).ShiftAllLeft(1).Or(bit)
			v.StoreArray(reg)
			match := v.And(mask1).Equal(value1).Or(v.And(mask2).Equal(value2))
			any = any.Or(one.Masked(match))
		}
		if any.GetElem(0)|any.GetElem(1)|any.GetElem(2)|any.GetElem(3) != 0 {
			return g + 1, true
		}
	}
	return groups, false
}

// resampleVec is resamplePlain with the filter applied four taps at a time;
// t is a multiple of 4.
func resampleVec(dstRe, dstIm, xr, xi, taps []float32, n, p, l, m, t, count int) (int, int) {
	last := n + (p+(count-1)*m)/l // where the last output's window starts
	_, _, _, _, _ = dstRe[count-1], dstIm[count-1], xr[last+t-1], xi[last+t-1], taps[l*t-1]
	pr, pi, pt := &xr[0], &xi[0], &taps[0]
	for i := 0; i < count; i++ {
		var sr, si f32x4
		for j := 0; j < t; j += 4 {
			w := ld(pt, p*t+j)
			sr = w.MulAdd(ld(pr, n+j), sr)
			si = w.MulAdd(ld(pi, n+j), si)
		}
		dstRe[i] = sr.GetElem(0) + sr.GetElem(1) + sr.GetElem(2) + sr.GetElem(3)
		dstIm[i] = si.GetElem(0) + si.GetElem(1) + si.GetElem(2) + si.GetElem(3)
		for p += m; p >= l; p -= l {
			n++
		}
	}
	return n, p
}

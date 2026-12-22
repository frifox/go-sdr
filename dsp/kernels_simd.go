//go:build goexperiment.simd && (arm64 || amd64)

package dsp

import (
	"simd/archsimd"
	"unsafe"
)

// The vector kernels written with Go's SIMD package (experimental in Go
// 1.27: build with GOEXPERIMENT=simd, as the Makefile does), for 64-bit ARM
// and for x64. This file holds what the two share: kernels in vectors of
// four float32, which are NEON on ARM and the 128-bit forms of AVX on x64.
// What differs between them (whether the processor has the instructions,
// and the kernels that gain from x64's wider vectors) is in
// kernels_simd_arm64.go and kernels_simd_amd64.go.
//
// Every kernel checks the lengths of its slices once and then loads and
// stores through ld and st, which do not check again: with a check on each
// access the filter bank ran a quarter slower.

// simdSet is this file's kernels as a set, under the name the processor's
// own file gives them.
func simdSet(name string) kernelSet {
	return kernelSet{
		id: "simd", name: name,
		polyphase: polyphaseSimd, transpose: transposeSimd, r2first: r2firstSimd, r2: r2Simd, r3: r3Simd,
		power: powerSimd, convert: convertSimd, chipDiff: chipDiffSimd, slice: sliceSimd, resample: resampleSimd,
	}
}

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

// polyphase4 is the filter of one frame, from column `from` on: for
// from <= i < m, accRe[i] is the sum over s < p of taps[s*m+i] * xr[s*m+i],
// and accIm the same with xi. m - from is a multiple of 4. The caller has
// checked the slices' lengths.
func polyphase4(ar, ai, t, r, i *float32, from, m, p int) {
	for c := from; c < m; c += 4 {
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

// transposeSimd turns four frames into lanes. src holds four rows of m
// values; column i of them becomes the vector at dst[off[i]], which puts
// the columns in the FFT's input order on the way. m is a multiple of 4.
func transposeSimd(src, dst []float32, off []uint32, m int) {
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

// r2firstSimd is the first stage: neighbours a, b become a+b, a-b.
func r2firstSimd(re, im []float32, pairs int) {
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

// r2Simd is a radix-2 stage: blocks of prev elements pair up. tw holds, for
// each k below prev, the twiddle's real part four times and then its
// imaginary part four times.
func r2Simd(re, im, tw []float32, prev, blocks int) {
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

// r3Simd is a radix-3 stage: blocks of prev elements combine in threes. tw
// holds, for each k below prev, four copies each of w1's real and imaginary
// part and then of w2's.
func r3Simd(re, im, tw []float32, prev, blocks int) {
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

// powerSimd stores, for each of the m channels, re^2 + im^2 of its four
// lanes (four frames in a row) at rows[ch][off:off+4].
func powerSimd(re, im []float32, rows []*float32, off, m int) {
	_, _, _ = re[4*m-1], im[4*m-1], rows[m-1]
	r, i := &re[0], &im[0]
	for ch := 0; ch < m; ch++ {
		x, y := ld(r, 4*ch), ld(i, 4*ch)
		st(y.MulAdd(y, x.Mul(x)), rows[ch], off)
	}
}

// chipDiffSimd is ChipDiff for n values (a multiple of 4), adding in the
// same order as the plain code so that both give the same bits.
func chipDiffSimd(x []float32, off int, f, e []float32, n, spc int) {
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

// sliceSimd is SliceGroups for registers in whole vectors (len(sr) a
// multiple of 4).
func sliceSimd(f []float32, sr []uint32, groups int, pat *Patterns) (done int, hit bool) {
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

// resampleSimd is resamplePlain with the filter applied four taps at a time;
// t is a multiple of 4.
func resampleSimd(dstRe, dstIm, xr, xi, taps []float32, n, p, l, m, t, count int) (int, int) {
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

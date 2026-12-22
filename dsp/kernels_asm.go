//go:build arm64 && !(goexperiment.simd && ((darwin && !asmkernels) || simdkernels))

package dsp

import "unsafe"

// The vector kernels in assembly (kernels_arm64.s), for 64-bit ARM. They
// are what a Linux build uses: on a Raspberry Pi 4 (Cortex-A72) they
// decoded 32.8 MB/s per core against 27.0 for the same kernels written with
// Go 1.27's SIMD package (kernels_simd.go), which spends an extra
// instruction on every vector load and store. On an Apple M-series the Go
// version is the faster, so a macOS build uses that one when it can (Go
// 1.27 with GOEXPERIMENT=simd).
//
// To compare the two again with a later Go: the build tag simdkernels
// selects the Go kernels on Linux too and asmkernels the assembly on macOS;
// `make bench-pi` times both on the Pi.
const (
	haveVector = true
	kernels    = "assembly"
)

//go:noescape
func polyphaseNEON(accRe, accIm, taps, xr, xi *float32, m, p int)

//go:noescape
func transposeNEON(src, dst *float32, off *uint32, m int)

//go:noescape
func r2firstNEON(re, im *float32, pairs int)

//go:noescape
func r2NEON(re, im, tw *float32, prev, blocks int)

//go:noescape
func r3NEON(re, im, tw, consts *float32, prev, blocks int)

//go:noescape
func powerNEON(re, im *float32, rows **float32, off, m int)

//go:noescape
func convertNEON(iq *int8, re, im *float32, n int, dc, sums *float32)

//go:noescape
func chipDiffNEON(x, f, e *float32, n, spc int)

//go:noescape
func chipDiff4NEON(x, f, e *float32, n int)

//go:noescape
func sliceNEON(f *float32, sr *uint32, groups, vecs int, pat *uint32) (done int, hit bool)

//go:noescape
func resampleNEON(dstRe, dstIm, xr, xi, taps *float32, n, p, l, m, t, count int) (n2, p2 int)

// The functions below are what the rest of the package calls; see
// kernels_simd.go for what each one computes. They check that the slices
// are long enough, which the assembly takes on trust.

func polyphaseVec(accRe, accIm, taps, xr, xi []float32, m, p int) {
	_, _, _, _, _ = accRe[m-1], accIm[m-1], taps[m*p-1], xr[m*p-1], xi[m*p-1]
	polyphaseNEON(&accRe[0], &accIm[0], &taps[0], &xr[0], &xi[0], m, p)
}

func transposeVec(src, dst []float32, off []uint32, m int) {
	_, _, _ = src[4*m-1], dst[4*m-1], off[m-1]
	transposeNEON(&src[0], &dst[0], &off[0], m)
}

func r2firstVec(re, im []float32, pairs int) {
	_, _ = re[8*pairs-1], im[8*pairs-1]
	r2firstNEON(&re[0], &im[0], pairs)
}

func r2Vec(re, im, tw []float32, prev, blocks int) {
	n := 8 * prev * blocks
	_, _, _ = re[n-1], im[n-1], tw[8*prev-1]
	r2NEON(&re[0], &im[0], &tw[0], prev, blocks)
}

// sin(60 degrees) four times, then 0.5 four times.
var r3consts = [8]float32{0.8660254037844386, 0.8660254037844386, 0.8660254037844386, 0.8660254037844386, 0.5, 0.5, 0.5, 0.5}

func r3Vec(re, im, tw []float32, prev, blocks int) {
	n := 12 * prev * blocks
	_, _, _ = re[n-1], im[n-1], tw[16*prev-1]
	r3NEON(&re[0], &im[0], &tw[0], &r3consts[0], prev, blocks)
}

func powerVec(re, im []float32, rows []*float32, off, m int) {
	_, _, _ = re[4*m-1], im[4*m-1], rows[m-1]
	powerNEON(&re[0], &im[0], &rows[0], off*4, m)
}

func convertVec(iq []byte, re, im []float32, n int, dcRe, dcIm float32) (sumRe, sumIm float32) {
	_, _, _ = iq[2*n-1], re[n-1], im[n-1]
	dc := [8]float32{dcRe, dcRe, dcRe, dcRe, dcIm, dcIm, dcIm, dcIm}
	var sums [8]float32
	convertNEON((*int8)(unsafe.Pointer(&iq[0])), &re[0], &im[0], n, &dc[0], &sums[0])
	return sums[0] + sums[1] + sums[2] + sums[3], sums[4] + sums[5] + sums[6] + sums[7]
}

func chipDiffVec(x []float32, off int, f, e []float32, n, spc int) {
	_, _, _, _ = x[off-2*spc+1], x[off+n-1], f[n-1], e[n-1]
	if spc == 4 {
		chipDiff4NEON(&x[off], &f[0], &e[0], n)
	} else {
		chipDiffNEON(&x[off], &f[0], &e[0], n, spc)
	}
}

func sliceVec(f []float32, sr []uint32, groups int, pat *Patterns) (done int, hit bool) {
	n := len(sr)
	_ = f[groups*n-1]
	v := [16]uint32{
		pat.Mask1, pat.Mask1, pat.Mask1, pat.Mask1, pat.Value1, pat.Value1, pat.Value1, pat.Value1,
		pat.Mask2, pat.Mask2, pat.Mask2, pat.Mask2, pat.Value2, pat.Value2, pat.Value2, pat.Value2,
	}
	return sliceNEON(&f[0], &sr[0], groups, n/4, &v[0])
}

func resampleVec(dstRe, dstIm, xr, xi, taps []float32, n, p, l, m, t, count int) (int, int) {
	last := n + (p+(count-1)*m)/l // where the last output's window starts
	_, _, _, _, _ = dstRe[count-1], dstIm[count-1], xr[last+t-1], xi[last+t-1], taps[l*t-1]
	return resampleNEON(&dstRe[0], &dstIm[0], &xr[0], &xi[0], &taps[0], n, p, l, m, t, count)
}

//go:build !arm64

package dsp

// No vector kernels for this processor: the plain loops do the work, and
// none of these is ever called.
const (
	haveVector = false
	kernels    = "plain"
)

func polyphaseVec(accRe, accIm, taps, xr, xi []float32, m, p int) { panic("dsp: no vector kernels") }
func transposeVec(src, dst []float32, off []uint32, m int)        { panic("dsp: no vector kernels") }
func r2firstVec(re, im []float32, pairs int)                      { panic("dsp: no vector kernels") }
func r2Vec(re, im, tw []float32, prev, blocks int)                { panic("dsp: no vector kernels") }
func r3Vec(re, im, tw []float32, prev, blocks int)                { panic("dsp: no vector kernels") }
func powerVec(re, im []float32, rows []*float32, off, m int)      { panic("dsp: no vector kernels") }
func chipDiffVec(x []float32, off int, f, e []float32, n, spc int) {
	panic("dsp: no vector kernels")
}

func convertVec(iq []byte, re, im []float32, n int, dcRe, dcIm float32) (sumRe, sumIm float32) {
	panic("dsp: no vector kernels")
}

func sliceVec(f []float32, sr []uint32, groups int, pat *Patterns) (done int, hit bool) {
	panic("dsp: no vector kernels")
}

func resampleVec(dstRe, dstIm, xr, xi, taps []float32, n, p, l, m, t, count int) (int, int) {
	panic("dsp: no vector kernels")
}

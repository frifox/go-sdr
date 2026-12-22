package dsp

// Kernels names the form of the inner loops in use: "assembly", "Go SIMD"
// (with "(AVX2)" on x64) or "plain". kernels.go says how it is chosen.
func Kernels() string {
	if !haveVector || noVector {
		return "plain"
	}
	return kernels
}

// UseVector switches the vector kernels on or off for filter banks made
// from now on and for the demodulator helpers, and returns the previous
// setting. It exists so that tests can check the plain code against the
// vector code on machines that have both; on other machines it does nothing.
func UseVector(on bool) (was bool) {
	was = !noVector
	noVector = !on
	return was && haveVector
}

// ChipDiff prepares a channel's power samples for slicing Manchester bits.
// A bit is two chips of spc samples each. For the bit that ends at sample
// x[off+i], f[i] is the energy of its first chip minus that of its second
// (positive for a one) and e[i] is the energy of both. It fills all of f and
// the same length of e, and reads x from 2*spc-1 samples before off.
func ChipDiff(x []float32, off int, f, e []float32, spc int) {
	n := len(f)
	if n == 0 {
		return
	}
	e = e[:n]
	_, _ = x[off-2*spc+1], x[off+n-1]
	i := 0
	if haveVector && !noVector && n >= 4 {
		i = n &^ 3
		chipDiffVec(x, off, f, e, i, spc)
	} else if n > spc {
		// The first chip of a bit is the second chip of the bit that ended
		// spc samples earlier: sum each chip once, into f, then combine from
		// the end so that the earlier sums are still there to be read.
		for k := range f {
			f[k] = chipSum(x, off+k, spc)
		}
		for k := n - 1; k >= spc; k-- {
			first, second := f[k-spc], f[k]
			f[k], e[k] = first-second, first+second
		}
		n = spc // the first spc bits have no earlier sum in f: finish below
	}
	for ; i < n; i++ {
		first, second := chipSum(x, off+i-spc, spc), chipSum(x, off+i, spc)
		f[i], e[i] = first-second, first+second
	}
}

// chipSum adds the spc values ending at x[t], newest first, which is the
// order the vector kernel uses: both give the same bits.
func chipSum(x []float32, t, spc int) float32 {
	var s float32
	for j := 0; j < spc; j++ {
		s += x[t-j]
	}
	return s
}

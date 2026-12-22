//go:build !arm64

package dsp

// fastestKernels lists the forms of the kernels in the order to try them on
// this processor: off 64-bit ARM there is only the SIMD package's, on x64
// with AVX2 and FMA.
func fastestKernels() []string { return []string{"simd"} }

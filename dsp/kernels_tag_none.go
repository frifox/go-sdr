//go:build !asmkernels && !simdkernels

package dsp

// tagKernels is the form of the kernels a build tag asks for: none here.
// The tags asmkernels and simdkernels make one the default of a build; the
// environment variable GOSDR_KERNELS still overrides them.
const tagKernels = ""

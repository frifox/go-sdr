package dsp

import (
	"fmt"
	"os"
	"strings"
)

// The inner loops of this package exist in up to three forms that compute
// the same thing: plain Go, which every processor runs; NEON assembly for
// 64-bit ARM; and Go's SIMD package (experimental in Go 1.27, and only in a
// build made with GOEXPERIMENT=simd) for 64-bit ARM and for x64 with AVX2
// and FMA. A build holds every form its processor can run, and one is
// chosen as the program starts:
//
//   - the one the environment variable GOSDR_KERNELS names ("assembly",
//     "simd" or "plain"), if it is there;
//   - else the one a build tag names (asmkernels or simdkernels);
//   - else the fastest for the processor as measured: the SIMD package on
//     Apple processors and on x64, the assembly on other 64-bit ARM
//     processors.
//
// UseKernels changes the choice while the program runs.

// kernelSet is one form of the vector kernels. kernels_simd.go says what
// each kernel computes.
type kernelSet struct {
	id        string // what GOSDR_KERNELS and UseKernels call it
	name      string // what Kernels reports
	polyphase func(accRe, accIm, taps, xr, xi []float32, m, p int)
	transpose func(src, dst []float32, off []uint32, m int)
	r2first   func(re, im []float32, pairs int)
	r2        func(re, im, tw []float32, prev, blocks int)
	r3        func(re, im, tw []float32, prev, blocks int)
	power     func(re, im []float32, rows []*float32, off, m int)
	convert   func(iq []byte, re, im []float32, n int, dcRe, dcIm float32) (sumRe, sumIm float32)
	chipDiff  func(x []float32, off int, f, e []float32, n, spc int)
	slice     func(f []float32, sr []uint32, groups int, pat *Patterns) (done int, hit bool)
	resample  func(dstRe, dstIm, xr, xi, taps []float32, n, p, l, m, t, count int) (int, int)
}

var (
	// sets are the vector kernels this build has for this processor.
	sets []kernelSet
	// haveVector says that there are vector kernels, and kernels names the
	// ones in use.
	haveVector bool
	kernels    = "plain"

	// The kernels in use, as the rest of the package calls them. They are
	// only called where haveVector is set.
	polyphaseVec func(accRe, accIm, taps, xr, xi []float32, m, p int)
	transposeVec func(src, dst []float32, off []uint32, m int)
	r2firstVec   func(re, im []float32, pairs int)
	r2Vec        func(re, im, tw []float32, prev, blocks int)
	r3Vec        func(re, im, tw []float32, prev, blocks int)
	powerVec     func(re, im []float32, rows []*float32, off, m int)
	convertVec   func(iq []byte, re, im []float32, n int, dcRe, dcIm float32) (sumRe, sumIm float32)
	chipDiffVec  func(x []float32, off int, f, e []float32, n, spc int)
	sliceVec     func(f []float32, sr []uint32, groups int, pat *Patterns) (done int, hit bool)
	resampleVec  func(dstRe, dstIm, xr, xi, taps []float32, n, p, l, m, t, count int) (int, int)
)

// register offers a set of kernels. The files that hold them call it as the
// program starts, each only where the processor can run its set; the choice
// between them is made again after each.
func register(k kernelSet) {
	sets = append(sets, k)
	choose()
}

// choose puts in use what the environment, the build or the processor asks
// for, of the sets registered so far.
func choose() {
	for _, want := range []string{os.Getenv("GOSDR_KERNELS"), tagKernels} {
		if want != "" && UseKernels(want) == nil {
			return
		}
	}
	for _, want := range fastestKernels() {
		if UseKernels(want) == nil {
			return
		}
	}
}

// activeKernels returns the form in use, by the name UseKernels takes.
func activeKernels() string {
	if haveVector && !noVector {
		for _, k := range sets {
			if k.name == kernels {
				return k.id
			}
		}
	}
	return "plain"
}

// KernelSets lists the forms of the kernels this build can run on this
// processor, by the names UseKernels takes: "assembly", "simd" or both, and
// always "plain".
func KernelSets() []string {
	var out []string
	for _, k := range sets {
		out = append(out, k.id)
	}
	return append(out, "plain")
}

// UseKernels puts one form of the kernels in use: "assembly", "simd" or
// "plain", if KernelSets lists it. The vector forms take over at once,
// filter banks already made included; "plain" is for filter banks made from
// then on, as with UseVector. It is not to be called while a filter bank is
// at work in another goroutine.
func UseKernels(id string) error {
	id = strings.ToLower(strings.TrimSpace(id))
	if id == "plain" {
		noVector = true
		return nil
	}
	for _, k := range sets {
		if k.id != id {
			continue
		}
		polyphaseVec, transposeVec, r2firstVec, r2Vec, r3Vec = k.polyphase, k.transpose, k.r2first, k.r2, k.r3
		powerVec, convertVec, chipDiffVec, sliceVec, resampleVec = k.power, k.convert, k.chipDiff, k.slice, k.resample
		haveVector, kernels, noVector = true, k.name, false
		return nil
	}
	return fmt.Errorf("dsp: no %q kernels in this build for this processor (there are: %s)", id, strings.Join(KernelSets(), ", "))
}

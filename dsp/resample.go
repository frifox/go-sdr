package dsp

import (
	"fmt"
	"math"
)

// rsTaps is the length of the resampler's interpolation filter, in input
// samples. With 40 the response stays within 0.2 dB up to 94% of the input's
// Nyquist frequency, which is where the outermost meter channel of a
// 2.56 Msps capture sits; shorter filters droop there.
const rsTaps = 40

// resampler converts a complex stream from one sample rate to a higher one
// by a ratio of two whole numbers, with a polyphase windowed-sinc filter.
// It is there for radios whose loss-free sample rates are not rates the
// decoder can work at: an RTL-SDR delivers 2.56 Msps without losing samples,
// but the decoder needs a whole number of samples per chip.
//
// Its filter passes the whole input band and leaves the images of the input
// spectrum, which lie beyond the input's Nyquist frequency, to the filter
// bank behind it: they fall in channels that hold nothing else.
type resampler struct {
	l, m int       // l output samples for every m input samples
	taps []float32 // l rows of rsTaps: row p is the filter for a delay of p/l

	// Input the outputs still to come need, oldest first, then what has been
	// staged. The next output is row p applied to re[n:n+rsTaps].
	re, im []float32
	n, p   int
}

func newResampler(inRate, outRate int) (*resampler, error) {
	if inRate <= 0 || outRate < inRate {
		return nil, fmt.Errorf("dsp: cannot resample %d to %d samples/s: the output rate must be the higher", inRate, outRate)
	}
	g := gcd(inRate, outRate)
	r := &resampler{l: outRate / g, m: inRate / g}
	if r.l > 4096 {
		return nil, fmt.Errorf("dsp: resampling %d to %d samples/s is a ratio of %d to %d; at most 4096 steps are supported", inRate, outRate, r.l, r.m)
	}
	const beta = 4.0
	r.taps = make([]float32, r.l*rsTaps)
	for p := 0; p < r.l; p++ {
		row := make([]float64, rsTaps)
		var sum float64
		for j := range row {
			// The output lies p/l of a sample after input rsTaps/2-1 of
			// the window.
			tau := float64(j-rsTaps/2+1) - float64(p)/float64(r.l)
			s := 1.0
			if tau != 0 {
				s = math.Sin(math.Pi*tau) / (math.Pi * tau)
			}
			u := tau / (rsTaps / 2)
			w := 0.0
			if math.Abs(u) < 1 {
				w = bessel0(beta*math.Sqrt(1-u*u)) / bessel0(beta)
			}
			row[j] = s * w
			sum += row[j]
		}
		for j, v := range row {
			r.taps[p*rsTaps+j] = float32(v / sum)
		}
	}
	r.reset()
	return r, nil
}

func gcd(a, b int) int {
	for b != 0 {
		a, b = b, a%b
	}
	return a
}

// reset forgets the input: the stream starts over, as if silence came before.
func (r *resampler) reset() {
	r.re = append(r.re[:0], make([]float32, rsTaps/2-1)...)
	r.im = append(r.im[:0], make([]float32, rsTaps/2-1)...)
	r.n, r.p = 0, 0
}

// stage makes room for k more input samples and returns where they go.
func (r *resampler) stage(k int) (re, im []float32) {
	have := len(r.re)
	r.re = append(r.re, make([]float32, k)...)
	r.im = append(r.im, make([]float32, k)...)
	return r.re[have:], r.im[have:]
}

// pending returns how many outputs the staged input is enough for.
func (r *resampler) pending() int {
	lim := len(r.re) - rsTaps - r.n // how far the window may still move
	if lim < 0 {
		return 0
	}
	return ((lim+1)*r.l - r.p + r.m - 1) / r.m
}

// maxOut returns the most outputs k more input samples can lead to.
func (r *resampler) maxOut(k int) int {
	return (k*r.l+r.m-1)/r.m + 1
}

// run writes the pending outputs to dstRe and dstIm, which must have room
// for them, and drops the input no later output needs.
func (r *resampler) run(dstRe, dstIm []float32) {
	count := r.pending()
	if count == 0 {
		return
	}
	if haveVector && !noVector {
		r.n, r.p = resampleVec(dstRe, dstIm, r.re, r.im, r.taps, r.n, r.p, r.l, r.m, rsTaps, count)
	} else {
		r.n, r.p = resamplePlain(dstRe, dstIm, r.re, r.im, r.taps, r.n, r.p, r.l, r.m, rsTaps, count)
	}
	keep := copy(r.re, r.re[r.n:])
	copy(r.im, r.im[r.n:])
	r.re, r.im = r.re[:keep], r.im[:keep]
	r.n = 0
}

// resamplePlain computes count outputs: each is row p of taps (t values)
// applied to xr and xi from n on, after which the phase p moves on by m and
// the window by one input sample for every l the phase passes. It returns
// the window position and phase for the output after the last.
func resamplePlain(dstRe, dstIm, xr, xi, taps []float32, n, p, l, m, t, count int) (int, int) {
	for i := 0; i < count; i++ {
		row := taps[p*t : p*t+t]
		a, b := xr[n:n+t], xi[n:n+t]
		var sr, si float32
		for j, w := range row {
			sr += w * a[j]
			si += w * b[j]
		}
		dstRe[i], dstIm[i] = sr, si
		for p += m; p >= l; p -= l {
			n++
		}
	}
	return n, p
}

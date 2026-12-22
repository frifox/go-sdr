// Package dsp holds the wideband front end: a 2x-oversampled polyphase filter
// bank that splits the full capture bandwidth into narrow channels and reports
// the instantaneous power in each.
package dsp

import (
	"fmt"
	"math"
	"math/bits"
	"sync"
)

// Channelizer splits a complex baseband stream sampled at fs into M channels
// spaced fs/M apart. Each channel is produced at 2*fs/M samples per second
// (hop = M/2 input samples), so a signal that falls between two channel centres
// is still fully inside the passband of one of them.
//
// Only the power |y|^2 of every channel sample is produced, which is all that
// on-off-keyed signals need and makes the channel phase irrelevant.
type Channelizer struct {
	M   int // channels: even, with no prime factor but 2 and 3
	Hop int // input samples per output frame (M/2)
	P   int // prototype filter taps per channel

	// taps[p][i] multiplies input sample (frameStart + (P-1-p)*M + i); see frame().
	taps [][]float32
	// flat holds the same taps in input order: flat[k] multiplies input
	// sample frameStart + k. Set when the vector kernels are used: frames
	// are then computed four at a time, one per vector lane (see run4).
	flat []float32
	// permOff[i] is where column i goes in the lane-interleaved FFT input:
	// bitrev[i] vectors of four float32 along.
	permOff []uint32

	// Sliding input buffer, deinterleaved to float. The first hist samples are
	// carried over from the previous call.
	re, im []float32
	hist   int // M*P - Hop
	have   int // valid samples in re/im beyond what has been consumed

	// rs, if set, brings the input to the rate the channels are laid out
	// for (see Resample).
	rs *resampler

	// Running estimate of the receiver's DC offset, removed before filtering
	// so it does not sit in the centre channel as a constant carrier.
	dcRe, dcIm float32
	dcInit     bool

	// bitrev is the input permutation of the FFT: digit reversal in the
	// radices of its stages, which for a power of two is bit reversal.
	bitrev []int
	// radix lists the FFT's stages, smallest blocks first, when M is not a
	// power of two; nil selects the radix-2 transform.
	radix   []int
	stages  []stage
	twRe    []float32 // twiddles for the largest stage; smaller stages stride through it
	twIm    []float32
	workers int
	scratch []*fftScratch

	// For BlockPower: the sum of each channel's power, and the power of
	// four frames at a time as the vector kernels leave it.
	blockAcc, blockPw []float32
}

// noVector turns the vector kernels off (for comparing against them).
var noVector = false

type fftScratch struct {
	accRe, accIm []float32
	re, im       []float32

	// For four frames at a time: the filter outputs as four rows of M, the
	// same lane-interleaved (M vectors of four), and where each channel's
	// output row starts.
	rowRe, rowIm []float32
	vRe, vIm     []float32
	rows         []*float32
}

// NewChannelizer builds a filter bank with m channels and p taps per channel.
// workers is the number of goroutines used per Process call.
func NewChannelizer(m, p, workers int) (*Channelizer, error) {
	radix := fftStages(m)
	if m < 8 || m > 4096 || m%2 != 0 || radix == nil {
		return nil, fmt.Errorf("dsp: channel count %d must be an even number in 8..4096 with no prime factor other than 2 and 3 (16, 32, 36, 48, 64, ...)", m)
	}
	if p < 1 || p > 16 {
		return nil, fmt.Errorf("dsp: taps per channel %d must be in 1..16", p)
	}
	if workers < 1 {
		workers = 1
	}
	c := &Channelizer{M: m, Hop: m / 2, P: p, workers: workers}
	c.hist = m*p - c.Hop

	// Prototype low-pass: a Kaiser-windowed sinc that stays flat past the
	// half-way point to the neighbouring channel, so a carrier between two
	// channels loses almost nothing. Its skirt extends beyond the output
	// Nyquist frequency (one channel spacing), which only means a strong
	// carrier is also seen, attenuated, a channel or two away; for power
	// detection that is harmless.
	proto := prototype(m, p)
	c.taps = make([][]float32, p)
	for q := 0; q < p; q++ {
		c.taps[q] = make([]float32, m)
		for i := 0; i < m; i++ {
			// Segment q covers the input samples that are (q*M + r) samples old,
			// r = M-1-i, i.e. it is stored time-forward.
			c.taps[q][i] = float32(proto[q*m+(m-1-i)])
		}
	}

	vector := haveVector && m%4 == 0 && !noVector
	if vector {
		c.flat = make([]float32, m*p)
		for q := 0; q < p; q++ {
			copy(c.flat[(p-1-q)*m:], c.taps[q])
		}
	}
	c.bitrev = make([]int, m)
	tw := m / 2
	if m&(m-1) == 0 {
		logM := bits.TrailingZeros(uint(m))
		for i := range c.bitrev {
			c.bitrev[i] = int(bits.Reverse(uint(i)) >> (bits.UintSize - logM))
		}
	} else {
		c.radix = radix
		for i := range c.bitrev {
			c.bitrev[i] = digitReverse(i, radix)
		}
		tw = m // a radix-3 stage reaches two thirds of the way round
	}
	c.twRe = make([]float32, tw)
	c.twIm = make([]float32, tw)
	for k := 0; k < tw; k++ {
		a := -2 * math.Pi * float64(k) / float64(m)
		c.twRe[k] = float32(math.Cos(a))
		c.twIm[k] = float32(math.Sin(a))
	}
	if c.radix != nil || vector {
		c.stages = buildStages(m, radix)
	}
	if vector {
		c.permOff = make([]uint32, m)
		for i, j := range c.bitrev {
			c.permOff[i] = uint32(j) * 4
		}
	}
	c.scratch = make([]*fftScratch, workers)
	for i := range c.scratch {
		c.scratch[i] = &fftScratch{
			accRe: make([]float32, m), accIm: make([]float32, m),
			re: make([]float32, m), im: make([]float32, m),
		}
		if vector {
			s := c.scratch[i]
			s.rowRe, s.rowIm = make([]float32, 4*m), make([]float32, 4*m)
			s.vRe, s.vIm = make([]float32, 4*m), make([]float32, 4*m)
			s.rows = make([]*float32, m)
		}
	}
	c.Reset()
	return c, nil
}

// prototype returns the M*P tap low-pass prototype, normalised to unity DC gain.
func prototype(m, p int) []float64 {
	n := m * p
	h := make([]float64, n)
	if p == 1 {
		// A single segment is just a windowed FFT; use a Hann window.
		var sum float64
		for i := range h {
			h[i] = 0.5 - 0.5*math.Cos(2*math.Pi*(float64(i)+0.5)/float64(n))
			sum += h[i]
		}
		for i := range h {
			h[i] /= sum
		}
		return h
	}
	cutoff, beta := prototypeShape(p)
	fc := cutoff / float64(m) // -6 dB point, cycles per sample
	mid := float64(n-1) / 2
	var sum float64
	for i := range h {
		t := float64(i) - mid
		s := 2 * fc
		if t != 0 {
			s = math.Sin(2*math.Pi*fc*t) / (math.Pi * t)
		}
		r := t / (mid + 0.5)
		w := bessel0(beta*math.Sqrt(1-r*r)) / bessel0(beta)
		h[i] = s * w
		sum += h[i]
	}
	for i := range h {
		h[i] /= sum
	}
	return h
}

// prototypeShape returns the cutoff (in channel spacings) and Kaiser beta for
// a prototype with p taps per channel. The values were picked by tabulating
// the response: under 0.3 dB loss at half a channel spacing and the lowest
// noise bandwidth (about 1.5 channels) that allows.
func prototypeShape(p int) (cutoff, beta float64) {
	switch {
	case p <= 2:
		return 0.9, 2.5 // 35 dB down at 1.5 spacings
	case p == 3:
		return 0.8, 2.5 // 35 dB
	case p == 4:
		return 0.8, 3.5 // 60 dB
	default:
		return 0.8, 5.0 // 60 dB and falling
	}
}

func bessel0(x float64) float64 {
	sum, term := 1.0, 1.0
	for k := 1; k < 60; k++ {
		term *= (x / (2 * float64(k))) * (x / (2 * float64(k)))
		sum += term
		if term < 1e-12*sum {
			break
		}
	}
	return sum
}

// Reset discards filter history; call it after a gap in the sample stream.
func (c *Channelizer) Reset() {
	if cap(c.re) < c.hist {
		c.re = make([]float32, c.hist, c.hist+1<<17)
		c.im = make([]float32, c.hist, c.hist+1<<17)
	}
	c.re = c.re[:c.hist]
	c.im = c.im[:c.hist]
	for i := range c.re {
		c.re[i], c.im[i] = 0, 0
	}
	c.have = 0
	c.dcInit = false
	c.dcRe, c.dcIm = 0, 0
	if c.rs != nil {
		c.rs.reset()
	}
}

// Resample makes the filter bank take its input at inRate samples per
// second and bring it to outRate, the rate its channels are laid out for,
// before splitting it up. Channel offsets and frame timing stay those of
// outRate. Call it before the first Process.
func (c *Channelizer) Resample(inRate, outRate int) error {
	if inRate == outRate {
		c.rs = nil
		return nil
	}
	rs, err := newResampler(inRate, outRate)
	if err != nil {
		return err
	}
	c.rs = rs
	return nil
}

// ChannelOffset returns the centre of channel ch as a fraction of the sample
// rate, in [-0.5, 0.5).
func (c *Channelizer) ChannelOffset(ch int) float64 {
	if ch >= c.M/2 {
		ch -= c.M
	}
	return float64(ch) / float64(c.M)
}

// MaxFrames returns how many frames a call to Process can produce for n input bytes.
func (c *Channelizer) MaxFrames(n int) int {
	n /= 2
	if c.rs != nil {
		n = c.rs.maxOut(n)
	}
	return (n + c.Hop - 1) / c.Hop
}

// Process consumes interleaved signed 8-bit I/Q samples and writes the power
// of each channel to out[ch][0:frames]. It returns the number of frames
// produced. Samples that do not fill a whole frame are kept for the next call.
// Every out[ch] must have room for MaxFrames(len(iq)) values.
func (c *Channelizer) Process(iq []byte, out [][]float32) int {
	in := len(iq) / 2
	iq = iq[:2*in]
	// The samples go to the end of the sliding buffer, either as they are
	// or, if the input is at another rate, by way of the resampler.
	var n int
	if c.rs == nil {
		n = in
		re, im := c.grow(n)
		c.convert(iq, re, im)
	} else {
		re, im := c.rs.stage(in)
		c.convert(iq, re, im)
		n = c.rs.pending()
		re, im = c.grow(n)
		c.rs.run(re, im)
	}
	c.have += n
	frames := c.have / c.Hop

	if frames > 0 {
		w := c.workers
		if w > frames {
			w = frames
		}
		// The caller's goroutine takes the first share.
		var wg sync.WaitGroup
		for k := 1; k < w; k++ {
			lo, hi := frames*k/w, frames*(k+1)/w
			wg.Add(1)
			go func(s *fftScratch) {
				defer wg.Done()
				c.run(s, lo, hi, out)
			}(c.scratch[k])
		}
		c.run(c.scratch[0], 0, frames/w, out)
		wg.Wait()
	}

	// Slide: keep the history plus any samples short of a full frame.
	used := frames * c.Hop
	c.have -= used
	keep := len(c.re) - used
	copy(c.re, c.re[used:])
	copy(c.im, c.im[used:])
	c.re = c.re[:keep]
	c.im = c.im[:keep]
	return frames
}

// grow lengthens the sliding buffer by n samples and returns the new part.
func (c *Channelizer) grow(n int) (re, im []float32) {
	base := len(c.re)
	if cap(c.re) < base+n {
		re := make([]float32, base, base+n+c.M)
		im := make([]float32, base, base+n+c.M)
		copy(re, c.re)
		copy(im, c.im)
		c.re, c.im = re, im
	}
	c.re = c.re[:base+n]
	c.im = c.im[:base+n]
	return c.re[base:], c.im[base:]
}

// convert turns interleaved signed 8-bit I/Q into float32 re and im (one
// value each per sample) with the receiver's DC offset removed, and keeps
// the estimate of that offset up to date.
func (c *Channelizer) convert(iq []byte, re, im []float32) {
	n := len(iq) / 2
	if n == 0 {
		return
	}
	if !c.dcInit {
		// First block after a reset: seed the estimate from the block itself.
		var sumRe, sumIm int64
		for i := 0; i < n; i++ {
			sumRe += int64(int8(iq[2*i]))
			sumIm += int64(int8(iq[2*i+1]))
		}
		c.dcRe, c.dcIm, c.dcInit = float32(sumRe)/float32(n), float32(sumIm)/float32(n), true
	}
	dcRe, dcIm := c.dcRe, c.dcIm
	var sumRe, sumIm int64
	done := 0
	if c.flat != nil {
		// Sixteen samples at a time, in pieces short enough for the sums
		// to stay exact in float32.
		const piece = 1 << 15
		for done+16 <= n {
			k := (n - done) &^ 15
			if k > piece {
				k = piece
			}
			sr, si := convertVec(iq[2*done:], re[done:], im[done:], k, dcRe, dcIm)
			sumRe += int64(sr)
			sumIm += int64(si)
			done += k
		}
	}
	for i := done; i < n; i++ {
		a, b := int8(iq[2*i]), int8(iq[2*i+1])
		sumRe += int64(a)
		sumIm += int64(b)
		re[i] = float32(a) - dcRe
		im[i] = float32(b) - dcIm
	}
	// Track slowly (time constant around 2^19 samples) so that a carrier
	// sitting exactly on the centre frequency is not mistaken for offset.
	alpha := float32(n) / (1 << 19)
	if alpha > 0.25 {
		alpha = 0.25
	}
	c.dcRe += alpha * (float32(sumRe)/float32(n) - c.dcRe)
	c.dcIm += alpha * (float32(sumIm)/float32(n) - c.dcIm)
}

// run computes frames [lo, hi).
func (c *Channelizer) run(s *fftScratch, lo, hi int, out [][]float32) {
	m := c.M
	fr, fi := s.re[:m], s.im[:m]
	if c.flat != nil && hi-lo >= 4 {
		for ch := range s.rows {
			s.rows[ch] = &out[ch][:hi][0]
		}
		for ; lo+4 <= hi; lo += 4 {
			c.run4(s, lo)
		}
	}
	for f := lo; f < hi; f++ {
		// The frame's window spans input [f*Hop, f*Hop + M*P).
		c.frame(s, c.re, c.im, f*c.Hop)
		for ch := range fr {
			out[ch][f] = fr[ch]*fr[ch] + fi[ch]*fi[ch]
		}
	}
}

// frame filters and transforms the one frame whose window begins at
// re[start] and im[start], leaving the channels in s.re and s.im. The newest
// M samples of the window pair with taps[0], the oldest with taps[P-1].
func (c *Channelizer) frame(s *fftScratch, re, im []float32, start int) {
	m, p := c.M, c.P
	accRe, accIm := s.accRe[:m], s.accIm[:m]
	fr, fi := s.re[:m], s.im[:m]
	if c.flat != nil {
		polyphaseVec(accRe, accIm, c.flat, re[start:], im[start:], m, p)
	} else {
		off := start + (p-1)*m
		xr, xi := re[off:off+m], im[off:off+m]
		t := c.taps[0][:m]
		for i := range accRe {
			accRe[i] = t[i] * xr[i]
			accIm[i] = t[i] * xi[i]
		}
		for q := 1; q < p; q++ {
			off := start + (p-1-q)*m
			xr, xi := re[off:off+m], im[off:off+m]
			t := c.taps[q][:m]
			for i := range accRe {
				accRe[i] += t[i] * xr[i]
				accIm[i] += t[i] * xi[i]
			}
		}
	}
	for i, j := range c.bitrev[:m] {
		fr[j] = accRe[i]
		fi[j] = accIm[i]
	}
	if c.radix == nil {
		c.fft(fr, fi)
	} else {
		c.fftMixed(fr, fi)
	}
}

// run4 computes frames f to f+3 with the vector kernels and stores their
// channel powers through s.rows. Each frame is filtered on its own, four
// taps at a time; from there on the four frames travel side by side, one in
// each lane of every vector, so the FFT and the power step need no
// arrangement of their own and work for any stage sizes.
func (c *Channelizer) run4(s *fftScratch, f int) {
	m, p := c.M, c.P
	for l := 0; l < 4; l++ {
		start := (f + l) * c.Hop
		polyphaseVec(s.rowRe[l*m:], s.rowIm[l*m:], c.flat, c.re[start:], c.im[start:], m, p)
	}
	c.lanes(s)
	powerVec(s.vRe, s.vIm, s.rows, f, m)
}

// lanes transforms the four filtered frames in s.rowRe and s.rowIm side by
// side, leaving the channels of all four, a frame to a lane, in s.vRe and
// s.vIm.
func (c *Channelizer) lanes(s *fftScratch) {
	m := c.M
	transposeVec(s.rowRe, s.vRe, c.permOff, m)
	transposeVec(s.rowIm, s.vIm, c.permOff, m)
	for i := range c.stages {
		st := &c.stages[i]
		blocks := m / (st.prev * st.radix)
		switch {
		case st.radix == 2 && st.prev == 1:
			r2firstVec(s.vRe, s.vIm, blocks)
		case st.radix == 2:
			r2Vec(s.vRe, s.vIm, st.tw4, st.prev, blocks)
		default:
			r3Vec(s.vRe, s.vIm, st.tw4, st.prev, blocks)
		}
	}
}

// fft is an in-place radix-2 forward FFT on bit-reversed input.
func (c *Channelizer) fft(re, im []float32) {
	m := len(re)
	im = im[:m]
	// Stage 1: twiddle is 1.
	for i := 0; i+1 < m; i += 2 {
		ar, ai := re[i], im[i]
		br, bi := re[i+1], im[i+1]
		re[i], im[i] = ar+br, ai+bi
		re[i+1], im[i+1] = ar-br, ai-bi
	}
	// Stage 2: twiddles are 1 and -j.
	for i := 0; i+3 < m; i += 4 {
		ar, ai := re[i], im[i]
		br, bi := re[i+2], im[i+2]
		re[i], im[i] = ar+br, ai+bi
		re[i+2], im[i+2] = ar-br, ai-bi
		ar, ai = re[i+1], im[i+1]
		br, bi = im[i+3], -re[i+3] // (re + j*im) * -j
		re[i+1], im[i+1] = ar+br, ai+bi
		re[i+3], im[i+3] = ar-br, ai-bi
	}
	twRe, twIm := c.twRe, c.twIm
	for half := 4; half < m; half <<= 1 {
		step := m / (2 * half)
		for i := 0; i < m; i += 2 * half {
			a0r, a0i := re[i:i+half], im[i:i+half]
			a1r, a1i := re[i+half:i+2*half], im[i+half:i+2*half]
			for k := range a0r {
				wr, wi := twRe[k*step], twIm[k*step]
				br := a1r[k]*wr - a1i[k]*wi
				bi := a1r[k]*wi + a1i[k]*wr
				ar, ai := a0r[k], a0i[k]
				a0r[k], a0i[k] = ar+br, ai+bi
				a1r[k], a1i[k] = ar-br, ai-bi
			}
		}
	}
}

// fftStages returns the radices of an FFT of size m, smallest blocks first:
// the factors of 2 and then the factors of 3, so that the stages that need
// no multiplication (blocks of 2 and 4) come first and the radix-3 stages
// run over blocks whose length is a multiple of 4. It returns nil if m has
// any other prime factor.
func fftStages(m int) []int {
	if m < 1 {
		return nil
	}
	var st []int
	for ; m%2 == 0; m /= 2 {
		st = append(st, 2)
	}
	n3 := 0
	for ; m%3 == 0; m /= 3 {
		n3++
	}
	if m != 1 {
		return nil
	}
	for ; n3 > 0; n3-- {
		st = append(st, 3)
	}
	return st
}

// stage is one pass of the mixed-radix FFT: blocks of prev become blocks of
// prev*radix. w1 and w2 are the twiddles for the second and third sub-block.
type stage struct {
	radix, prev        int
	w1r, w1i, w2r, w2i []float32
	// tw4 is the same for the vector kernels: for each k, every value four
	// times over, w1's real and imaginary part and for radix 3 then w2's.
	tw4 []float32
}

func buildStages(m int, radix []int) []stage {
	var out []stage
	n := 1
	for _, f := range radix {
		st := stage{radix: f, prev: n}
		n *= f
		st.w1r, st.w1i = make([]float32, st.prev), make([]float32, st.prev)
		st.w2r, st.w2i = make([]float32, st.prev), make([]float32, st.prev)
		for k := 0; k < st.prev; k++ {
			a := -2 * math.Pi * float64(k) / float64(n)
			st.w1r[k], st.w1i[k] = float32(math.Cos(a)), float32(math.Sin(a))
			st.w2r[k], st.w2i[k] = float32(math.Cos(2*a)), float32(math.Sin(2*a))
			vals := []float32{st.w1r[k], st.w1i[k]}
			if f == 3 {
				vals = append(vals, st.w2r[k], st.w2i[k])
			}
			for _, v := range vals {
				st.tw4 = append(st.tw4, v, v, v, v)
			}
		}
		out = append(out, st)
	}
	return out
}

// digitReverse returns where input sample i has to be placed for an in-place
// decimation-in-time FFT with the given stages: the last stage splits the
// input into radix interleaved subsequences, one per sub-block, and so on
// down.
func digitReverse(i int, stages []int) int {
	if len(stages) == 0 {
		return 0
	}
	last := len(stages) - 1
	f := stages[last]
	sub := 1
	for _, r := range stages[:last] {
		sub *= r
	}
	return (i%f)*sub + digitReverse(i/f, stages[:last])
}

// fftMixed is an in-place forward FFT with radix-2 and radix-3 stages, on
// input permuted by digitReverse. It serves the channel counts that are not
// powers of two (36 = 2*2*3*3).
func (c *Channelizer) fftMixed(re, im []float32) {
	const h = 0.8660254037844386 // sin(60 degrees)
	m := len(re)
	im = im[:m]
	for si := range c.stages {
		st := &c.stages[si]
		prev := st.prev
		n := prev * st.radix
		if st.radix == 2 {
			if prev == 1 {
				// Twiddle is 1.
				for i := 0; i+1 < m; i += 2 {
					ar, ai := re[i], im[i]
					br, bi := re[i+1], im[i+1]
					re[i], im[i] = ar+br, ai+bi
					re[i+1], im[i+1] = ar-br, ai-bi
				}
				continue
			}
			w1r, w1i := st.w1r[:prev], st.w1i[:prev]
			for b := 0; b+n <= m; b += n {
				a0r, a0i := re[b:b+prev], im[b:b+prev]
				a1r, a1i := re[b+prev:b+n], im[b+prev:b+n]
				a0i, a1r, a1i = a0i[:len(a0r)], a1r[:len(a0r)], a1i[:len(a0r)]
				for k := range a0r {
					wr, wi := w1r[k], w1i[k]
					br := a1r[k]*wr - a1i[k]*wi
					bi := a1r[k]*wi + a1i[k]*wr
					ar, ai := a0r[k], a0i[k]
					a0r[k], a0i[k] = ar+br, ai+bi
					a1r[k], a1i[k] = ar-br, ai-bi
				}
			}
			continue
		}
		w1r, w1i, w2r, w2i := st.w1r[:prev], st.w1i[:prev], st.w2r[:prev], st.w2i[:prev]
		for b := 0; b+n <= m; b += n {
			a0r, a0i := re[b:b+prev], im[b:b+prev]
			a1r, a1i := re[b+prev:b+2*prev], im[b+prev:b+2*prev]
			a2r, a2i := re[b+2*prev:b+n], im[b+2*prev:b+n]
			a0i, a1r, a1i, a2r, a2i = a0i[:len(a0r)], a1r[:len(a0r)], a1i[:len(a0r)], a2r[:len(a0r)], a2i[:len(a0r)]
			for k := range a0r {
				t1r := a1r[k]*w1r[k] - a1i[k]*w1i[k]
				t1i := a1r[k]*w1i[k] + a1i[k]*w1r[k]
				t2r := a2r[k]*w2r[k] - a2i[k]*w2i[k]
				t2i := a2r[k]*w2i[k] + a2i[k]*w2r[k]
				sr, si := t1r+t2r, t1i+t2i
				// -j * sin(60) * (t1 - t2)
				nr, ni := h*(t1i-t2i), -h*(t1r-t2r)
				ar, ai := a0r[k], a0i[k]
				mr, mi := ar-0.5*sr, ai-0.5*si
				a0r[k], a0i[k] = ar+sr, ai+si
				a1r[k], a1i[k] = mr+nr, mi+ni
				a2r[k], a2i[k] = mr-nr, mi-ni
			}
		}
	}
}

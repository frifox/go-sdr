package dsp

import (
	"math"
	"testing"
)

// drive runs x (re, im) through a resampler in pieces of the given sizes,
// repeated, and returns everything that came out.
func drive(t *testing.T, in, out int, xr, xi []float32, pieces []int) (yr, yi []float32) {
	t.Helper()
	r, err := newResampler(in, out)
	if err != nil {
		t.Fatal(err)
	}
	for off, k := 0, 0; off < len(xr); k++ {
		n := pieces[k%len(pieces)]
		if n > len(xr)-off {
			n = len(xr) - off
		}
		if max := r.maxOut(n); max < 0 {
			t.Fatal("maxOut negative")
		}
		a, b := r.stage(n)
		copy(a, xr[off:off+n])
		copy(b, xi[off:off+n])
		cnt := r.pending()
		if cnt > r.maxOut(n) {
			t.Fatalf("%d outputs from %d inputs, more than maxOut's %d", cnt, n, r.maxOut(n))
		}
		or, oi := make([]float32, cnt), make([]float32, cnt)
		r.run(or, oi)
		yr, yi = append(yr, or...), append(yi, oi...)
		off += n
	}
	return yr, yi
}

// A tone must come out at the same frequency and strength, in step with the
// input: output k is the input at time k*in/out. Checked from the middle of
// the band to 94% of the input's Nyquist frequency, where the outermost
// meter channel of a 2.56 Msps capture lies.
func TestResamplerTone(t *testing.T) {
	const in, out = 2560000, 3145728
	const n = 20000
	for _, f := range []float64{-1.2e6, -0.9e6, -0.3e6, 0.01e6, 0.5e6, 1.0e6, 1.17e6, 1.2e6} {
		xr, xi := make([]float32, n), make([]float32, n)
		for i := range xr {
			ph := 2 * math.Pi * f * float64(i) / in
			xr[i], xi[i] = float32(100*math.Cos(ph)), float32(100*math.Sin(ph))
		}
		yr, yi := drive(t, in, out, xr, xi, []int{4096})
		if want := n * out / in; len(yr) < want-rsTaps*2 || len(yr) > want+1 {
			t.Fatalf("%d outputs for %d inputs, want about %d", len(yr), n, want)
		}
		var worst float64
		for k := 2 * rsTaps; k < len(yr); k++ {
			ph := 2 * math.Pi * f * float64(k) / out
			d := math.Hypot(float64(yr[k])-100*math.Cos(ph), float64(yi[k])-100*math.Sin(ph))
			worst = math.Max(worst, d)
		}
		// 0.2 dB of gain error is an error vector of 2.3% of the amplitude.
		limit := 0.4
		if math.Abs(f) > 1.1e6 {
			limit = 2.5
		}
		if worst > limit {
			t.Errorf("tone at %+.2f MHz: off by up to %.2f of 100 (limit %.1f)", f/1e6, worst, limit)
		}
	}
}

// The vector kernel against the plain loop, and one piece against many: the
// same samples either way.
func TestResamplerKernelsAndPieces(t *testing.T) {
	const in, out = 2560000, 3145728
	const n = 30000
	xr, xi := make([]float32, n), make([]float32, n)
	seed := uint32(99)
	for i := range xr {
		seed = seed*1664525 + 1013904223
		xr[i] = float32(int32(seed)>>16) / 256
		seed = seed*1664525 + 1013904223
		xi[i] = float32(int32(seed)>>16) / 256
	}
	run := func(plain bool, pieces []int) ([]float32, []float32) {
		noVector = plain
		defer func() { noVector = false }()
		return drive(t, in, out, xr, xi, pieces)
	}
	ar, ai := run(true, []int{n})
	br, bi := run(true, []int{1, 7, 4096, 3, 640, 39, 41})
	if len(ar) != len(br) {
		t.Fatalf("in one piece %d outputs, in many %d", len(ar), len(br))
	}
	for k := range ar {
		if ar[k] != br[k] || ai[k] != bi[k] {
			t.Fatalf("output %d differs between one piece and many: (%v, %v) and (%v, %v)", k, ar[k], ai[k], br[k], bi[k])
		}
	}
	if !haveVector {
		return
	}
	cr, ci := run(false, []int{5, 4096, 333})
	if len(cr) != len(ar) {
		t.Fatalf("vector kernel gave %d outputs, plain %d", len(cr), len(ar))
	}
	for k := range ar {
		if math.Abs(float64(cr[k]-ar[k])) > 1e-2 || math.Abs(float64(ci[k]-ai[k])) > 1e-2 {
			t.Fatalf("output %d: vector (%v, %v), plain (%v, %v)", k, cr[k], ci[k], ar[k], ai[k])
		}
	}
}

func TestResamplerRejects(t *testing.T) {
	if _, err := newResampler(3145728, 2560000); err == nil {
		t.Error("resampling to a lower rate was accepted")
	}
	if _, err := newResampler(2560001, 3145728); err == nil {
		t.Error("a ratio with millions of steps was accepted")
	}
	if r, err := newResampler(2560000, 3145728); err != nil || r.l != 768 || r.m != 625 {
		t.Errorf("2.56 to 3.145728 Msps: %v, want a ratio of 768 to 625", err)
	}
}

// With a resampler in front, a tone still lands in the channel its frequency
// in Hz belongs to, at full strength: 2.56 Msps in, 48 channels of 65.536 kHz.
func TestResampledToneLandsInItsChannel(t *testing.T) {
	const in, out, m, amp = 2560000, 3145728, 48, 100.0
	for _, ch := range []int{1, 5, 18, 19, m - 19, m - 18, m - 3} {
		c, err := NewChannelizer(m, 4, 2)
		if err != nil {
			t.Fatal(err)
		}
		if err := c.Resample(in, out); err != nil {
			t.Fatal(err)
		}
		hz := (c.ChannelOffset(ch) + 0.05/m) * out
		iq := tone(1<<15, hz/in, amp)
		pow := make([][]float32, m)
		for i := range pow {
			pow[i] = make([]float32, c.MaxFrames(len(iq)))
		}
		var frames int
		for off := 0; off < len(iq); off += 5000 { // uneven pieces
			end := off + 5000
			if end > len(iq) {
				end = len(iq)
			}
			rest := make([][]float32, m)
			for i := range pow {
				rest[i] = pow[i][frames:]
			}
			frames += c.Process(iq[off:end], rest)
		}
		best, bestPow := 0, 0.0
		for i := range pow {
			var s float64
			for f := 16; f < frames; f++ {
				s += float64(pow[i][f])
			}
			if s /= float64(frames - 16); s > bestPow {
				best, bestPow = i, s
			}
		}
		if best != ch {
			t.Fatalf("tone at %+.0f kHz landed in channel %d, want %d", hz/1e3, best, ch)
		}
		// Channels 19 and m-19 sit at 97% of the input's Nyquist frequency,
		// beyond the outermost meter channel, where the interpolation
		// filter has begun to roll off.
		limit := 0.5
		if ch == 19 || ch == m-19 {
			limit = 3
		}
		if db := 10 * math.Log10(bestPow/(amp*amp)); math.Abs(db) > limit {
			t.Errorf("tone at %+.0f kHz (channel %d): gain %.2f dB", hz/1e3, ch, db)
		}
	}
}

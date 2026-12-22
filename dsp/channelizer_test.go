package dsp

import (
	"math"
	"testing"
)

func tone(n int, cyclesPerSample, amp float64) []byte {
	iq := make([]byte, 2*n)
	for i := 0; i < n; i++ {
		ph := 2 * math.Pi * cyclesPerSample * float64(i)
		iq[2*i] = byte(int8(math.Round(amp * math.Cos(ph))))
		iq[2*i+1] = byte(int8(math.Round(amp * math.Sin(ph))))
	}
	return iq
}

func run(t *testing.T, m, p int, iq []byte) []float64 {
	t.Helper()
	c, err := NewChannelizer(m, p, 2)
	if err != nil {
		t.Fatal(err)
	}
	out := make([][]float32, m)
	for i := range out {
		out[i] = make([]float32, c.MaxFrames(len(iq)))
	}
	frames := c.Process(iq, out)
	avg := make([]float64, m)
	// Skip the filter's start-up transient.
	for ch := range out {
		for f := 2 * p; f < frames; f++ {
			avg[ch] += float64(out[ch][f])
		}
		avg[ch] /= float64(frames - 2*p)
	}
	return avg
}

// A tone at a channel centre must come out of that channel at its input power,
// for positive and negative frequencies alike.
func TestToneLandsInItsChannel(t *testing.T) {
	const amp = 100.0
	for _, m := range []int{64, 36} {
		toneLandsInItsChannel(t, m, amp)
	}
}

func toneLandsInItsChannel(t *testing.T, m int, amp float64) {
	for _, p := range []int{1, 2, 4, 8} {
		for _, ch := range []int{0, 1, 5, m/2 - 1, m/2 + 1, m - 1} {
			c, _ := NewChannelizer(m, p, 1)
			// Slightly off centre: a tone at exactly 0 Hz is DC, which the
			// channelizer removes on purpose.
			avg := run(t, m, p, tone(1<<15, c.ChannelOffset(ch)+0.05/float64(m), amp))
			best := 0
			for i := range avg {
				if avg[i] > avg[best] {
					best = i
				}
			}
			if best != ch {
				t.Fatalf("p=%d: tone for channel %d landed in %d", p, ch, best)
			}
			if db := 10 * math.Log10(avg[ch]/(amp*amp)); math.Abs(db) > 0.3 {
				t.Errorf("p=%d ch=%d: passband gain %.2f dB", p, ch, db)
			}
		}
	}
}

// A tone half way between two channels must still be received nearly at full
// strength by both, and channels far away must reject it.
func TestStraddleAndRejection(t *testing.T) {
	const m, amp = 64, 100.0
	for _, tc := range []struct {
		p                 int
		maxLoss, minRejDB float64
	}{
		{1, 2.0, 30}, {2, 0.6, 45}, {4, 0.3, 60}, {8, 0.3, 60},
	} {
		avg := run(t, m, tc.p, tone(1<<15, 10.5/m, amp))
		for _, ch := range []int{10, 11} {
			if loss := -10 * math.Log10(avg[ch]/(amp*amp)); loss > tc.maxLoss {
				t.Errorf("p=%d: straddle loss %.2f dB in channel %d", tc.p, loss, ch)
			}
		}
		for _, ch := range []int{6, 15, 30, 50} {
			if rej := -10 * math.Log10(avg[ch]/(amp*amp)); rej < tc.minRejDB {
				t.Errorf("p=%d: channel %d rejects only %.1f dB", tc.p, ch, rej)
			}
		}
		t.Logf("p=%d: straddle loss %.2f dB, rejection at 4.5 channels %.1f dB", tc.p,
			-10*math.Log10(avg[10]/(amp*amp)), -10*math.Log10(avg[15]/(amp*amp)))
	}
}

// A constant offset on I and Q must be removed rather than show up in channel 0.
func TestDCRemoved(t *testing.T) {
	iq := make([]byte, 1<<17)
	offI, offQ := int8(20), int8(-9)
	for i := 0; i < len(iq); i += 2 {
		iq[i], iq[i+1] = byte(offI), byte(offQ)
	}
	c, _ := NewChannelizer(64, 4, 1)
	out := make([][]float32, 64)
	for i := range out {
		out[i] = make([]float32, c.MaxFrames(len(iq)))
	}
	c.Process(iq, out) // learns the offset
	frames := c.Process(iq, out)
	for f := 16; f < frames; f++ {
		if out[0][f] > 0.01 {
			t.Fatalf("frame %d: DC power %.3f left in channel 0", f, out[0][f])
		}
	}
}

// The mixed-radix transform, behind the permutation the channelizer applies,
// must equal a plain DFT.
func TestMixedRadixFFT(t *testing.T) {
	for _, m := range []int{12, 18, 24, 36, 48, 72, 108, 144} {
		c, err := NewChannelizer(m, 2, 1)
		if err != nil {
			t.Fatalf("m=%d: %v", m, err)
		}
		if c.radix == nil {
			t.Fatalf("m=%d: expected the mixed-radix transform", m)
		}
		xr, xi := make([]float64, m), make([]float64, m)
		seed := uint32(m)
		for i := range xr {
			seed = seed*1664525 + 1013904223
			xr[i] = float64(int32(seed>>8)%2000)/1000 - 1
			seed = seed*1664525 + 1013904223
			xi[i] = float64(int32(seed>>8)%2000)/1000 - 1
		}
		re, im := make([]float32, m), make([]float32, m)
		seen := make([]bool, m)
		for i, j := range c.bitrev {
			if seen[j] {
				t.Fatalf("m=%d: permutation places two inputs at %d", m, j)
			}
			seen[j] = true
			re[j], im[j] = float32(xr[i]), float32(xi[i])
		}
		c.fftMixed(re, im)
		for k := 0; k < m; k++ {
			var wr, wi float64
			for n := 0; n < m; n++ {
				a := -2 * math.Pi * float64(k*n%m) / float64(m)
				wr += xr[n]*math.Cos(a) - xi[n]*math.Sin(a)
				wi += xr[n]*math.Sin(a) + xi[n]*math.Cos(a)
			}
			if d := math.Hypot(float64(re[k])-wr, float64(im[k])-wi); d > 1e-3 {
				t.Fatalf("m=%d bin %d: got (%.4f, %.4f), want (%.4f, %.4f)", m, k, re[k], im[k], wr, wi)
			}
		}
	}
}

func TestChannelCounts(t *testing.T) {
	for _, m := range []int{8, 16, 32, 36, 48, 64, 72, 96, 128, 4096} {
		if _, err := NewChannelizer(m, 4, 1); err != nil {
			t.Errorf("m=%d rejected: %v", m, err)
		}
	}
	for _, m := range []int{0, 4, 6, 9, 20, 27, 40, 70, 8192} {
		if _, err := NewChannelizer(m, 4, 1); err == nil {
			t.Errorf("m=%d accepted", m)
		}
	}
}

func benchProcess(b *testing.B, m int) {
	c, _ := NewChannelizer(m, 4, 1)
	iq := tone(1<<16, 0.1, 60)
	out := make([][]float32, m)
	for i := range out {
		out[i] = make([]float32, c.MaxFrames(len(iq)))
	}
	b.SetBytes(int64(len(iq)))
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		c.Process(iq, out)
	}
}

func BenchmarkProcess32(b *testing.B) { benchProcess(b, 32) }
func BenchmarkProcess36(b *testing.B) { benchProcess(b, 36) }

// The vector kernels must give the same channel powers as the plain loops,
// whatever the frame count and input length leave over for the plain code to
// finish, and however the frames are shared between workers.
func TestVectorMatchesScalar(t *testing.T) {
	if !haveVector {
		t.Skip("no vector kernels on this architecture")
	}
	for _, m := range []int{8, 32, 36, 48, 64, 128} {
		for _, p := range []int{1, 2, 4, 8} {
			for _, n := range []int{1 << 15, 1<<15 + 2*37, 2 * (m*p + 3*m/2 + 5)} {
				for _, workers := range []int{1, 3} {
					iq := make([]byte, n)
					seed := uint32(m*100 + p + n)
					for i := range iq {
						seed = seed*1664525 + 1013904223
						iq[i] = byte(seed >> 24)
					}
					get := func(off bool) [][]float32 {
						noVector = off
						defer func() { noVector = false }()
						c, err := NewChannelizer(m, p, workers)
						if err != nil {
							t.Fatal(err)
						}
						if (c.flat != nil) == off {
							t.Fatalf("m=%d: vector kernels in use = %v with noVector = %v", m, c.flat != nil, off)
						}
						out := make([][]float32, m)
						for i := range out {
							out[i] = make([]float32, 2*c.MaxFrames(len(iq)))
						}
						// Two calls, so that samples carried over are covered.
						k := c.Process(iq[:len(iq)/3&^1], out)
						rest := make([][]float32, m)
						for i := range out {
							rest[i] = out[i][k:]
						}
						k += c.Process(iq[len(iq)/3&^1:], rest)
						for i := range out {
							out[i] = out[i][:k]
						}
						return out
					}
					a, b := get(false), get(true)
					for ch := range a {
						if len(a[ch]) != len(b[ch]) {
							t.Fatalf("m=%d p=%d n=%d: %d frames against %d", m, p, n, len(a[ch]), len(b[ch]))
						}
						for f := range a[ch] {
							x, y := float64(a[ch][f]), float64(b[ch][f])
							if d := math.Abs(x - y); d > 2e-4*(math.Abs(y)+1) {
								t.Fatalf("m=%d p=%d n=%d workers=%d ch=%d frame=%d: vector %.5f, plain %.5f", m, p, n, workers, ch, f, x, y)
							}
						}
					}
				}
			}
		}
	}
}

func benchProcessScalar(b *testing.B, m int) {
	noVector = true
	defer func() { noVector = false }()
	benchProcess(b, m)
}

func BenchmarkProcess36Scalar(b *testing.B) { benchProcessScalar(b, 36) }

// ChipDiff against the definition, with and without the vector kernel: the
// two must agree to the bit, since both add in the same order.
func TestChipDiff(t *testing.T) {
	for _, spc := range []int{4, 5, 6, 10} {
		for _, n := range []int{0, 1, 3, 4, 7, 64, 129} {
			off := 2 * spc
			x := make([]float32, off+n)
			seed := uint32(spc*1000 + n)
			for i := range x {
				seed = seed*1664525 + 1013904223
				x[i] = float32(seed>>8) / 4096
			}
			run := func(plain bool) ([]float32, []float32) {
				noVector = plain
				defer func() { noVector = false }()
				f, e := make([]float32, n), make([]float32, n+2)
				ChipDiff(x, off, f, e, spc)
				return f, e[:n]
			}
			f1, e1 := run(false)
			f2, e2 := run(true)
			for i := 0; i < n; i++ {
				var first, second float32
				for j := 0; j < spc; j++ {
					second += x[off+i-j]
					first += x[off+i-spc-j]
				}
				if f1[i] != first-second || e1[i] != first+second {
					t.Fatalf("spc=%d n=%d i=%d: got f=%v e=%v, want %v %v", spc, n, i, f1[i], e1[i], first-second, first+second)
				}
				if f1[i] != f2[i] || e1[i] != e2[i] {
					t.Fatalf("spc=%d n=%d i=%d: vector (%v, %v) and plain (%v, %v) differ", spc, n, i, f1[i], e1[i], f2[i], e2[i])
				}
			}
		}
	}
}

// SliceGroups with and without the vector kernel, against slicing one value
// at a time: the same stops, the same registers.
func TestSliceGroups(t *testing.T) {
	pat := NewPatterns(0xFF, 0xA3, 0x1FF, 0x060)
	for _, n := range []int{4, 8, 10, 12} {
		const groups = 3000
		f := make([]float32, groups*n)
		seed := uint32(n)
		for i := range f {
			seed = seed*1664525 + 1013904223
			f[i] = float32(int32(seed)>>8) / 65536
			if seed>>28 == 0 {
				f[i] = 0 // zero is not above zero
			}
		}
		run := func(plain bool) (stops []int, final []uint32) {
			noVector = plain
			defer func() { noVector = false }()
			sr := make([]uint32, n)
			for at := 0; at < groups; {
				done, hit := SliceGroups(f[at*n:], sr, groups-at, pat)
				at += done
				if hit {
					stops = append(stops, at)
				} else if at != groups {
					t.Fatalf("n=%d: stopped at group %d without a match", n, at)
				}
			}
			return stops, sr
		}
		// The reference.
		var want []int
		ref := make([]uint32, n)
		for g := 0; g < groups; g++ {
			hit := false
			for j := 0; j < n; j++ {
				v := ref[j] << 1
				if f[g*n+j] > 0 {
					v |= 1
				}
				ref[j] = v
				hit = hit || v&0xFF == 0xA3 || v&0x1FF == 0x060
			}
			if hit {
				want = append(want, g+1)
			}
		}
		if len(want) < 20 {
			t.Fatalf("n=%d: only %d matches in the test data", n, len(want))
		}
		for _, plain := range []bool{false, true} {
			stops, final := run(plain)
			if len(stops) != len(want) {
				t.Fatalf("n=%d plain=%v: %d stops, want %d", n, plain, len(stops), len(want))
			}
			for i := range want {
				if stops[i] != want[i] {
					t.Fatalf("n=%d plain=%v: stop %d at group %d, want %d", n, plain, i, stops[i], want[i])
				}
			}
			for j := range ref {
				if final[j] != ref[j] {
					t.Fatalf("n=%d plain=%v: register %d is %#x, want %#x", n, plain, j, final[j], ref[j])
				}
			}
		}
	}
}

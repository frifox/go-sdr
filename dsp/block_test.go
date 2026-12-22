package dsp

import (
	"fmt"
	"math"
	"math/rand/v2"
	"os"
	"slices"
	"testing"
)

// blockSamples is what a HackRF sweep block holds.
const blockSamples = 8187

func toneIQ(n int, cyclesPerSample, amp float64) []byte {
	iq := make([]byte, 2*n)
	for i := 0; i < n; i++ {
		s, c := math.Sincos(2 * math.Pi * cyclesPerSample * float64(i))
		iq[2*i] = byte(int8(math.Round(amp * c)))
		iq[2*i+1] = byte(int8(math.Round(amp * s)))
	}
	return iq
}

func noiseIQ(rng *rand.Rand, n int, sigma float64) []byte {
	iq := make([]byte, 2*n)
	for i := range iq {
		iq[i] = byte(int8(math.Max(-128, math.Min(127, math.Round(rng.NormFloat64()*sigma)))))
	}
	return iq
}

// bothKernels runs fn with every form of the kernels there is here: the
// plain loops, and each set of vector kernels.
func bothKernels(t *testing.T, fn func(t *testing.T)) {
	for _, id := range KernelSets() {
		t.Run(id, func(t *testing.T) {
			defer UseKernels(activeKernels())
			if err := UseKernels(id); err != nil {
				t.Fatal(err)
			}
			fn(t)
		})
	}
}

// Every set of vector kernels computes what the plain loops compute: the
// filter bank, the block estimator, the demodulator's helpers and the
// resampler.
func TestEveryKernelSet(t *testing.T) {
	for _, id := range KernelSets() {
		if id == "plain" {
			continue
		}
		t.Run(id, func(t *testing.T) {
			defer UseKernels(activeKernels())
			if err := UseKernels(id); err != nil {
				t.Fatal(err)
			}
			if activeKernels() != id || Kernels() == "plain" {
				t.Fatalf("asked for %q, got %q (%s)", id, activeKernels(), Kernels())
			}
			TestVectorMatchesScalar(t)
			TestBlockPowerVectorMatchesPlain(t)
			TestChipDiff(t)
			TestSliceGroups(t)
			TestResamplerKernelsAndPieces(t)
		})
	}
}

func TestUseKernels(t *testing.T) {
	defer UseKernels(activeKernels())
	if err := UseKernels("no such thing"); err == nil {
		t.Error("an unknown form was accepted")
	}
	if err := UseKernels(" Plain "); err != nil || Kernels() != "plain" || activeKernels() != "plain" {
		t.Errorf("plain: %v, Kernels() = %q", err, Kernels())
	}
	c, _ := NewChannelizer(64, 4, 1)
	if c.flat != nil {
		t.Error("a filter bank made with the plain loops chosen has vector tables")
	}
	sets := KernelSets()
	if sets[len(sets)-1] != "plain" {
		t.Errorf("KernelSets() = %v, want plain last", sets)
	}
	for _, id := range sets[:len(sets)-1] {
		if err := UseKernels(id); err != nil || activeKernels() != id {
			t.Errorf("%s: %v, in use %q", id, err, activeKernels())
		}
		if c, _ := NewChannelizer(64, 4, 1); c.flat == nil {
			t.Errorf("%s: a filter bank made with it chosen has no vector tables", id)
		}
	}
}

// With nothing asking otherwise, the form in use is the first of the
// processor's order that this build has.
func TestDefaultKernels(t *testing.T) {
	if os.Getenv("GOSDR_KERNELS") != "" || tagKernels != "" {
		t.Skipf("the choice was made for this run: GOSDR_KERNELS=%q, build tag %q", os.Getenv("GOSDR_KERNELS"), tagKernels)
	}
	want := "plain"
	for _, id := range fastestKernels() {
		if slices.Contains(KernelSets(), id) {
			want = id
			break
		}
	}
	if got := activeKernels(); got != want {
		t.Errorf("%q in use, want %q (this build has %v, the processor's order is %v)", got, want, KernelSets(), fastestKernels())
	}
}

// A carrier on a channel's centre reads its own power in that channel and
// next to nothing far from it, whatever the frame spacing.
func TestBlockPowerLevel(t *testing.T) {
	bothKernels(t, func(t *testing.T) {
		for _, m := range []int{32, 96, 512, 1024, 2048} {
			p := 4
			if m*p > blockSamples {
				p = 3
			}
			c, err := NewChannelizer(m, p, 1)
			if err != nil {
				t.Fatal(err)
			}
			out := make([]float32, m)
			for _, hop := range []int{m / 2, m, 3 * m} {
				for _, ch := range []int{1, m / 4, m - 3} {
					off := c.ChannelOffset(ch)
					frames := c.BlockPower(toneIQ(blockSamples, off, 100), hop, out)
					if frames < 1 {
						t.Fatalf("m=%d hop=%d: no frames", m, hop)
					}
					if db := 10 * math.Log10(float64(out[ch])/(100*100)); math.Abs(db) > 0.3 {
						t.Errorf("m=%d hop=%d channel %d: %.2f dB from the carrier's power (%d frames)", m, hop, ch, db, frames)
					}
					far := (ch + m/2) % m
					if db := 10 * math.Log10(float64(out[far])/(100*100)+1e-30); db > -60 {
						t.Errorf("m=%d hop=%d: %.1f dB of the carrier half the band away", m, hop, db)
					}
				}
			}
		}
	})
}

// BlockPower and Process agree on a steady signal: Process's frames, once
// its filter has filled, average to what BlockPower gives.
func TestBlockPowerMatchesProcess(t *testing.T) {
	bothKernels(t, func(t *testing.T) {
		// A capture that Process's spacing divides into 56 whole windows, so
		// that both compute the very same frames.
		const m, p = 256, 4
		rng := rand.New(rand.NewPCG(5, 6))
		iq := noiseIQ(rng, m*p+55*m/2, 20)
		c, _ := NewChannelizer(m, p, 1)
		rows := make([][]float32, m)
		for i := range rows {
			rows[i] = make([]float32, c.MaxFrames(len(iq)))
		}
		frames := c.Process(iq, rows)
		skip := 2*p - 1
		want := make([]float64, m)
		for ch := range want {
			for _, v := range rows[ch][skip:frames] {
				want[ch] += float64(v)
			}
			want[ch] /= float64(frames - skip)
		}
		b, _ := NewChannelizer(m, p, 1)
		got := make([]float32, m)
		n := b.BlockPower(iq, m/2, got)
		if n != frames-skip || n != 56 {
			t.Errorf("%d frames, Process has %d", n, frames-skip)
		}
		for ch := range got {
			if r := float64(got[ch]) / want[ch]; r < 0.999 || r > 1.001 {
				t.Errorf("channel %d: BlockPower %.2f, Process %.2f", ch, got[ch], want[ch])
			}
		}
	})
}

// The vector kernels and the plain loops compute the same thing.
func TestBlockPowerVectorMatchesPlain(t *testing.T) {
	if !haveVector {
		t.Skip("no vector kernels on this processor")
	}
	rng := rand.New(rand.NewPCG(7, 8))
	for _, m := range []int{32, 36, 96, 512, 768, 1024} {
		// Eight windows a channel apart: a count the vector kernels, which
		// take frames in fours, do not have to round up.
		iq := noiseIQ(rng, 4*m+7*m, 30)
		v, _ := NewChannelizer(m, 4, 1)
		was := UseVector(false)
		pl, _ := NewChannelizer(m, 4, 1)
		UseVector(was)
		a, b := make([]float32, m), make([]float32, m)
		if v.BlockPower(iq, m, a) != 8 || pl.BlockPower(iq, m, b) != 8 {
			t.Fatalf("m=%d: not 8 frames each", m)
		}
		for ch := range a {
			if d := math.Abs(float64(a[ch]-b[ch])) / float64(b[ch]); d > 2e-3 {
				t.Errorf("m=%d channel %d: vector %g, plain %g", m, ch, a[ch], b[ch])
				break
			}
		}
	}
}

func TestBlockPowerBounds(t *testing.T) {
	c, _ := NewChannelizer(64, 4, 1)
	out := make([]float32, 64)
	if n := c.BlockPower(make([]byte, 2*255), 32, out); n != 0 {
		t.Errorf("a capture shorter than one window gave %d frames", n)
	}
	if n := c.BlockPower(make([]byte, 2*256), 32, out); n < 1 {
		t.Error("a capture of exactly one window gave no frame")
	}
	if n := c.BlockPower(make([]byte, 2*256), 0, out); n != 0 {
		t.Error("a spacing of zero was accepted")
	}
	// Process works again after a Reset.
	c.Reset()
	rows := make([][]float32, 64)
	for i := range rows {
		rows[i] = make([]float32, c.MaxFrames(2*1024))
	}
	if n := c.Process(make([]byte, 2*1024), rows); n != 1024/32 {
		t.Errorf("Process after BlockPower and Reset: %d frames", n)
	}
}

// How much smoother closer frames make a block's estimate of noise: the
// spread, over many blocks, of one channel's level.
func TestBlockPowerSmoothing(t *testing.T) {
	if testing.Short() {
		t.Skip()
	}
	rng := rand.New(rand.NewPCG(9, 10))
	for _, m := range []int{128, 512, 1024} {
		c, _ := NewChannelizer(m, 4, 1)
		out := make([]float32, m)
		line := fmt.Sprintf("%4d channels:", m)
		for _, hop := range []int{m / 2, m, 2 * m, 4 * m} {
			var sum, sum2 float64
			frames, n := 0, 0
			for b := 0; b < 150; b++ {
				frames = c.BlockPower(noiseIQ(rng, blockSamples, 20), hop, out)
				for ch := 4; ch < m; ch += m / 8 {
					db := 10 * math.Log10(float64(out[ch]))
					sum += db
					sum2 += db * db
					n++
				}
			}
			mean := sum / float64(n)
			line += fmt.Sprintf("  hop %4d: %2d frames, spread %.2f dB;", hop, frames, math.Sqrt(sum2/float64(n)-mean*mean))
		}
		t.Log(line)
	}
}

func BenchmarkBlockPower(b *testing.B) {
	rng := rand.New(rand.NewPCG(1, 2))
	iq := noiseIQ(rng, blockSamples, 20)
	for _, m := range []int{128, 512, 1024, 2048} {
		p := 4
		if m*p > blockSamples {
			p = 3
		}
		c, _ := NewChannelizer(m, p, 1)
		out := make([]float32, m)
		for _, hop := range []int{m / 2, m} {
			b.Run(fmt.Sprintf("%dch/hop%d", m, hop), func(b *testing.B) {
				b.SetBytes(int64(len(iq)))
				for b.Loop() {
					c.BlockPower(iq, hop, out)
				}
			})
		}
		// The way without BlockPower: a fresh Process for every block.
		rows := make([][]float32, m)
		for i := range rows {
			rows[i] = make([]float32, c.MaxFrames(len(iq)))
		}
		b.Run(fmt.Sprintf("%dch/process", m), func(b *testing.B) {
			b.SetBytes(int64(len(iq)))
			for b.Loop() {
				c.Reset()
				c.Process(iq, rows)
			}
		})
	}
}

// After Resample a capture taken at one rate is measured in the channels of
// another: a carrier is in the channel of its frequency at its own level,
// and noise is as strong in every channel inside the capture's rate as it
// would be without resampling.
func TestBlockPowerResampled(t *testing.T) {
	for _, c := range []struct{ in, out, m int }{
		{2_400_000, 2_500_000, 64},
		{2_560_000, 2_812_500, 72},
		{2_880_000, 3_750_000, 96},
		{3_200_000, 3_750_000, 96},
		{2_560_000, 2_812_500, 18}, // not a multiple of four: the plain loops
	} {
		bothKernels(t, func(t *testing.T) {
			ch, err := NewChannelizer(c.m, 4, 1)
			if err != nil {
				t.Fatal(err)
			}
			if err := ch.Resample(c.in, c.out); err != nil {
				t.Fatal(err)
			}
			bin := float64(c.out) / float64(c.m)
			const n = 8192
			out := make([]float32, c.m)
			// Carriers on channels across the eight tenths of the capture's
			// rate that a radio's filters leave whole.
			most := int(0.4 * float64(c.in) / bin)
			for _, k := range []int{1, 2, most / 2, most, -most} { // not on the tuning: that is taken for the receiver's offset
				hz := float64(k) * bin
				iq := make([]byte, 2*n)
				for i := 0; i < n; i++ {
					ph := 2 * math.Pi * hz * float64(i) / float64(c.in)
					iq[2*i] = byte(int8(math.Round(64 * math.Cos(ph))))
					iq[2*i+1] = byte(int8(math.Round(64 * math.Sin(ph))))
				}
				ch.Reset()
				if ch.BlockPower(iq, c.m, out) == 0 {
					t.Fatalf("%d to %d samples/s: no frames from %d samples", c.in, c.out, n)
				}
				best := 0
				for i, v := range out {
					if v > out[best] {
						best = i
					}
				}
				want := (k + c.m) % c.m
				if db := 10 * math.Log10(float64(out[best])/(64*64)); best != want || math.Abs(db) > 0.5 {
					t.Errorf("%d to %d samples/s, %d channels: a carrier %d channels from the tuning is in channel %d at %+.2f dB, want channel %d at 0",
						c.in, c.out, c.m, k, best, db, want)
				}
			}
			// Noise, against what the same filter bank makes of noise that
			// comes at its own rate: as strong in every sample, that is
			// spread over out/in as much spectrum.
			plain, _ := NewChannelizer(c.m, 4, 1)
			rng := rand.New(rand.NewPCG(3, 4))
			acc, ref := make([]float64, c.m), 0.0
			const rounds = 60
			for r := 0; r < rounds; r++ {
				ch.BlockPower(noiseIQ(rng, n, 20), c.m, out)
				for i, v := range out {
					acc[i] += float64(v)
				}
				plain.BlockPower(noiseIQ(rng, n, 20), c.m, out)
				for _, v := range out {
					ref += float64(v) / float64(c.m)
				}
			}
			want := ref * float64(c.out) / float64(c.in)
			for k := -most; k <= most; k++ {
				if db := 10 * math.Log10(acc[(k+c.m)%c.m]/want); math.Abs(db) > 0.8 {
					t.Errorf("%d to %d samples/s, %d channels: noise in the channel %d from the tuning is %+.2f dB from what it should be", c.in, c.out, c.m, k, db)
				}
			}
		})
	}
}

// Says which kernels a test run has and which it uses by default.
func TestKernelsReported(t *testing.T) {
	t.Logf("kernels: %s in use; this build has %v for this processor", Kernels(), KernelSets())
}

// One HackRF sweep block with each form of the kernels there is here.
func BenchmarkKernelSets(b *testing.B) {
	rng := rand.New(rand.NewPCG(1, 2))
	iq := noiseIQ(rng, blockSamples, 20)
	for _, id := range KernelSets() {
		b.Run(id, func(b *testing.B) {
			defer UseKernels(activeKernels())
			if err := UseKernels(id); err != nil {
				b.Fatal(err)
			}
			c, _ := NewChannelizer(512, 4, 1)
			out := make([]float32, 512)
			b.SetBytes(int64(len(iq)))
			for b.Loop() {
				c.BlockPower(iq, 512, out)
			}
		})
	}
}

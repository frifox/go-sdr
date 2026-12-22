package hackrf

import (
	"context"
	"errors"
	"fmt"
	"math"
	"os"
	"runtime"
	"strconv"
	"sync"
	"testing"
	"time"

	"github.com/frifox/go-sdr/usb"
)

// These tests need a HackRF on USB. Run them with:
//
//	ERTD_HARDWARE=1 go test -v -run Hardware ./internal/hackrf/
func hardware(t *testing.T) *Device {
	t.Helper()
	if os.Getenv("ERTD_HARDWARE") == "" {
		t.Skip("set ERTD_HARDWARE=1 to run against a real HackRF")
	}
	// ERTD_SERIAL picks one of several units by the tail of its serial number.
	d, err := Open(os.Getenv("ERTD_SERIAL"))
	if err != nil {
		t.Fatalf("open: %v", err)
	}
	t.Cleanup(func() { d.Close() })
	return d
}

// seconds reads ERTD_SECONDS, how long a sweep test listens, or returns the
// default.
func seconds(def int) time.Duration {
	if v, err := strconv.Atoi(os.Getenv("ERTD_SECONDS")); err == nil && v > 0 {
		def = v
	}
	return time.Duration(def) * time.Second
}

var testConfig = Config{FreqHz: 915e6, SampleRate: 10485760, LNAGain: 16, VGAGain: 20}

// The stream must deliver the configured rate with full-size transfers.
func TestHardwareStreamRate(t *testing.T) {
	d := hardware(t)
	if err := d.Configure(testConfig); err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), 3*time.Second)
	defer cancel()
	var bytes, short int
	start := time.Now()
	err := d.Receive(ctx, 2*time.Second, func(b []byte) {
		bytes += len(b)
		if len(b) != TransferSize {
			short++
		}
	})
	if !errors.Is(err, context.DeadlineExceeded) {
		t.Fatalf("receive ended early: %v", err)
	}
	rate := float64(bytes) / 2 / time.Since(start).Seconds()
	t.Logf("%.3f Msps, %d short transfers", rate/1e6, short)
	if rate < 0.98*float64(testConfig.SampleRate) || rate > 1.02*float64(testConfig.SampleRate) {
		t.Errorf("rate %.0f, want about %d", rate, testConfig.SampleRate)
	}
	if short != 0 {
		t.Errorf("%d short transfers", short)
	}
}

// A stream that silently stops must be reported as a stall, and the device
// must be usable again afterwards without reopening it.
func TestHardwareStallDetected(t *testing.T) {
	d := hardware(t)
	if err := d.Configure(testConfig); err != nil {
		t.Fatal(err)
	}
	const stall = 700 * time.Millisecond
	var stopped time.Time
	go func() {
		time.Sleep(time.Second)
		stopped = time.Now()
		// Turn the receiver off behind the stream's back.
		d.out(reqSetTransceiverMode, modeOff, 0, nil)
	}()
	ctx, cancel := context.WithTimeout(context.Background(), 10*time.Second)
	defer cancel()
	err := d.Receive(ctx, stall, func([]byte) {})
	if !errors.Is(err, usb.ErrStall) {
		t.Fatalf("got %v, want a stall", err)
	}
	took := time.Since(stopped)
	t.Logf("stall reported %v after the samples stopped", took.Round(time.Millisecond))
	if took > stall+time.Second {
		t.Errorf("stall detection took %v", took)
	}

	if err := d.Configure(testConfig); err != nil {
		t.Fatalf("reconfigure after stall: %v", err)
	}
	ctx2, cancel2 := context.WithTimeout(context.Background(), time.Second)
	defer cancel2()
	n := 0
	d.Receive(ctx2, stall, func(b []byte) { n += len(b) })
	if n < TransferSize*20 {
		t.Errorf("after the stall only %d bytes arrived in 1s", n)
	}
}

// A second open while the device is in use must fail cleanly as busy.
func TestHardwareBusy(t *testing.T) {
	d := hardware(t)
	_ = d
	if _, err := Open(""); !errors.Is(err, usb.ErrBusy) {
		t.Fatalf("second open: got %v, want busy", err)
	}
}

// TestHardwareControlAborts counts how often the host returns a harmless
// control request as aborted. ERTD_REQUESTS sets how many are sent;
// ERTD_LOAD=1 adds goroutines that keep the Go scheduler and collector busy.
func TestHardwareControlAborts(t *testing.T) {
	d := hardware(t)
	n := 4000
	if v, err := strconv.Atoi(os.Getenv("ERTD_REQUESTS")); err == nil && v > 0 {
		n = v
	}
	stop := make(chan struct{})
	defer close(stop)
	if os.Getenv("ERTD_LOAD") != "" {
		for i := 0; i < 4; i++ {
			go func() {
				var keep [][]byte
				for {
					select {
					case <-stop:
						return
					default:
					}
					keep = append(keep, make([]byte, 64<<10))
					if len(keep) > 64 {
						keep = nil
					}
				}
			}()
		}
	}
	if os.Getenv("ERTD_PIN") != "" {
		// Every request from one OS thread.
		runtime.LockOSThread()
		defer runtime.UnlockOSThread()
	}
	before := usb.ControlAborts.Load()
	failed := 0
	start := time.Now()
	var id [1]byte
	for i := 0; i < n; i++ {
		if _, err := d.usb.Control(reqIn, reqBoardIDRead, 0, 0, id[:], ctrlTimeout); err != nil {
			failed++
		}
	}
	t.Logf("%d requests in %v: %d returned as aborted, %d failed",
		n, time.Since(start).Round(time.Millisecond), usb.ControlAborts.Load()-before, failed)
}

// TestHardwareSweep runs the standard sweep for two seconds and checks the
// blocks against what Tunings predicts. ERTD_SWEEP=470-608 picks the range in
// MHz (default 2400-2500).
func TestHardwareSweep(t *testing.T) {
	d := hardware(t)
	start, stop := sweepRange(t, 2400, 2500)
	t.Logf("%s, firmware %s, USB API %x.%02x", d.BoardName(), d.Version, d.API>>8, d.API&0xff)
	if err := d.Configure(Config{FreqHz: uint64(start) * 1e6, SampleRate: SweepRate, BasebandFilterHz: SweepFilterHz, LNAGain: 16, VGAGain: 20}); err != nil {
		t.Fatal(err)
	}
	s := StandardSweep(uint16(start), uint16(stop))
	tunings := s.Tunings()
	index := map[uint64]int{}
	for i, f := range tunings {
		index[f] = i
	}
	seen := make([]int, len(tunings))
	level := make([]float64, len(tunings))
	var blocks, strays, outOfOrder int
	last := -1

	ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
	defer cancel()
	began := time.Now()
	err := d.Sweep(ctx, time.Second, s, func(b SweepBlock) {
		i, ok := index[b.FreqHz]
		if !ok {
			strays++
			return
		}
		if last >= 0 && i != (last+1)%len(tunings) {
			outOfOrder++
		}
		last = i
		blocks++
		seen[i]++
		var sum float64
		for _, v := range b.IQ {
			sum += float64(int8(v)) * float64(int8(v))
		}
		level[i] = 10 * math.Log10(sum/float64(len(b.IQ))/(127*127)+1e-12)
	})
	secs := time.Since(began).Seconds()
	if ctx.Err() == nil {
		t.Fatalf("sweep ended early: %v", err)
	}
	perSec := float64(blocks) / secs
	t.Logf("%d blocks in %.1f s: %.0f tunings/s, %.1f passes/s over %d-%d MHz, %.2f GHz/s",
		blocks, secs, perSec, perSec/float64(len(tunings)), s.Ranges[0].StartMHz, s.Ranges[0].StopMHz, perSec*10e6/1e9)
	for i, f := range tunings {
		t.Logf("  %7.1f MHz  %5d blocks  %6.1f dBFS", float64(f)/1e6, seen[i], level[i])
		if seen[i] == 0 {
			t.Errorf("no block at %.1f MHz", float64(f)/1e6)
		}
	}
	if strays > 0 {
		t.Errorf("%d blocks at frequencies Tunings does not list", strays)
	}
	// A burst lost on the way shows as a jump; the firmware itself never
	// leaves the order.
	if outOfOrder > blocks/100 {
		t.Errorf("%d of %d blocks out of order", outOfOrder, blocks)
	}
}

// sweepRange reads ERTD_SWEEP (a range in MHz, "470-608"), or returns the
// default.
func sweepRange(t *testing.T, start, stop int) (int, int) {
	if v := os.Getenv("ERTD_SWEEP"); v != "" {
		if _, err := fmt.Sscanf(v, "%d-%d", &start, &stop); err != nil {
			t.Fatalf("ERTD_SWEEP=%q: want something like 470-608", v)
		}
	}
	return start, stop
}

// spectrum accumulates the power in every whole MHz of a standard sweep, the
// way the hackrf_sweep tool works it out at its default width of 1 MHz: a
// 20-point transform under a Hann window, of which the bins that fall in the
// block's two clean slices are kept. Unlike the tool it averages over the
// whole block and not just the last 20 samples.
type spectrum struct {
	power map[int]float64 // linear, by MHz (the bin's lower edge)
	count map[int]int
	win   [20]float64
	// rot[k][n] is exp(-2*pi*i*k*n/20) for the ten bins kept.
	rot [10][20]complex128
}

// keptBins are the transform's bins inside the two clean slices, in order
// of frequency: 3 to 7 MHz below the tuning, then 3 to 7 MHz above.
var keptBins = [10]int{13, 14, 15, 16, 17, 3, 4, 5, 6, 7}

func newSpectrum() *spectrum {
	s := &spectrum{power: map[int]float64{}, count: map[int]int{}}
	for n := range s.win {
		s.win[n] = 0.5 * (1 - math.Cos(2*math.Pi*float64(n)/19))
		for i, k := range keptBins {
			a := -2 * math.Pi * float64(k*n) / 20
			s.rot[i][n] = complex(math.Cos(a), math.Sin(a))
		}
	}
	return s
}

func (s *spectrum) add(b SweepBlock) {
	var pw [10]float64
	segs := 0
	for off := 0; off+40 <= len(b.IQ); off += 40 {
		var x [20]complex128
		for n := range x {
			x[n] = complex(float64(int8(b.IQ[off+2*n]))*s.win[n]/128, float64(int8(b.IQ[off+2*n+1]))*s.win[n]/128)
		}
		for i := range keptBins {
			var acc complex128
			for n := range x {
				acc += x[n] * s.rot[i][n]
			}
			acc /= 20
			pw[i] += real(acc)*real(acc) + imag(acc)*imag(acc)
		}
		segs++
	}
	base := int(b.FreqHz / 1e6)
	for i := range pw {
		mhz := base + i // the first slice: FreqHz to +5 MHz
		if i >= 5 {
			mhz = base + 10 + i - 5 // the second: +10 to +15 MHz
		}
		s.power[mhz] += pw[i] / float64(segs)
		s.count[mhz]++
	}
}

// TestHardwareSweepSpectrum sweeps for three seconds and prints the average
// power in every MHz, to set beside what the hackrf_sweep tool prints for
// the same range and gains (-l 16 -g 20). ERTD_SWEEP picks the range; the
// default, 80-120 MHz, has the FM broadcast band in it.
func TestHardwareSweepSpectrum(t *testing.T) {
	d := hardware(t)
	start, stop := sweepRange(t, 80, 120)
	if err := d.Configure(Config{FreqHz: uint64(start) * 1e6, SampleRate: SweepRate, BasebandFilterHz: SweepFilterHz, LNAGain: 16, VGAGain: 20}); err != nil {
		t.Fatal(err)
	}
	s := StandardSweep(uint16(start), uint16(stop))
	sp := newSpectrum()
	ctx, cancel := context.WithTimeout(context.Background(), 3*time.Second)
	defer cancel()
	err := d.Sweep(ctx, time.Second, s, sp.add)
	if ctx.Err() == nil {
		t.Fatalf("sweep ended early: %v", err)
	}
	for mhz := int(s.Ranges[0].StartMHz); mhz < int(s.Ranges[0].StopMHz); mhz++ {
		if sp.count[mhz] == 0 {
			t.Errorf("nothing at %d MHz", mhz)
			continue
		}
		t.Logf("SPECTRUM %d %.2f", mhz, 10*math.Log10(sp.power[mhz]/float64(sp.count[mhz])+1e-15))
	}
}

// TestHardwareSweepTogether sweeps every free HackRF at once for three
// seconds (or ERTD_SECONDS), each over the same range, and reports what each
// managed. A PortaPack showing its own UI is switched to HackRF mode first.
func TestHardwareSweepTogether(t *testing.T) {
	hardware(t).Close()
	if switched, err := SwitchPortaPack(); err != nil {
		t.Logf("PortaPack: %v", err)
	} else if switched {
		t.Log("switched a PortaPack to HackRF mode; waiting for it to come back as a HackRF")
		before, _ := List()
		for i := 0; i < 50; i++ {
			time.Sleep(200 * time.Millisecond)
			if now, _ := List(); len(now) > len(before) {
				break
			}
		}
		time.Sleep(500 * time.Millisecond)
	}
	start, stop := sweepRange(t, 2400, 2500)
	var devs []*Device
	for {
		d, err := Open("")
		if err != nil {
			break
		}
		t.Cleanup(func() { d.Close() })
		devs = append(devs, d)
	}
	t.Logf("%d HackRF(s)", len(devs))
	s := StandardSweep(uint16(start), uint16(stop))
	want := len(s.Tunings())
	type result struct {
		blocks, strays, jumps int
		seen                  map[uint64]int
		err                   error
		secs                  float64
	}
	res := make([]result, len(devs))
	var wg sync.WaitGroup
	for i, d := range devs {
		if err := d.Configure(Config{FreqHz: uint64(start) * 1e6, SampleRate: SweepRate, BasebandFilterHz: SweepFilterHz, LNAGain: 16, VGAGain: 20}); err != nil {
			t.Fatalf("%s: %v", d.Serial, err)
		}
		index := map[uint64]int{}
		for n, f := range s.Tunings() {
			index[f] = n
		}
		res[i].seen = map[uint64]int{}
		wg.Add(1)
		go func() {
			defer wg.Done()
			ctx, cancel := context.WithTimeout(context.Background(), seconds(3))
			defer cancel()
			began := time.Now()
			last := -1
			err := d.Sweep(ctx, time.Second, s, func(b SweepBlock) {
				n, ok := index[b.FreqHz]
				if !ok {
					res[i].strays++
					return
				}
				// A jump in the order is a transfer lost on the way.
				if last >= 0 && n != (last+1)%want {
					res[i].jumps++
				}
				last = n
				res[i].blocks++
				res[i].seen[b.FreqHz]++
			})
			res[i].secs = time.Since(began).Seconds()
			if ctx.Err() == nil {
				res[i].err = err
			}
		}()
	}
	wg.Wait()
	for i, d := range devs {
		r := res[i]
		if r.err != nil {
			t.Errorf("%s: sweep ended early: %v", d.Serial, r.err)
			continue
		}
		perSec := float64(r.blocks) / r.secs
		t.Logf("%s %s (firmware %s): %d blocks in %.1f s, %.0f tunings/s, %.2f GHz/s, %.2f s a pass, %d of %d frequencies seen, %d stray blocks, %d jumps in the order",
			d.BoardName(), d.Serial[len(d.Serial)-8:], d.Version, r.blocks, r.secs, perSec, perSec*10e6/1e9, float64(want)/perSec, len(r.seen), want, r.strays, r.jumps)
		if len(r.seen) != want || r.strays != 0 || r.jumps != 0 {
			t.Errorf("%s: incomplete, stray or lost blocks", d.Serial)
		}
	}
}

// TestHardwareExtended puts a HackRF Pro in extended precision, checks that
// what it streams has the rate and the form this driver assumes (four bytes
// a sample, 12 bits used in each 16), and puts it back. ERTD_SERIAL picks
// the Pro among several HackRFs.
func TestHardwareExtended(t *testing.T) {
	d := hardware(t)
	if !d.IsPro() {
		t.Skipf("this is a %s; extended precision is a HackRF Pro's", d.BoardName())
	}
	t.Logf("%s, firmware %s, USB API %x.%02x", d.BoardName(), d.Version, d.API>>8, d.API&0xff)
	for _, rate := range []uint32{2_000_000, 1_000_000} {
		if err := d.Configure(Config{FreqHz: 100e6, SampleRate: rate, LNAGain: 16, VGAGain: 20, Extended: true}); err != nil {
			t.Fatal(err)
		}
		var regs [4]uint8
		for r := uint8(1); r <= 3; r++ {
			regs[r], _ = d.FPGARegister(r)
		}
		var bytes, beyond int
		var sum float64
		ctx, cancel := context.WithTimeout(context.Background(), 3*time.Second)
		began := time.Now()
		err := d.Receive(ctx, 2*time.Second, func(b []byte) {
			bytes += len(b)
			for i := 0; i+1 < len(b); i += 2 {
				v := int16(uint16(b[i]) | uint16(b[i+1])<<8)
				if v > ExtendedFullScale || v < -ExtendedFullScale-1 {
					beyond++
				}
				sum += float64(v) * float64(v)
			}
		})
		secs := time.Since(began).Seconds()
		cancel()
		if bytes == 0 {
			t.Fatalf("%d sps: nothing received: %v", rate, err)
		}
		got := float64(bytes) / 4 / secs
		t.Logf("%.2f Msps asked: %.3f Msps of four-byte samples, reduced by %d, registers %v, level %.1f dBFS, %d values beyond 12 bits",
			float64(rate)/1e6, got/1e6, 1<<(regs[2]&7), regs[1:], 10*math.Log10(sum/float64(bytes/2)/(2048*2048)+1e-12), beyond)
		if got < float64(rate)*0.97 || got > float64(rate)*1.03 {
			t.Errorf("%d sps asked, %.0f received: the samples are not four bytes each, or the reduction is not what was set", rate, got)
		}
		if beyond > 0 {
			t.Errorf("%d of %d values do not fit 12 bits: the samples are not laid out as assumed", beyond, bytes/2)
		}
	}
	// And back to 8 bits.
	if err := d.Configure(testConfig); err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
	defer cancel()
	var bytes int
	began := time.Now()
	d.Receive(ctx, time.Second, func(b []byte) { bytes += len(b) })
	if got := float64(bytes) / 2 / time.Since(began).Seconds(); got < float64(testConfig.SampleRate)*0.97 || got > float64(testConfig.SampleRate)*1.03 {
		t.Errorf("back in the standard gateware: %.0f samples/s, want %d", got, testConfig.SampleRate)
	}
}

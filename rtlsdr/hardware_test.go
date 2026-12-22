package rtlsdr

import (
	"context"
	"fmt"
	"math"
	"os"
	"strconv"
	"strings"
	"testing"
	"time"

	"github.com/frifox/go-sdr/usb"
)

// These tests need an RTL-SDR on USB: ERTD_HARDWARE=1 go test ./internal/rtlsdr

func needHardware(t *testing.T) {
	if os.Getenv("ERTD_HARDWARE") == "" {
		t.Skip("set ERTD_HARDWARE=1 to run against an attached RTL-SDR")
	}
}

// dumpRegisters reads back the demodulator state without changing it, so
// that the state left by this driver can be compared with the state left by
// another one.
func dumpRegisters(t *testing.T) string {
	info, err := usb.Find(vendorID, productIDs, "", "")
	if err != nil {
		t.Fatal(err)
	}
	u, err := usb.Open(info)
	if err != nil {
		t.Fatal(err)
	}
	defer u.Close()
	d := &Device{usb: u}
	var b strings.Builder

	// The tuner is left alone: its configuration registers cannot be read
	// back, and a visit to it that ends in a read can lock the chip up.
	demod := map[uint8][]uint16{
		0: {0x06, 0x08, 0x0d, 0x19, 0x61},
		1: {0x04, 0x11, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x3e, 0x3f, 0x93, 0x94, 0x9f, 0xa0, 0xa1, 0xa2, 0xb1},
	}
	for a := uint16(0x1c); a < 0x30; a++ {
		demod[1] = append(demod[1], a)
	}
	for _, page := range []uint8{0, 1} {
		for _, addr := range demod[page] {
			v, err := d.demodRead(page, addr)
			if err != nil {
				t.Fatalf("demod %d/%02x: %v", page, addr, err)
			}
			fmt.Fprintf(&b, "demod %d/%02x = %02x\n", page, addr, v)
		}
	}
	for name, addr := range map[string]uint16{"demod_ctl": sysDemodCtl, "demod_ctl1": sysDemodCtl1, "gpo": sysGPO, "gpoe": sysGPOE, "gpd": sysGPD} {
		v, err := d.readReg(blockSys, addr)
		if err != nil {
			t.Fatalf("sys %s: %v", name, err)
		}
		fmt.Fprintf(&b, "sys %s = %02x\n", name, v)
	}
	return b.String()
}

// TestHardwareDump prints the device's current register state.
func TestHardwareDump(t *testing.T) {
	needHardware(t)
	out := dumpRegisters(t)
	if path := os.Getenv("ERTD_DUMP"); path != "" {
		if err := os.WriteFile(path, []byte(out), 0o644); err != nil {
			t.Fatal(err)
		}
	}
	t.Log("\n" + out)
}

// TestHardwareStream configures the device the way the daemon does, checks
// the sample rate, and leaves it configured (no standby) for TestHardwareDump.
func TestHardwareStream(t *testing.T) {
	needHardware(t)
	d, err := Open("")
	if err != nil {
		t.Fatal(err)
	}
	t.Logf("tuner: %s", d.TunerName())
	gain := Gain{TenthDB: 402}
	if os.Getenv("ERTD_GAIN") == "auto" {
		gain = Gain{Auto: true}
	}
	// ERTD_RATE asks for another sample rate and ERTD_SECONDS for a longer
	// run: the rate is taken from the first transfer to the last, so over
	// ten seconds or more it shows samples lost at a rate the host or the
	// dongle cannot keep up with.
	want, secs := 2097152, 3
	if v, err := strconv.Atoi(os.Getenv("ERTD_RATE")); err == nil && v > 0 {
		want = v
	}
	if v, err := strconv.Atoi(os.Getenv("ERTD_SECONDS")); err == nil && v > 0 {
		secs = v
	}
	if err := d.Configure(Config{FreqHz: 912600000, SampleRate: uint32(want), Gain: gain}); err != nil {
		d.usb.Close()
		t.Fatal(err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), time.Duration(secs)*time.Second)
	defer cancel()
	var n int
	var first, last time.Time
	err = d.Receive(ctx, time.Second, func(b []byte) {
		last = time.Now()
		if first.IsZero() {
			first = last
			return // what came before the clock started
		}
		n += len(b)
	})
	d.usb.Close() // not d.Close: keep the registers as configured
	if ctx.Err() == nil {
		t.Fatalf("stream ended early: %v", err)
	}
	if n == 0 {
		t.Fatal("nothing received")
	}
	rate := float64(n) / 2 / last.Sub(first).Seconds()
	t.Logf("%.0f samples/s over %.1f s: %+.3f%% of the %d asked for", rate, last.Sub(first).Seconds(), 100*(rate/float64(want)-1), want)
	if rate < float64(want)*0.97 || rate > float64(want)*1.03 {
		t.Errorf("sample rate %.0f, want %d", rate, want)
	}
}

// TestHardwareReopen opens, configures and closes the device repeatedly, the
// way the daemon's supervisor does after a fault.
func TestHardwareReopen(t *testing.T) {
	needHardware(t)
	failed := 0
	for i := 0; i < 12; i++ {
		d, err := Open("")
		if err == nil {
			err = d.Configure(Config{FreqHz: 912600000, SampleRate: 2097152, Gain: Gain{Auto: true}})
			d.Close()
		}
		if err != nil {
			failed++
			t.Logf("attempt %d: %v", i, err)
			time.Sleep(2 * time.Second)
			continue
		}
		time.Sleep(300 * time.Millisecond)
	}
	t.Logf("control requests the host aborted: %d", usb.ControlAborts.Load())
	if failed > 0 {
		t.Errorf("%d of 12 open/configure cycles failed", failed)
	}
}

// TestHardwareGain steps through gain settings the way a sweep does.
func TestHardwareGain(t *testing.T) {
	needHardware(t)
	var d *Device
	var err error
	if os.Getenv("ERTD_VIA_LIBUSB") != "" {
		t.Log("control requests go through libusb")
		d, err = openVia(t)
	} else {
		d, err = Open("")
	}
	if err != nil {
		t.Fatal(err)
	}
	defer d.Close()
	if err := d.Configure(Config{FreqHz: 912600000, SampleRate: 2097152, Gain: Gain{Auto: true}}); err != nil {
		t.Fatal(err)
	}
	rounds := 1
	if v, err := strconv.Atoi(os.Getenv("ERTD_ROUNDS")); err == nil && v > 0 {
		rounds = v
	}
	changes := 0
	var slowest time.Duration
	for r := 0; r < rounds; r++ {
		for _, g := range []Gain{{TenthDB: 0}, {TenthDB: 9}, {TenthDB: 197}, {TenthDB: 297}, {TenthDB: 402}, {TenthDB: 496}, {Auto: true}} {
			start := time.Now()
			if err := d.SetGain(g); err != nil {
				t.Fatalf("round %d, change %d, gain %s after %v (requests the host aborted: %d): %v",
					r, changes+1, g, time.Since(start).Round(time.Millisecond), usb.ControlAborts.Load(), err)
			}
			changes++
			took := time.Since(start)
			if took > slowest {
				slowest = took
			}
			if r == 0 {
				t.Logf("gain %-8s set in %v: lna step %d, mixer step %d", g, took.Round(100*time.Microsecond),
					d.tuner.regs[0x05-regShadowStart]&0x0f, d.tuner.regs[0x07-regShadowStart]&0x0f)
			}
			time.Sleep(100 * time.Millisecond)
		}
	}
	t.Logf("%d gain changes, slowest %v, requests the host aborted: %d", changes, slowest.Round(100*time.Microsecond), usb.ControlAborts.Load())
}

// TestHardwareSweep hops over a range for a few passes, and reports how long
// a retune and a whole hop take and the level at each hop. ERTD_SWEEP=470-608
// picks the range in MHz; the default, 88-108, is the FM broadcast band,
// where stations stand out of the noise if the tuner's lower bands work.
func TestHardwareSweep(t *testing.T) {
	needHardware(t)
	start, stop := 88, 108
	if v := os.Getenv("ERTD_SWEEP"); v != "" {
		if _, err := fmt.Sscanf(v, "%d-%d", &start, &stop); err != nil {
			t.Fatalf("ERTD_SWEEP=%q: want something like 470-608", v)
		}
	}
	d, err := Open("")
	if err != nil {
		t.Fatal(err)
	}
	defer d.Close()
	const rate = 2400000
	if err := d.Configure(Config{FreqHz: uint32(start) * 1e6, SampleRate: rate, Gain: Gain{TenthDB: 297}}); err != nil {
		t.Fatal(err)
	}
	t.Logf("%s, tuner %s, tunes from %.1f MHz", d.Product, d.TunerName(), float64(d.MinFreq())/1e6)
	s := Sweep{Freqs: HopCentres(uint32(start)*1e6, uint32(stop)*1e6, 2000000), Samples: 16384}

	// The retune alone, which is most of what a hop costs.
	began := time.Now()
	for _, hz := range s.Freqs {
		if err := d.SetFreq(hz); err != nil {
			t.Fatalf("SetFreq(%d): %v", hz, err)
		}
	}
	t.Logf("retune: %.1f ms on average over %d", time.Since(began).Seconds()*1000/float64(len(s.Freqs)), len(s.Freqs))

	const passes = 5
	level := make([]float64, len(s.Freqs))
	hops := 0
	ctx, cancel := context.WithTimeout(context.Background(), 60*time.Second)
	defer cancel()
	began = time.Now()
	err = d.Sweep(ctx, 2*time.Second, s, func(h Hop) {
		i := hops % len(s.Freqs)
		if h.FreqHz != s.Freqs[i] {
			t.Errorf("hop %d at %d Hz, want %d", hops, h.FreqHz, s.Freqs[i])
		}
		var sum float64
		for _, v := range h.IQ {
			x := float64(v) - 127.5
			sum += x * x
		}
		level[i] = 10 * math.Log10(sum/float64(len(h.IQ))/(127.5*127.5)+1e-12)
		if hops++; hops == passes*len(s.Freqs) {
			cancel()
		}
	})
	secs := time.Since(began).Seconds()
	if hops < passes*len(s.Freqs) {
		t.Fatalf("sweep ended after %d hops: %v", hops, err)
	}
	perHop := secs / float64(hops)
	t.Logf("%d hops in %.2f s: %.1f ms a hop (%.1f ms of it samples), %.0f MHz/s, %.2f s a pass over %d-%d MHz",
		hops, secs, perHop*1000, float64(s.Samples)/rate*1000, 2/perHop, perHop*float64(len(s.Freqs)), start, stop)
	for i, hz := range s.Freqs {
		t.Logf("  %7.1f MHz  %6.1f dBFS", float64(hz)/1e6, level[i])
	}
}

// TestHardwareTuneRange walks the dongle's whole range and reports where
// the tuner would not go, and how long a retune takes in each part.
func TestHardwareTuneRange(t *testing.T) {
	needHardware(t)
	d, err := Open("")
	if err != nil {
		t.Fatal(err)
	}
	defer d.Close()
	if err := d.Configure(Config{FreqHz: 100e6, SampleRate: 2400000, Gain: Gain{TenthDB: 297}}); err != nil {
		t.Fatal(err)
	}
	t.Logf("%s, tuner %s", d.Product, d.TunerName())
	type part struct {
		name      string
		from, to  uint32
		n, failed int
		took      time.Duration
		firstErr  string
	}
	low := "up to 28.8 MHz"
	if d.BlogV4 {
		low = "HF (upconverter)"
	}
	t.Logf("tunes from %.4f MHz", float64(d.MinFreq())/1e6)
	parts := []*part{
		{name: low, from: d.MinFreq(), to: 28_800_000},
		{name: "28.8-50 MHz", from: 28_800_001, to: 50_000_000},
		{name: "50-250 MHz", from: 50_000_001, to: 250_000_000},
		{name: "250-470 MHz", from: 250_000_001, to: 470_000_000},
		{name: "470-608 MHz", from: 470_000_001, to: 608_000_000},
		{name: "608-1000 MHz", from: 608_000_001, to: 1_000_000_000},
		{name: "1000-1766 MHz", from: 1_000_000_001, to: MaxFreqHz},
	}
	for _, p := range parts {
		if p.to < d.MinFreq() {
			continue
		}
		step := (p.to - p.from) / 40
		for hz := max(p.from, d.MinFreq()); hz <= p.to; hz += step {
			began := time.Now()
			err := d.SetFreq(hz)
			p.took += time.Since(began)
			p.n++
			if err != nil {
				if p.failed++; p.firstErr == "" {
					p.firstErr = err.Error()
				}
			}
		}
		t.Logf("%-17s %3d tunings, %2d refused, %5.1f ms each  %s", p.name, p.n, p.failed, p.took.Seconds()*1000/float64(p.n), p.firstErr)
		if p.failed > 0 {
			t.Errorf("%s: the tuner refused %d of %d frequencies inside its range", p.name, p.failed, p.n)
		}
	}
}

// TestHardwareSettle finds out how much has to be thrown away after a
// retune. It hops between a strong signal and a quiet frequency (ERTD_STRONG
// and ERTD_QUIET in MHz; default 107 and 89) with less and less settling
// time, and reports the level of each half of every capture: if the quiet
// one reads higher with a shorter wait, or higher in its first half than in
// its second, the wait was too short.
func TestHardwareSettle(t *testing.T) {
	needHardware(t)
	mhz := func(name string, def float64) uint32 {
		if v, err := strconv.ParseFloat(os.Getenv(name), 64); err == nil {
			def = v
		}
		return uint32(def * 1e6)
	}
	strong, quiet := mhz("ERTD_STRONG", 107), mhz("ERTD_QUIET", 89)
	d, err := Open("")
	if err != nil {
		t.Fatal(err)
	}
	defer d.Close()
	if err := d.Configure(Config{FreqHz: strong, SampleRate: 2400000, Gain: Gain{TenthDB: 297}}); err != nil {
		t.Fatal(err)
	}
	db := func(b []byte) float64 {
		var sum float64
		for _, v := range b {
			x := float64(v) - 127.5
			sum += x * x
		}
		return 10 * math.Log10(sum/float64(len(b))/(127.5*127.5)+1e-12)
	}
	t.Logf("%s: strong %.1f MHz, quiet %.1f MHz; levels in dBFS, first half / second half of each capture", d.Product, float64(strong)/1e6, float64(quiet)/1e6)
	for _, c := range []struct {
		settle   time.Duration
		transfer int
	}{
		{20 * time.Millisecond, 16384}, {10 * time.Millisecond, 16384}, {5 * time.Millisecond, 16384},
		{2 * time.Millisecond, 16384}, {time.Millisecond, 16384}, {time.Microsecond, 16384},
		{time.Microsecond, 4096}, {time.Microsecond, 512},
	} {
		s := Sweep{Freqs: []uint32{strong, quiet}, Samples: 8192, Settle: c.settle, TransferSize: c.transfer}
		var lvl [2][2]float64 // [strong, quiet][first half, second half], summed
		hops := 0
		ctx, cancel := context.WithTimeout(context.Background(), 20*time.Second)
		began := time.Now()
		err := d.Sweep(ctx, 2*time.Second, s, func(h Hop) {
			i := hops % 2
			lvl[i][0] += db(h.IQ[:len(h.IQ)/2])
			lvl[i][1] += db(h.IQ[len(h.IQ)/2:])
			if hops++; hops == 40 {
				cancel()
			}
		})
		secs := time.Since(began).Seconds()
		cancel()
		if hops < 40 {
			t.Fatalf("settle %v: sweep ended after %d hops: %v", c.settle, hops, err)
		}
		t.Logf("settle %8v + one %5d-byte transfer: strong %6.1f / %6.1f   quiet %6.1f / %6.1f   %5.1f ms a hop",
			c.settle, c.transfer, lvl[0][0]/20, lvl[0][1]/20, lvl[1][0]/20, lvl[1][1]/20, secs/40*1000)
	}
}

// TestHardwareSweepTwice ends a sweep and begins another on the same open
// dongle, several times over, and says what each step returned: ending a
// sweep must leave the dongle fit for the next.
func TestHardwareSweepTwice(t *testing.T) {
	needHardware(t)
	d, err := Open("")
	if err != nil {
		t.Fatal(err)
	}
	defer d.Close()
	if err := d.Configure(Config{FreqHz: 107e6, SampleRate: 2400000, Gain: Gain{TenthDB: 297}}); err != nil {
		t.Fatal(err)
	}
	t.Logf("%s, tuner %s", d.Product, d.TunerName())
	s := Sweep{Freqs: []uint32{107e6, 89e6}, Samples: 8192}
	for round := 1; round <= 4; round++ {
		hops := 0
		ctx, cancel := context.WithTimeout(context.Background(), 20*time.Second)
		err := d.Sweep(ctx, 2*time.Second, s, func(Hop) {
			if hops++; hops == 10 {
				cancel()
			}
		})
		cancel()
		t.Logf("sweep %d: %d hops, returned %v", round, hops, err)
		if hops < 10 {
			t.Errorf("sweep %d ended after %d hops: %v", round, hops, err)
			// Does the dongle come back by itself, or with being set up again?
			for i := 0; i < 3; i++ {
				time.Sleep(100 * time.Millisecond)
				t.Logf("  SetFreq %d ms later: %v", 100*(i+1), d.SetFreq(107e6))
			}
			t.Logf("  Configure again: %v", d.Configure(Config{FreqHz: 107e6, SampleRate: 2400000, Gain: Gain{TenthDB: 297}}))
		}
	}
}

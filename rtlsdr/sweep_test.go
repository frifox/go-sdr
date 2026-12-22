package rtlsdr

import (
	"context"
	"errors"
	"math/bits"
	"reflect"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/frifox/go-sdr/usb"
)

// fakeDongle is an RTL2832U with an R82xx tuner as the driver sees it over
// USB: it keeps the tuner's registers and the chip's GPIO registers as they
// are written, reports the tuner's PLL as locked, and streams bytes that say
// where the tuner's PLL stood when they were made.
type fakeDongle struct {
	mu        sync.Mutex
	tuner     [0x20]uint8      // tuner registers as last written
	sys       map[uint16]uint8 // system block registers (GPIO)
	fine      uint8            // VCO fine tune the tuner reports
	i2cWrites int              // tuner register messages
	noLock    bool
	failI2C   bool

	// Stream: every transfer is filled with a byte that stands for the PLL
	// setting at the time it was made (see tag), and handed over one
	// transfer late, as a transfer that was filling during a retune is in
	// life.
	delay time.Duration
}

// tag stands for the PLL's dividers in one byte. f.mu must be held.
func (f *fakeDongle) tag() byte {
	return f.tuner[0x14]*7 ^ f.tuner[0x15]*31 ^ f.tuner[0x16]*131 ^ f.tuner[0x10]>>5
}

func (f *fakeDongle) Info() usb.DeviceInfo { return usb.DeviceInfo{Location: "nowhere"} }
func (f *fakeDongle) Reset() error         { return nil }
func (f *fakeDongle) Close() error         { return nil }

func (f *fakeDongle) Control(reqType, request uint8, value, index uint16, data []byte, _ time.Duration) (int, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	block, write := uint8(index>>8), index&0x10 != 0
	switch {
	case block == blockI2C && write:
		if f.failI2C {
			return 0, usb.ErrTimeout
		}
		if len(data) > 1 { // register address, then values; alone it starts a read
			f.i2cWrites++
			for i, v := range data[1:] {
				f.tuner[int(data[0])+i] = v
			}
		}
	case block == blockI2C:
		// Status registers 0 to 4, bit-reversed on the wire: the chip's id,
		// PLL lock in register 2, VCO fine tune in register 4.
		status := [5]uint8{bits.Reverse8(r82xxID), 0, 0x40, 0, f.fine << 4}
		if f.noLock {
			status[2] = 0
		}
		for i := range data {
			data[i] = bits.Reverse8(status[i])
		}
	case block == blockSys && write:
		f.sys[value] = data[0]
	case block == blockSys:
		data[0] = f.sys[value]
	}
	return len(data), nil
}

func (f *fakeDongle) ReadStream(ctx context.Context, ep uint8, bufSize, numBufs int, stall time.Duration, fn func([]byte)) error {
	fill := func() []byte {
		f.mu.Lock()
		tag := f.tag()
		f.mu.Unlock()
		b := make([]byte, bufSize)
		for i := range b {
			b[i] = tag
		}
		return b
	}
	prev := fill()
	for ctx.Err() == nil {
		time.Sleep(f.delay)
		next := fill()
		fn(prev)
		prev = next
	}
	return ctx.Err()
}

// newFake returns a configured device on a fake dongle.
func newFake(t *testing.T, chip int, blogV4 bool) (*Device, *fakeDongle) {
	t.Helper()
	f := &fakeDongle{sys: map[uint16]uint8{}, fine: 2, delay: 50 * time.Microsecond}
	d := &Device{usb: f, BlogV4: blogV4}
	tu := &r82xx{dev: d, addr: r820tAddr, chip: chip, blogV4: blogV4, xtal: xtalHz}
	if chip == chipR828D {
		tu.addr, f.fine = r828dAddr, 1
		if !blogV4 {
			tu.xtal = r828dXtalHz
		}
	}
	d.tuner = tu
	if err := tu.init(); err != nil {
		t.Fatalf("tuner init: %v", err)
	}
	if err := d.Configure(Config{FreqHz: 915e6, SampleRate: 2400000, Gain: Gain{Auto: true}}); err != nil {
		t.Fatalf("configure: %v", err)
	}
	return d, f
}

// lo works out, from the tuner's registers, where its local oscillator is.
func (f *fakeDongle) lo(xtal uint32) float64 {
	mixDiv := float64(uint32(2) << (f.tuner[0x10] >> 5))
	nint := float64(4*(f.tuner[0x14]&0x3f) + f.tuner[0x14]>>6 + 13)
	sdm := float64(uint32(f.tuner[0x16])<<8 | uint32(f.tuner[0x15]))
	return 2 * float64(xtal) * (nint + sdm/65536) / mixDiv
}

func TestMuxFor(t *testing.T) {
	for _, c := range []struct {
		loHz               uint32
		from               uint32
		openD, rfMux, tfBd uint8
	}{
		{28_000_000, 0, 0x08, 0x02, 0xdf},
		{49_999_999, 0, 0x08, 0x02, 0xdf},
		{50_000_000, 50, 0x08, 0x02, 0xbe},
		{74_999_999, 70, 0x08, 0x02, 0x58},
		{75_000_000, 75, 0x00, 0x02, 0x44},
		{103_570_000, 100, 0x00, 0x02, 0x34},
		{200_000_000, 180, 0x00, 0x02, 0x13},
		{300_000_000, 280, 0x00, 0x02, 0x00},
		{310_000_000, 310, 0x00, 0x41, 0x00},
		{587_999_999, 450, 0x00, 0x41, 0x00},
		{588_000_000, 588, 0x00, 0x40, 0x00},
		{915_000_000, 650, 0x00, 0x40, 0x00},
		{1_766_000_000, 650, 0x00, 0x40, 0x00},
	} {
		if got, want := muxFor(c.loHz), (muxRange{c.from, c.openD, c.rfMux, c.tfBd}); got != want {
			t.Errorf("muxFor(%d) = %+v, want %+v", c.loHz, got, want)
		}
	}
	// The table is in order, as the search needs.
	for i := 1; i < len(muxRanges); i++ {
		if muxRanges[i].fromMHz <= muxRanges[i-1].fromMHz {
			t.Errorf("muxRanges[%d] starts at %d MHz, after %d", i, muxRanges[i].fromMHz, muxRanges[i-1].fromMHz)
		}
	}
}

func TestBlogV4BandAndNotch(t *testing.T) {
	for _, c := range []struct {
		hz    uint32
		band  int
		notch uint8
	}{
		{1_000_000, bandHF, 0x00}, // inside the AM broadcast notch: off
		{2_200_000, bandHF, 0x00},
		{2_200_001, bandHF, 0x08},
		{28_800_000, bandHF, 0x08},
		{28_800_001, bandVHF, 0x08},
		{84_999_999, bandVHF, 0x08},
		{100_000_000, bandVHF, 0x00}, // FM broadcast
		{112_000_001, bandVHF, 0x08},
		{200_000_000, bandVHF, 0x00}, // DAB
		{249_999_999, bandVHF, 0x08},
		{250_000_000, bandUHF, 0x08},
		{600_000_000, bandUHF, 0x08},
	} {
		if got := blogV4Band(c.hz); got != c.band {
			t.Errorf("blogV4Band(%d) = %d, want %d", c.hz, got, c.band)
		}
		if got := blogV4Notch(c.hz); got != c.notch {
			t.Errorf("blogV4Notch(%d) = %#x, want %#x", c.hz, got, c.notch)
		}
	}
}

// Tuning sets the RF path of librtlsdr's table for the local oscillator's
// frequency, and puts the oscillator the intermediate frequency above the
// wanted one.
func TestSetFreqR820T(t *testing.T) {
	d, f := newFake(t, chipR820T, false)
	ifHz := d.tuner.ifHz
	for _, hz := range []uint32{26_000_000, 52_000_000, 100_000_000, 174_000_000, 300_000_000, 470_000_000, 608_000_000, 915_000_000, 1_700_000_000} {
		if err := d.SetFreq(hz); err != nil {
			t.Errorf("SetFreq(%d): %v", hz, err)
			continue
		}
		want := muxFor(hz + ifHz)
		if got := f.tuner[0x17] & 0x08; got != want.openDrain {
			t.Errorf("%d Hz: open drain %#x, want %#x", hz, got, want.openDrain)
		}
		if got := f.tuner[0x1a] & 0xc3; got != want.rfMux {
			t.Errorf("%d Hz: RF mux %#x, want %#x", hz, got, want.rfMux)
		}
		if got := f.tuner[0x1b]; got != want.tfBand {
			t.Errorf("%d Hz: tracking filter %#x, want %#x", hz, got, want.tfBand)
		}
		if got := f.tuner[0x10] & 0x0b; got != 0 {
			t.Errorf("%d Hz: crystal capacitors %#x, want 0", hz, got)
		}
		if lo, want := f.lo(xtalHz), float64(hz+ifHz); lo < want-500 || lo > want+500 {
			t.Errorf("%d Hz: local oscillator at %.0f Hz, want %.0f", hz, lo, want)
		}
		if d.Config().FreqHz != hz {
			t.Errorf("%d Hz: Config says %d", hz, d.Config().FreqHz)
		}
	}
	// An R820T's inputs are not switched.
	if got := f.tuner[0x05] & 0x60; got != 0 {
		t.Errorf("input bits %#x on an R820T", got)
	}
	// The lower end is where the oscillator stops: 27.6565 MHz less the
	// intermediate frequency, which is 25.8415 MHz at this sample rate.
	if got, want := d.MinFreq(), pllMinHz-ifHz; got != want || got != 25_841_500 {
		t.Errorf("MinFreq = %d, want %d", got, want)
	}
	if err := d.SetFreq(d.MinFreq()); err != nil {
		t.Errorf("SetFreq at the lower end: %v", err)
	}
	for _, hz := range []uint32{0, 20_000_000, MinFreqHz - 1, d.MinFreq() - 1, MaxFreqHz + 1} {
		if err := d.SetFreq(hz); err == nil || !strings.Contains(err.Error(), "outside") {
			t.Errorf("SetFreq(%d): %v", hz, err)
		}
	}
}

// A retune within one band sends few messages: what does not change is not
// written again.
func TestRetuneIsShort(t *testing.T) {
	d, f := newFake(t, chipR820T, false)
	if err := d.SetFreq(471_000_000); err != nil {
		t.Fatal(err)
	}
	before := f.i2cWrites
	if err := d.SetFreq(473_000_000); err != nil {
		t.Fatal(err)
	}
	if n := f.i2cWrites - before; n > 8 {
		t.Errorf("a 2 MHz retune took %d tuner writes", n)
	} else {
		t.Logf("a 2 MHz retune takes %d tuner writes", n)
	}
}

func TestSetFreqR828D(t *testing.T) {
	d, f := newFake(t, chipR828D, false)
	for _, c := range []struct {
		hz    uint32
		input uint8
	}{
		{100_000_000, 0x60}, {345_000_000, 0x60}, {345_000_001, 0x00}, {600_000_000, 0x00}, {200_000_000, 0x60},
	} {
		if err := d.SetFreq(c.hz); err != nil {
			t.Fatalf("SetFreq(%d): %v", c.hz, err)
		}
		if got := f.tuner[0x05] & 0x60; got != c.input {
			t.Errorf("%d Hz: input bits %#x, want %#x", c.hz, got, c.input)
		}
		if lo, want := f.lo(r828dXtalHz), float64(c.hz+d.tuner.ifHz); lo < want-500 || lo > want+500 {
			t.Errorf("%d Hz: local oscillator at %.0f Hz, want %.0f", c.hz, lo, want)
		}
	}
}

func TestSetFreqBlogV4(t *testing.T) {
	d, f := newFake(t, chipR828D, true)
	ifHz := d.tuner.ifHz
	const gpio5 = 1 << 5
	for _, c := range []struct {
		hz                 uint32
		upconverted        bool
		cable2, cable1     bool // HF and VHF inputs on
		airOff             bool // UHF input off
		notch              uint8
		upconverterGPIOLow bool
	}{
		{10_000_000, true, true, false, true, 0x08, true},      // HF
		{1_000_000, true, true, false, true, 0x00, true},       // HF, in the AM notch
		{100_000_000, false, false, true, true, 0x00, false},   // VHF, in the FM notch
		{150_000_000, false, false, true, true, 0x08, false},   // VHF
		{600_000_000, false, false, false, false, 0x08, false}, // UHF
		{915_000_000, false, false, false, false, 0x08, false}, // UHF
		{14_000_000, true, true, false, true, 0x08, true},      // and back to HF
	} {
		if err := d.SetFreq(c.hz); err != nil {
			t.Fatalf("SetFreq(%d): %v", c.hz, err)
		}
		tuned := c.hz
		if c.upconverted {
			tuned += 28_800_000
		}
		if lo, want := f.lo(xtalHz), float64(tuned+ifHz); lo < want-500 || lo > want+500 {
			t.Errorf("%d Hz: local oscillator at %.0f Hz, want %.0f", c.hz, lo, want)
		}
		if got := f.tuner[0x06]&0x08 != 0; got != c.cable2 {
			t.Errorf("%d Hz: HF input on = %v", c.hz, got)
		}
		if got := f.tuner[0x05]&0x40 != 0; got != c.cable1 {
			t.Errorf("%d Hz: VHF input on = %v", c.hz, got)
		}
		if got := f.tuner[0x05]&0x20 != 0; got != c.airOff {
			t.Errorf("%d Hz: UHF input off = %v", c.hz, got)
		}
		if got := f.tuner[0x17] & 0x08; got != c.notch {
			t.Errorf("%d Hz: notch bit %#x, want %#x", c.hz, got, c.notch)
		}
		if got := f.sys[sysGPO]&gpio5 == 0; got != c.upconverterGPIOLow {
			t.Errorf("%d Hz: GPIO 5 low = %v", c.hz, got)
		}
		if f.sys[sysGPOE]&gpio5 == 0 {
			t.Errorf("%d Hz: GPIO 5 is not an output", c.hz)
		}
		if c.upconverted {
			// The upconverter's path bypasses the tracking filter.
			if f.tuner[0x1a]&0xc3 != 0x40 || f.tuner[0x1b] != 0x00 {
				t.Errorf("%d Hz: tracking filter not bypassed (%#x, %#x)", c.hz, f.tuner[0x1a]&0xc3, f.tuner[0x1b])
			}
		} else if want := muxFor(tuned + ifHz); f.tuner[0x1a]&0xc3 != want.rfMux || f.tuner[0x1b] != want.tfBand {
			t.Errorf("%d Hz: RF path %#x, %#x; want %#x, %#x", c.hz, f.tuner[0x1a]&0xc3, f.tuner[0x1b], want.rfMux, want.tfBand)
		}
	}
	if d.MinFreq() != MinFreqBlogV4Hz {
		t.Errorf("MinFreq = %d", d.MinFreq())
	}
	if err := d.SetFreq(MinFreqBlogV4Hz - 1); err == nil {
		t.Error("tuned below the V4's range")
	}
}

func TestSetFreqNoLock(t *testing.T) {
	d, f := newFake(t, chipR820T, false)
	f.noLock = true
	if err := d.SetFreq(500_000_000); err == nil || !strings.Contains(err.Error(), "did not lock") {
		t.Errorf("unlocked PLL: %v", err)
	}
}

func TestHopCentres(t *testing.T) {
	got := HopCentres(470_000_000, 608_000_000, 2_000_000)
	if len(got) != 69 || got[0] != 471_000_000 || got[68] != 607_000_000 {
		t.Errorf("470-608 MHz in 2 MHz hops: %d hops from %d to %d", len(got), got[0], got[len(got)-1])
	}
	// A range that is not a whole number of hops is covered to its end.
	if got := HopCentres(100_000_000, 105_000_000, 2_000_000); !reflect.DeepEqual(got, []uint32{101_000_000, 103_000_000, 105_000_000}) {
		t.Errorf("100-105 MHz in 2 MHz hops: %v", got)
	}
	if HopCentres(100, 100, 10) != nil || HopCentres(200, 100, 10) != nil || HopCentres(100, 200, 0) != nil {
		t.Error("an empty range has hops")
	}
	if got := HopCentres(4_294_000_000, 4_294_967_295, 500_000); len(got) != 2 {
		t.Errorf("hops at the top of the range: %v", got)
	}
}

func TestSweepCheck(t *testing.T) {
	ok := Sweep{Freqs: []uint32{100e6}, Samples: 1000}
	if err := ok.check(); err != nil {
		t.Fatal(err)
	}
	for name, change := range map[string]func(*Sweep){
		"no frequencies":    func(s *Sweep) { s.Freqs = nil },
		"no samples":        func(s *Sweep) { s.Samples = 0 },
		"negative settling": func(s *Sweep) { s.Settle = -1 },
		"odd transfer size": func(s *Sweep) { s.TransferSize = 1000 },
	} {
		s := ok
		change(&s)
		if s.check() == nil {
			t.Errorf("%s: accepted", name)
		}
	}
}

// The hopper throws away exactly what it is told to after a retune, then
// collects exactly one hop, whatever the transfers' sizes.
func TestHopper(t *testing.T) {
	var hops []Hop
	h := newHopper(5, 7, func(hop Hop) { // 7 is rounded down to 6: whole samples
		hops = append(hops, Hop{hop.FreqHz, append([]byte(nil), hop.IQ...)})
	})
	feed := func(b ...byte) {
		h.feed(b)
		select {
		case <-h.done:
		default:
		}
	}
	feed(99, 99, 99) // before any hop: ignored
	h.arm(100)
	feed(0, 0, 0, 0)       // thrown away
	feed(0, 0, 1, 2, 3)    // two more thrown away, then the hop starts
	feed(4, 5, 6, 7, 8, 9) // ... and goes on
	feed(10, 11, 12)       // ... and ends after ten bytes; the rest is dropped
	feed(99, 99)           // between hops
	h.arm(200)
	feed(0, 0, 0, 0, 0, 0, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 99)
	want := []Hop{
		{100, []byte{1, 2, 3, 4, 5, 6, 7, 8, 9, 10}},
		{200, []byte{21, 22, 23, 24, 25, 26, 27, 28, 29, 30}},
	}
	if !reflect.DeepEqual(hops, want) {
		t.Errorf("hops %v\nwant %v", hops, want)
	}
}

// A sweep visits its frequencies in order, round and round, and no hop
// holds samples from before its own retune, though the stream hands them
// over a transfer late.
func TestSweepOnDevice(t *testing.T) {
	d, f := newFake(t, chipR820T, false)
	s := Sweep{
		Freqs:        HopCentres(470_000_000, 480_000_000, 2_000_000),
		Samples:      6000, // most of two transfers
		Settle:       time.Millisecond,
		TransferSize: 8192,
	}
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	var freqs []uint32
	var tags []byte
	err := d.Sweep(ctx, time.Second, s, func(h Hop) {
		if len(h.IQ) != 2*s.Samples {
			t.Errorf("hop of %d bytes, want %d", len(h.IQ), 2*s.Samples)
		}
		// The tuner stays where this hop put it until this call returns.
		f.mu.Lock()
		tag := f.tag()
		f.mu.Unlock()
		for i, v := range h.IQ {
			if v != tag {
				t.Errorf("hop %d at %d Hz: byte %d is %#x, from another tuning than this one's %#x", len(freqs), h.FreqHz, i, v, tag)
				break
			}
		}
		tags = append(tags, tag)
		freqs = append(freqs, h.FreqHz)
		if len(freqs) == 12 {
			cancel()
		}
	})
	if !errors.Is(err, context.Canceled) {
		t.Errorf("Sweep returned %v, want context.Canceled", err)
	}
	if len(freqs) < 12 {
		t.Fatalf("%d hops", len(freqs))
	}
	for i, hz := range freqs[:12] {
		if want := s.Freqs[i%len(s.Freqs)]; hz != want {
			t.Errorf("hop %d at %d Hz, want %d", i, hz, want)
		}
		// Or the check above would prove nothing.
		if i > 0 && tags[i] == tags[i-1] {
			t.Errorf("hops %d and %d cannot be told apart by their samples", i-1, i)
		}
	}
}

func TestSweepStopsOnTunerFailure(t *testing.T) {
	d, f := newFake(t, chipR820T, false)
	n := 0
	err := d.Sweep(context.Background(), time.Second, Sweep{Freqs: []uint32{500e6, 502e6}, Samples: 100, TransferSize: 512}, func(Hop) {
		if n++; n == 3 {
			f.mu.Lock()
			f.failI2C = true
			f.mu.Unlock()
		}
	})
	if err == nil || !errors.Is(err, usb.ErrTimeout) {
		t.Errorf("Sweep returned %v, want the tuner's error", err)
	}
	if n != 3 {
		t.Errorf("%d hops before the failure, want 3", n)
	}
}

func TestSweepRefusesBadFrequency(t *testing.T) {
	d, _ := newFake(t, chipR820T, false)
	err := d.Sweep(context.Background(), time.Second, Sweep{Freqs: []uint32{1_000_000}, Samples: 100}, func(Hop) {
		t.Error("a hop at a frequency the tuner cannot reach")
	})
	if err == nil || !strings.Contains(err.Error(), "outside") {
		t.Errorf("Sweep returned %v", err)
	}
}

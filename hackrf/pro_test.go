package hackrf

import (
	"context"
	"encoding/binary"
	"strings"
	"testing"
	"time"

	"github.com/frifox/go-sdr/usb"
)

// fakePro is a HackRF Pro as far as its gateware goes: an FPGA whose
// registers start afresh with every gateware loaded, and a firmware that
// remembers what it last wrote and does not write the same again, as the
// real one does.
type fakePro struct {
	gateware uint8
	fpga     [8]uint8
	fwDecim  int  // the decimation the firmware believes is set; -1 at first
	fwShift  bool // whether it has set the mixer's shift
	loads    []uint8
}

func newFakePro() *fakePro {
	f := &fakePro{fwDecim: -1}
	f.load(0)
	f.fpga[fpgaCtrl] = 1 // the firmware switches the DC blocker on as it starts
	f.fpga[4], f.fpga[5], f.fpga[6] = 1, 3, 0x40
	f.loads = nil
	return f
}

func (f *fakePro) load(g uint8) {
	f.gateware, f.fpga = g, [8]uint8{}
	if g == uint8(GatewareExtendedRX) {
		f.fpga[fpgaRxDecim] = 4
	}
	f.loads = append(f.loads, g)
}

func (f *fakePro) write(reg uint16, v uint8) {
	if f.gateware == uint8(GatewareExtendedRX) {
		if reg > fpgaRxPhase {
			return // it has no such register
		}
		if reg == fpgaRxDecim && v < 4 {
			v = 4 // it cannot reduce by less than 16
		}
	}
	f.fpga[reg] = v
}

func (f *fakePro) Info() usb.DeviceInfo { return usb.DeviceInfo{} }
func (f *fakePro) Reset() error         { return nil }
func (f *fakePro) Close() error         { return nil }
func (f *fakePro) ReadStream(ctx context.Context, ep uint8, bufSize, numBufs int, stall time.Duration, fn func([]byte)) error {
	return usb.ErrStall
}

func (f *fakePro) Control(reqType, request uint8, value, index uint16, data []byte, _ time.Duration) (int, error) {
	switch request {
	case reqSampleRateSet:
		// The firmware's rule: the highest reduction, from 2 to 32, that
		// keeps the converter at 40 Msps or less.
		rate := binary.LittleEndian.Uint32(data)
		n := 0
		for n < 5 && uint64(rate)<<(n+1) <= 40_000_000 {
			n++
		}
		if n != f.fwDecim {
			f.fwDecim = n
			f.write(fpgaRxDecim, uint8(n))
		}
	case reqSetFreq:
		if !f.fwShift {
			f.fwShift = true
			f.write(fpgaRxPhase, 0x40)
		}
	case reqFPGAWriteReg:
		f.write(index, uint8(value))
	case reqFPGAReadReg:
		data[0] = f.fpga[index]
	case reqSetFPGAGateway:
		f.load(uint8(value))
	case reqSetLNAGain, reqSetVGAGain:
		data[0] = 1
	}
	return len(data), nil
}

func TestExtendedPrecision(t *testing.T) {
	f := newFakePro()
	d := &Device{usb: f, BoardID: boardPro, API: 0x0110}
	if !d.IsPro() || d.SampleBytes() != 2 {
		t.Fatalf("a Pro in its standard gateware: IsPro %v, %d bytes a sample", d.IsPro(), d.SampleBytes())
	}
	ext := Config{FreqHz: 500e6, SampleRate: 1_250_000, LNAGain: 16, VGAGain: 20, Extended: true}
	if err := d.Configure(ext); err != nil {
		t.Fatal(err)
	}
	// 1.25 Msps is the converter's 40 Msps reduced by 32: the firmware set
	// that with the standard gateware loaded, and the extended one has to
	// have it too, with the DC blocker and the mixer's shift.
	if f.gateware != uint8(GatewareExtendedRX) || f.fpga[fpgaRxDecim] != 5 || f.fpga[fpgaCtrl] != 1 || f.fpga[fpgaRxPhase] != 0x40 {
		t.Errorf("after configuring: gateware %d, registers %v", f.gateware, f.fpga[1:4])
	}
	if d.SampleBytes() != 4 {
		t.Errorf("%d bytes a sample in extended precision", d.SampleBytes())
	}

	// The same again. The firmware, asked for the rate it believes is set,
	// writes nothing: a gateware loaded without its settings carried over
	// would be left reducing by 16 and deliver twice the rate asked for.
	if err := d.Configure(ext); err != nil {
		t.Fatal(err)
	}
	if f.gateware != uint8(GatewareExtendedRX) || f.fpga[fpgaRxDecim] != 5 || f.fpga[fpgaRxPhase] != 0x40 {
		t.Errorf("configured twice: gateware %d, registers %v", f.gateware, f.fpga[1:4])
	}

	// Sweeping is for the standard gateware.
	if err := d.Sweep(context.Background(), time.Second, StandardSweep(100, 120), func(SweepBlock) {}); err == nil || !strings.Contains(err.Error(), "standard gateware") {
		t.Errorf("sweep in extended precision: %v", err)
	}

	// Back to 8 bits: the standard gateware, with the registers it had,
	// its transmit side's among them.
	if err := d.Configure(Config{FreqHz: 500e6, SampleRate: 10_000_000, LNAGain: 16, VGAGain: 20}); err != nil {
		t.Fatal(err)
	}
	if f.gateware != 0 || f.fpga[fpgaRxDecim] != 2 || f.fpga[fpgaCtrl] != 1 || f.fpga[fpgaRxPhase] != 0x40 || f.fpga[4] != 1 || f.fpga[5] != 3 || f.fpga[6] != 0x40 {
		t.Errorf("back in the standard gateware %d: registers %v", f.gateware, f.fpga[1:7])
	}
	if d.SampleBytes() != 2 {
		t.Errorf("%d bytes a sample in the standard gateware", d.SampleBytes())
	}

	// Closing leaves the device as it was found.
	if err := d.Configure(ext); err != nil {
		t.Fatal(err)
	}
	d.Close()
	if f.gateware != 0 || f.fpga[5] != 3 {
		t.Errorf("closed in gateware %d with registers %v", f.gateware, f.fpga[1:7])
	}
}

func TestExtendedPrecisionRefused(t *testing.T) {
	cfg := Config{FreqHz: 500e6, SampleRate: 2_000_000, LNAGain: 16, VGAGain: 20, Extended: true}
	for name, c := range map[string]struct {
		d    *Device
		cfg  func(Config) Config
		want string
	}{
		"not a Pro":    {&Device{BoardID: 2, API: 0x0110}, nil, "HackRF Pro"},
		"old firmware": {&Device{BoardID: boardPro, API: 0x0108}, nil, "1.09"},
		"too fast":     {&Device{BoardID: boardPro, API: 0x0110}, func(c Config) Config { c.SampleRate = 5_000_000; return c }, "2.5 Msps"},
		"too slow":     {&Device{BoardID: boardPro, API: 0x0110}, func(c Config) Config { c.SampleRate = 100_000; return c }, "0.2"},
	} {
		f := newFakePro()
		c.d.usb = f
		k := cfg
		if c.cfg != nil {
			k = c.cfg(cfg)
		}
		err := c.d.Configure(k)
		if err == nil || !strings.Contains(err.Error(), c.want) {
			t.Errorf("%s: %v", name, err)
		}
		if len(f.loads) != 0 {
			t.Errorf("%s: a gateware was loaded all the same", name)
		}
	}
	// A HackRF One is never sent a Pro's requests.
	one := &Device{usb: newFakePro(), BoardID: 2}
	if err := one.SetGateware(GatewareExtendedRX); err == nil {
		t.Error("a HackRF One took a gateware")
	}
}

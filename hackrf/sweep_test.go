package hackrf

import (
	"bytes"
	"context"
	"encoding/binary"
	"errors"
	"reflect"
	"strings"
	"testing"
	"time"

	"github.com/frifox/go-sdr/usb"
)

func TestStandardSweepRoundsUp(t *testing.T) {
	for _, c := range []struct{ start, stop, want uint16 }{
		{2400, 2420, 2420}, // already whole steps
		{2400, 2410, 2420},
		{470, 608, 610},
		{0, 6000, 6000},
		{1, 2, 21},
	} {
		s := StandardSweep(c.start, c.stop)
		if got := s.Ranges[0]; got.StartMHz != c.start || got.StopMHz != c.want {
			t.Errorf("StandardSweep(%d, %d) covers %d-%d, want %d-%d", c.start, c.stop, got.StartMHz, got.StopMHz, c.start, c.want)
		}
		if err := s.check(); err != nil {
			t.Errorf("StandardSweep(%d, %d): %v", c.start, c.stop, err)
		}
	}
}

// The request is laid out as libhackrf's hackrf_init_sweep sends it and the
// firmware's usb_vendor_request_init_sweep reads it.
func TestSweepRequest(t *testing.T) {
	s := StandardSweep(2400, 2500)
	value, index, data := s.request()
	if value != 0x4000 || index != 0 {
		t.Errorf("bytes per tuning in value/index = %#x/%#x, want 0x4000/0", value, index)
	}
	want := []byte{
		0x00, 0x2d, 0x31, 0x01, // step 20,000,000
		0xe0, 0x70, 0x72, 0x00, // offset 7,500,000
		0x01,       // interleaved
		0x60, 0x09, // 2400
		0xc4, 0x09, // 2500
	}
	if !bytes.Equal(data, want) {
		t.Errorf("data = % x\nwant   % x", data, want)
	}

	s = Sweep{Ranges: []SweepRange{{100, 200}, {5000, 5100}}, Blocks: 5, StepHz: 1e6, Style: Linear}
	value, index, data = s.request()
	if n := uint32(index)<<16 | uint32(value); n != 5*BlockSize {
		t.Errorf("bytes per tuning = %d, want %d", n, 5*BlockSize)
	}
	if len(data) != 9+8 || data[8] != 0 || binary.LittleEndian.Uint16(data[13:]) != 5000 {
		t.Errorf("two-range request = % x", data)
	}
}

func TestSweepCheck(t *testing.T) {
	ok := StandardSweep(100, 200)
	for name, change := range map[string]func(*Sweep){
		"no ranges":       func(s *Sweep) { s.Ranges = nil },
		"too many ranges": func(s *Sweep) { s.Ranges = make([]SweepRange, 11) },
		"empty range":     func(s *Sweep) { s.Ranges = []SweepRange{{200, 200}} },
		"above the top":   func(s *Sweep) { s.Ranges = []SweepRange{{7000, 7300}} },
		"negative blocks": func(s *Sweep) { s.Blocks = -1 },
		"no step":         func(s *Sweep) { s.StepHz = 0 },
		"step too fine":   func(s *Sweep) { s.StepHz = 3 },
		"unknown style":   func(s *Sweep) { s.Style = 2 },
	} {
		s := ok
		change(&s)
		if s.check() == nil {
			t.Errorf("%s: accepted", name)
		}
		if s.Tunings() != nil {
			t.Errorf("%s: has tunings", name)
		}
	}
}

// Tunings follows the stepping of the firmware's sweep_mode.
func TestTunings(t *testing.T) {
	mhz := func(v ...uint64) []uint64 {
		for i := range v {
			v[i] *= 1e6
		}
		return v
	}
	for _, c := range []struct {
		name string
		s    Sweep
		want []uint64
	}{
		{"one step", StandardSweep(2400, 2420), mhz(2400, 2405)},
		{"two steps", StandardSweep(2400, 2440), mhz(2400, 2405, 2420, 2425)},
		{"linear", Sweep{Ranges: []SweepRange{{100, 160}}, StepHz: 20e6}, mhz(100, 120, 140)},
		{"linear, two ranges", Sweep{Ranges: []SweepRange{{100, 140}, {900, 920}}, StepHz: 20e6}, mhz(100, 120, 900)},
		{"interleaved, two ranges", Sweep{Ranges: []SweepRange{{100, 120}, {900, 940}}, StepHz: 20e6, Style: Interleaved},
			mhz(100, 105, 900, 905, 920, 925)},
	} {
		if got := c.s.Tunings(); !reflect.DeepEqual(got, c.want) {
			t.Errorf("%s: %v, want %v", c.name, got, c.want)
		}
	}
}

// In a standard sweep the two clean slices of every block, FreqHz to +5 MHz
// and +10 to +15 MHz, cover the range exactly once.
func TestStandardSweepTiles(t *testing.T) {
	for _, r := range [][2]uint16{{2400, 2420}, {470, 608}, {1, 6000}, {88, 108}} {
		s := StandardSweep(r[0], r[1])
		covered := map[uint64]int{} // 5 MHz slices by their start
		for _, f := range s.Tunings() {
			covered[f]++
			covered[f+10e6]++
		}
		start, stop := uint64(s.Ranges[0].StartMHz)*1e6, uint64(s.Ranges[0].StopMHz)*1e6
		for f := start; f < stop; f += 5e6 {
			if covered[f] != 1 {
				t.Errorf("%d-%d MHz: slice at %d MHz covered %d times", r[0], r[1], f/1e6, covered[f])
			}
			delete(covered, f)
		}
		if len(covered) != 0 {
			t.Errorf("%d-%d MHz: slices outside the range: %v", r[0], r[1], covered)
		}
	}
}

// block makes a sweep block labelled freq whose samples are all fill.
func block(freq uint64, fill byte) []byte {
	b := bytes.Repeat([]byte{fill}, BlockSize)
	b[0], b[1] = 0x7f, 0x7f
	binary.LittleEndian.PutUint64(b[2:], freq)
	return b
}

func TestSweepParser(t *testing.T) {
	type got struct {
		freq, center uint64
		fill         byte
	}
	var out []got
	p := &sweepParser{offset: 7500000, fn: func(b SweepBlock) {
		if len(b.IQ) != 2*SamplesPerBlock {
			t.Errorf("block of %d sample bytes, want %d", len(b.IQ), 2*SamplesPerBlock)
		}
		for _, v := range b.IQ {
			if v != b.IQ[0] {
				t.Fatalf("block at %d Hz mixes samples", b.FreqHz)
			}
		}
		out = append(out, got{b.FreqHz, b.CenterHz, b.IQ[0]})
	}}

	bad := block(3, 3)
	bad[1] = 0 // not a block: the firmware's mark is missing
	stream := bytes.Join([][]byte{block(2400e6, 1), block(2405e6, 2), bad, block(6000e6, 4)}, nil)
	// Whole blocks, then the same stream again in pieces that split blocks
	// and even their headers.
	p.feed(stream)
	for _, n := range []int{5, BlockSize, 1, 2*BlockSize - 6, len(stream)} {
		if n > len(stream) {
			n = len(stream)
		}
		p.feed(stream[:n])
		stream = stream[n:]
	}
	one := []got{{2400e6, 2407.5e6, 1}, {2405e6, 2412.5e6, 2}, {6000e6, 6007.5e6, 4}}
	if want := append(one, one...); !reflect.DeepEqual(out, want) {
		t.Errorf("blocks %v\nwant   %v", out, want)
	}
	if p.skipped != 2 {
		t.Errorf("%d blocks skipped, want 2", p.skipped)
	}
}

// fakeUSB is a HackRF as the driver sees it: it notes control requests and
// streams what it is given.
type fakeUSB struct {
	requests []fakeRequest
	stream   [][]byte
	bufSize  int
}

type fakeRequest struct {
	reqType, request uint8
	value, index     uint16
	data             []byte
}

func (f *fakeUSB) Info() usb.DeviceInfo { return usb.DeviceInfo{} }
func (f *fakeUSB) Reset() error         { return nil }
func (f *fakeUSB) Close() error         { return nil }

func (f *fakeUSB) Control(reqType, request uint8, value, index uint16, data []byte, _ time.Duration) (int, error) {
	f.requests = append(f.requests, fakeRequest{reqType, request, value, index, append([]byte(nil), data...)})
	return len(data), nil
}

func (f *fakeUSB) ReadStream(ctx context.Context, ep uint8, bufSize, numBufs int, stall time.Duration, fn func([]byte)) error {
	f.bufSize = bufSize
	for _, b := range f.stream {
		fn(b)
	}
	return usb.ErrStall
}

func TestSweepOnDevice(t *testing.T) {
	f := &fakeUSB{stream: [][]byte{
		bytes.Join([][]byte{block(100e6, 1), block(105e6, 2)}, nil),
		block(100e6, 3),
	}}
	d := &Device{usb: f, API: 0x0107}
	s := StandardSweep(100, 120)
	var freqs []uint64
	err := d.Sweep(context.Background(), time.Second, s, func(b SweepBlock) {
		freqs = append(freqs, b.FreqHz)
		if b.CenterHz != b.FreqHz+SweepOffsetHz {
			t.Errorf("block at %d centred on %d", b.FreqHz, b.CenterHz)
		}
	})
	if !errors.Is(err, usb.ErrStall) {
		t.Errorf("Sweep returned %v, want the stream's error", err)
	}
	if want := []uint64{100e6, 105e6, 100e6}; !reflect.DeepEqual(freqs, want) {
		t.Errorf("blocks at %v, want %v", freqs, want)
	}
	if f.bufSize != TransferSize {
		t.Errorf("transfers of %d bytes, want %d", f.bufSize, TransferSize)
	}

	// Off, set up, start sweeping; and off again afterwards.
	_, _, data := s.request()
	want := []fakeRequest{
		{reqOut, reqSetTransceiverMode, modeOff, 0, []byte{}},
		{reqOut, reqInitSweep, 0x4000, 0, data},
		{reqOut, reqSetTransceiverMode, modeSweep, 0, []byte{}},
		{reqOut, reqSetTransceiverMode, modeOff, 0, []byte{}},
	}
	for i := range f.requests {
		if f.requests[i].data == nil {
			f.requests[i].data = []byte{}
		}
	}
	if !reflect.DeepEqual(f.requests, want) {
		t.Errorf("requests %+v\nwant     %+v", f.requests, want)
	}
}

func TestSweepNeedsFirmware(t *testing.T) {
	f := &fakeUSB{}
	d := &Device{usb: f, API: 0x0102, Version: "2017.02.1"}
	err := d.Sweep(context.Background(), time.Second, StandardSweep(100, 120), func(SweepBlock) {})
	if err == nil || !strings.Contains(err.Error(), "too old") || !strings.Contains(err.Error(), "1.02") {
		t.Errorf("old firmware: %v", err)
	}
	if len(f.requests) != 0 {
		t.Errorf("old firmware was sent %d requests", len(f.requests))
	}
	// A host that does not report the version lets the device decide.
	d.API = 0
	if err := d.Sweep(context.Background(), time.Second, StandardSweep(100, 120), func(SweepBlock) {}); !errors.Is(err, usb.ErrStall) {
		t.Errorf("unknown firmware version: %v", err)
	}
}

func TestSetFreq(t *testing.T) {
	f := &fakeUSB{}
	d := &Device{usb: f}
	if err := d.SetFreq(2412500000); err != nil {
		t.Fatal(err)
	}
	want := []byte{0x6c, 0x09, 0, 0, 0x20, 0xa1, 0x07, 0} // 2412 MHz, 500,000 Hz
	if r := f.requests[0]; r.request != reqSetFreq || !bytes.Equal(r.data, want) {
		t.Errorf("request %d with % x, want %d with % x", r.request, r.data, reqSetFreq, want)
	}
}

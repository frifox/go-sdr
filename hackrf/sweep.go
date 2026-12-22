package hackrf

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"time"
)

// Sweep mode: the firmware retunes by itself, as fast as the radio can, and
// sends one block of samples from every tuning, each labelled with its
// frequency. A HackRF One covers about 8 GHz a second this way.
const (
	// BlockSize is the length of a sweep block on the wire: a 10-byte
	// header and SamplesPerBlock samples.
	BlockSize = 16384
	// SamplesPerBlock is the number of I/Q samples in a sweep block.
	SamplesPerBlock = (BlockSize - sweepHeader) / 2
	// MaxSweepRanges is how many frequency ranges one sweep can visit.
	MaxSweepRanges = 10

	// SweepRate, SweepFilterHz, SweepStepHz and SweepOffsetHz are the
	// arrangement the hackrf_sweep tool uses, and the one StandardSweep
	// returns: see StandardSweep.
	SweepRate     = 20_000_000
	SweepFilterHz = 15_000_000
	SweepStepHz   = 20_000_000
	SweepOffsetHz = 7_500_000

	sweepHeader = 10
	// sweepAPI is the USB API version whose firmware has sweep mode as it
	// is driven here.
	sweepAPI = 0x0104
	// maxSweepMHz is where the firmware's tuning ends.
	maxSweepMHz = 7250
)

// SweepStyle is how the firmware steps through a range.
type SweepStyle uint8

const (
	// Linear adds StepHz at every tuning.
	Linear SweepStyle = iota
	// Interleaved advances by a quarter of StepHz and by three quarters in
	// turn, so that the parts of a capture that are no good (the DC spike in
	// the middle, the filter's skirts at the edges) are covered by the good
	// parts of its neighbour.
	Interleaved
)

// SweepRange is one stretch of spectrum to sweep, in whole MHz.
type SweepRange struct {
	StartMHz, StopMHz uint16
}

// Sweep describes a sweep. The sample rate, baseband filter and gains are
// those of the last Configure.
type Sweep struct {
	// Ranges are visited in order, round and round: 1 to MaxSweepRanges.
	Ranges []SweepRange
	// Blocks is the number of blocks captured at each tuning; 0 means 1.
	// The firmware drops samples between any two blocks (see Sweep), so
	// more blocks lengthen a tuning by more than their own duration.
	Blocks int
	// StepHz is the distance between tunings (between pairs of tunings when
	// Interleaved).
	StepHz uint32
	// OffsetHz is added to a tuning's frequency to give what the radio is
	// really tuned to: see SweepBlock.
	OffsetHz uint32
	Style    SweepStyle
}

// StandardSweep returns the sweep the hackrf_sweep tool runs over startMHz
// to stopMHz, for a device configured with SweepRate and SweepFilterHz. The
// stop is moved up to make the range a whole number of 20 MHz steps.
//
// Each block then holds two clean 5 MHz slices: FreqHz to FreqHz + 5 MHz,
// and FreqHz + 10 MHz to FreqHz + 15 MHz (2.5 to 7.5 MHz either side of
// where the radio was tuned). Tunings alternate between steps of 5 and
// 15 MHz, which lays those slices end to end over the whole range.
func StandardSweep(startMHz, stopMHz uint16) Sweep {
	const stepMHz = SweepStepHz / 1_000_000
	if stopMHz > startMHz {
		steps := 1 + (uint32(stopMHz)-uint32(startMHz)-1)/stepMHz
		if stop := uint32(startMHz) + steps*stepMHz; stop <= 0xffff {
			stopMHz = uint16(stop)
		}
	}
	return Sweep{
		Ranges:   []SweepRange{{startMHz, stopMHz}},
		Blocks:   1,
		StepHz:   SweepStepHz,
		OffsetHz: SweepOffsetHz,
		Style:    Interleaved,
	}
}

func (s Sweep) blocks() int {
	if s.Blocks == 0 {
		return 1
	}
	return s.Blocks
}

func (s Sweep) check() error {
	if n := len(s.Ranges); n < 1 || n > MaxSweepRanges {
		return fmt.Errorf("hackrf: a sweep takes 1 to %d ranges, not %d", MaxSweepRanges, n)
	}
	for _, r := range s.Ranges {
		if r.StartMHz >= r.StopMHz {
			return fmt.Errorf("hackrf: sweep range %d-%d MHz is empty", r.StartMHz, r.StopMHz)
		}
		if r.StopMHz > maxSweepMHz {
			return fmt.Errorf("hackrf: sweep range %d-%d MHz ends above %d MHz", r.StartMHz, r.StopMHz, maxSweepMHz)
		}
	}
	if b := s.blocks(); b < 1 || b > 0xffffffff/BlockSize {
		return fmt.Errorf("hackrf: %d blocks per sweep tuning is out of range", s.Blocks)
	}
	if s.Style > Interleaved {
		return fmt.Errorf("hackrf: unknown sweep style %d", s.Style)
	}
	min := uint32(1)
	if s.Style == Interleaved {
		min = 4 // it moves by quarters of the step
	}
	if s.StepHz < min {
		return fmt.Errorf("hackrf: sweep step of %d Hz is too small", s.StepHz)
	}
	return nil
}

// request returns the INIT_SWEEP control request for s: the bytes captured
// per tuning go in the value and index fields, the rest in the data.
func (s Sweep) request() (value, index uint16, data []byte) {
	numBytes := uint32(s.blocks()) * BlockSize
	data = make([]byte, 9+4*len(s.Ranges))
	binary.LittleEndian.PutUint32(data[0:], s.StepHz)
	binary.LittleEndian.PutUint32(data[4:], s.OffsetHz)
	data[8] = uint8(s.Style)
	for i, r := range s.Ranges {
		binary.LittleEndian.PutUint16(data[9+4*i:], r.StartMHz)
		binary.LittleEndian.PutUint16(data[11+4*i:], r.StopMHz)
	}
	return uint16(numBytes), uint16(numBytes >> 16), data
}

// Tunings returns the frequencies of one pass through the ranges, in the
// order the firmware visits them and as it labels their blocks (SweepBlock's
// FreqHz). It returns nil for a sweep the device would refuse.
func (s Sweep) Tunings() []uint64 {
	if s.check() != nil {
		return nil
	}
	const mhz = 1_000_000
	step := uint64(s.StepHz)
	rng, odd := 0, true
	freq := uint64(s.Ranges[0].StartMHz) * mhz
	out := []uint64{freq}
	for {
		last := freq+step >= uint64(s.Ranges[rng].StopMHz)*mhz
		switch {
		case last && (s.Style == Linear || !odd):
			rng = (rng + 1) % len(s.Ranges)
			if rng == 0 {
				return out
			}
			freq = uint64(s.Ranges[rng].StartMHz) * mhz
		case s.Style == Linear:
			freq += step
		case odd:
			freq += step / 4
		default:
			freq += 3 * step / 4
		}
		odd = !odd
		out = append(out, freq)
	}
}

// SweepBlock is the capture of one tuning.
type SweepBlock struct {
	// FreqHz is the frequency the firmware labels the block with: where the
	// sweep stood, from the start of a range upward in steps.
	FreqHz uint64
	// CenterHz is what the radio was tuned to, and so what the samples are
	// centred on: FreqHz plus the sweep's OffsetHz.
	CenterHz uint64
	// IQ holds SamplesPerBlock samples, interleaved int8 I/Q. It is only
	// valid during the call.
	IQ []byte
}

// sweepParser cuts the bulk stream into blocks. Transfers are a whole number
// of blocks in practice; a partial one is carried over all the same.
type sweepParser struct {
	offset uint64
	fn     func(SweepBlock)
	carry  []byte
	// skipped counts blocks that did not start with the firmware's mark.
	skipped int
}

func (p *sweepParser) feed(b []byte) {
	if len(p.carry) > 0 {
		n := BlockSize - len(p.carry)
		if n > len(b) {
			n = len(b)
		}
		p.carry = append(p.carry, b[:n]...)
		b = b[n:]
		if len(p.carry) < BlockSize {
			return
		}
		p.block(p.carry)
		p.carry = p.carry[:0]
	}
	for ; len(b) >= BlockSize; b = b[BlockSize:] {
		p.block(b[:BlockSize])
	}
	p.carry = append(p.carry, b...)
}

func (p *sweepParser) block(b []byte) {
	if b[0] != 0x7f || b[1] != 0x7f {
		p.skipped++
		return
	}
	freq := binary.LittleEndian.Uint64(b[2:])
	p.fn(SweepBlock{FreqHz: freq, CenterHz: freq + p.offset, IQ: b[sweepHeader:]})
}

// Sweep runs s and passes every block to fn, in order, until ctx is
// cancelled, the device fails, or no blocks arrive for stall. It always
// returns a non-nil error. The device must not be streaming, and should have
// been given its sample rate, filter and gains with Configure; the frequency
// Configure set is lost.
//
// Blocks arrive in bursts of sixteen (one USB transfer), about 50 bursts a
// second. Between any two blocks the firmware drops samples while the radio
// settles: two blocks' worth on a HackRF One, one on a HackRF Pro. At 20 Msps
// a One so spends 1.23 ms on a tuning of one block.
func (d *Device) Sweep(ctx context.Context, stall time.Duration, s Sweep, fn func(SweepBlock)) error {
	if err := s.check(); err != nil {
		return err
	}
	if d.gateware != GatewareStandard {
		return errors.New("hackrf: sweeping needs the standard gateware; configure without Extended")
	}
	if d.API != 0 && d.API < sweepAPI {
		return fmt.Errorf("hackrf: firmware %s (USB API %x.%02x) is too old to sweep; %x.%02x is needed",
			d.Version, d.API>>8, d.API&0xff, sweepAPI>>8, sweepAPI&0xff)
	}
	if err := d.out(reqSetTransceiverMode, modeOff, 0, nil); err != nil {
		return fmt.Errorf("hackrf: transceiver off: %w", err)
	}
	value, index, data := s.request()
	if err := d.out(reqInitSweep, value, index, data); err != nil {
		return fmt.Errorf("hackrf: set up sweep: %w", err)
	}
	if err := d.out(reqSetTransceiverMode, modeSweep, 0, nil); err != nil {
		return fmt.Errorf("hackrf: start sweep: %w", err)
	}
	p := &sweepParser{offset: uint64(s.OffsetHz), fn: fn}
	err := d.usb.ReadStream(ctx, rxEndpoint, TransferSize, transferCount, stall, p.feed)
	// Best effort: leave the radio idle. Fails harmlessly if the device is gone.
	d.out(reqSetTransceiverMode, modeOff, 0, nil)
	if err == nil {
		err = errors.New("hackrf: stream ended")
	}
	return err
}

package hackrf

import (
	"errors"
	"fmt"
)

// A HackRF Pro has an FPGA where a HackRF One has fixed logic, and what is
// loaded into it (its gateware) decides the form of the samples. It starts
// with the standard gateware, which behaves as a HackRF One does: 8-bit
// samples. The extended-precision gateware trades sample rate for depth: it
// reduces the converter's rate by 16 or 32 and delivers the 12 bits that
// gains, each in 16.
//
// Nothing in this file has run on a HackRF Pro: it follows the firmware and
// gateware sources (greatscottgadgets/hackrf, December 2026), and is tested
// against a made-up device that keeps registers as the firmware does.
// TestHardwareExtended is the first thing to run with one attached.

// Gateware is one of the FPGA configurations a HackRF Pro's firmware carries,
// numbered as the firmware numbers them.
type Gateware uint8

const (
	// GatewareStandard is what the Pro starts with: 8-bit samples at up to
	// 20 Msps, as a HackRF One.
	GatewareStandard Gateware = iota
	// GatewareHalfPrecision delivers 4-bit samples at up to 40 Msps.
	GatewareHalfPrecision
	// GatewareExtendedRX receives 12-bit samples, each in 16 bits, at a
	// sixteenth or less of the converter's rate.
	GatewareExtendedRX
	// GatewareExtendedTX is its counterpart for transmitting.
	GatewareExtendedTX
)

const (
	boardPro = 5 // "Praline"
	// proAPI is the USB API version from which the firmware takes the
	// requests below.
	proAPI = 0x0109

	reqFPGAWriteReg   = 49
	reqFPGAReadReg    = 50
	reqSetFPGAGateway = 54

	// The gateware's registers, the same in the standard and the
	// extended-precision receive gateware.
	fpgaCtrl     = 1 // bit 0: DC blocker
	fpgaRxDecim  = 2 // the converter's rate is reduced by 2 to this power
	fpgaRxPhase  = 3 // the digital mixer's step: the firmware's quarter-rate shift
	fpgaRegsSave = 6 // the standard gateware has registers 1 to 6

	// The extended-precision gateware reduces by 16 at least; the firmware
	// asks for 32 at most, and for less than 16 above 2.5 Msps, which the
	// gateware does not do: so that is as fast as this mode goes.
	extendedMinDecim = 4
	// ExtendedMinRate and ExtendedMaxRate bound the sample rate with
	// Config.Extended.
	ExtendedMinRate = 200_000
	ExtendedMaxRate = 2_500_000
	// ExtendedFullScale is the largest sample value in extended precision:
	// samples are 12 bits, sign-extended to 16.
	ExtendedFullScale = 2047
)

// IsPro reports whether the device is a HackRF Pro.
func (d *Device) IsPro() bool { return d.BoardID == boardPro }

// SampleBytes returns the size of one I/Q sample in the stream as the
// device is configured: 2 (signed 8-bit I, then Q) or, with Config.Extended,
// 4 (signed 16-bit little-endian I, then Q, of which 12 bits are used).
func (d *Device) SampleBytes() int {
	if d.gateware == GatewareExtendedRX {
		return 4
	}
	return 2
}

func (d *Device) needPro(what string) error {
	if !d.IsPro() {
		return fmt.Errorf("hackrf: %s needs a HackRF Pro; this is a %s", what, d.BoardName())
	}
	if d.API != 0 && d.API < proAPI {
		return fmt.Errorf("hackrf: %s needs firmware with USB API %x.%02x; this has %x.%02x",
			what, proAPI>>8, proAPI&0xff, d.API>>8, d.API&0xff)
	}
	return nil
}

// FPGARegister reads a register of the gateware loaded in a HackRF Pro.
func (d *Device) FPGARegister(reg uint8) (uint8, error) {
	var v [1]byte
	n, err := d.usb.Control(reqIn, reqFPGAReadReg, 0, uint16(reg), v[:], ctrlTimeout)
	if err == nil && n != 1 {
		err = errors.New("short answer")
	}
	if err != nil {
		return 0, fmt.Errorf("hackrf: read gateware register %d: %w", reg, err)
	}
	return v[0], nil
}

// SetFPGARegister writes a register of the gateware loaded in a HackRF Pro.
func (d *Device) SetFPGARegister(reg, value uint8) error {
	if err := d.out(reqFPGAWriteReg, uint16(value), uint16(reg), nil); err != nil {
		return fmt.Errorf("hackrf: write gateware register %d: %w", reg, err)
	}
	return nil
}

// SetGateware loads a gateware into a HackRF Pro's FPGA and does nothing
// else: the new gateware starts with its own settings, not the ones the
// firmware had given the last. Configure is the way to change precision and
// end up with a radio that is set up; this is for a device left in another
// gateware by a program that did not put it back, and for experiments.
func (d *Device) SetGateware(g Gateware) error {
	if err := d.needPro("changing the gateware"); err != nil {
		return err
	}
	if err := d.out(reqSetFPGAGateway, uint16(g), 0, nil); err != nil {
		return fmt.Errorf("hackrf: load gateware %d: %w", g, err)
	}
	d.gateware = g
	return nil
}

// switchGateware loads a gateware and gives it the settings the one before
// it had. The firmware remembers what it last wrote to each register and
// does not write a value again that it believes is there, but a gateware
// just loaded has its own starting values: without this the firmware and
// the FPGA would disagree about the decimation (and so the sample rate) and
// about the mixer's shift (and so the frequency) until either next changed.
func (d *Device) switchGateware(g Gateware) error {
	var regs [fpgaRegsSave + 1]uint8
	// The receive gateware has registers 1 to 3; the others the standard
	// one has are kept from before the first switch.
	last := uint8(fpgaRxPhase)
	if d.gateware == GatewareStandard {
		last = fpgaRegsSave
	}
	for r := uint8(1); r <= last; r++ {
		v, err := d.FPGARegister(r)
		if err != nil {
			return err
		}
		regs[r] = v
	}
	if d.gateware == GatewareStandard {
		d.saved = regs
	} else {
		copy(regs[fpgaRxPhase+1:], d.saved[fpgaRxPhase+1:])
	}
	if g == GatewareExtendedRX && regs[fpgaRxDecim]&7 < extendedMinDecim {
		return fmt.Errorf("hackrf: the firmware reduces the converter's rate by %d at this sample rate; extended precision needs 16 or more",
			1<<(regs[fpgaRxDecim]&7))
	}
	if err := d.SetGateware(g); err != nil {
		return err
	}
	last = fpgaRxPhase
	if g == GatewareStandard {
		last = fpgaRegsSave
	}
	for r := uint8(1); r <= last; r++ {
		if err := d.SetFPGARegister(r, regs[r]); err != nil {
			return err
		}
	}
	// The decimation decides the sample rate: make sure it took.
	if got, err := d.FPGARegister(fpgaRxDecim); err != nil {
		return err
	} else if got&7 != regs[fpgaRxDecim]&7 {
		return fmt.Errorf("hackrf: the gateware reduces by %d, not by the %d set", 1<<(got&7), 1<<(regs[fpgaRxDecim]&7))
	}
	return nil
}

// checkExtended validates a configuration that asks for extended precision.
func (d *Device) checkExtended(c Config) error {
	if err := d.needPro("extended precision"); err != nil {
		return err
	}
	if c.SampleRate < ExtendedMinRate || c.SampleRate > ExtendedMaxRate {
		return fmt.Errorf("hackrf: extended precision takes sample rates of %.1f to %.1f Msps, not %.3f",
			ExtendedMinRate/1e6, ExtendedMaxRate/1e6, float64(c.SampleRate)/1e6)
	}
	return nil
}

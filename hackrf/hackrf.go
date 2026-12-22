// Package hackrf drives a HackRF One as a receiver, speaking the firmware's
// USB vendor protocol directly (no libhackrf).
package hackrf

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"strings"
	"time"

	"github.com/frifox/go-sdr/usb"
)

const (
	vendorID = 0x1d50

	// rxEndpoint is the bulk IN endpoint carrying interleaved int8 I/Q samples.
	rxEndpoint = 0x81

	// TransferSize and transferCount mirror libhackrf: 4 x 256 KiB queued.
	TransferSize  = 262144
	transferCount = 4

	ctrlTimeout = time.Second

	reqOut = 0x40 // host-to-device | vendor | device
	reqIn  = 0xC0 // device-to-host | vendor | device
)

var productIDs = []uint16{
	0x6089, // HackRF One
	0x604b, // Jawbreaker
	0xcc15, // rad1o
}

// Firmware vendor requests.
const (
	reqSetTransceiverMode  = 1
	reqSampleRateSet       = 6
	reqBasebandFilterBWSet = 7
	reqBoardIDRead         = 14
	reqVersionStringRead   = 15
	reqSetFreq             = 16
	reqAmpEnable           = 17
	reqSetLNAGain          = 19
	reqSetVGAGain          = 20
	reqAntennaEnable       = 23
	reqInitSweep           = 26
	reqReset               = 30
)

const (
	modeOff     = 0
	modeReceive = 1
	modeSweep   = 5
)

// basebandFilters are the MAX2837 baseband filter bandwidths, in Hz.
var basebandFilters = []uint32{
	1750000, 2500000, 3500000, 5000000, 5500000, 6000000, 7000000, 8000000,
	9000000, 10000000, 12000000, 14000000, 15000000, 20000000, 24000000, 28000000,
}

// FilterAtMost returns the widest baseband filter setting not exceeding hz.
func FilterAtMost(hz uint32) uint32 {
	best := basebandFilters[0]
	for _, f := range basebandFilters {
		if f <= hz {
			best = f
		}
	}
	return best
}

func validFilter(hz uint32) bool {
	for _, f := range basebandFilters {
		if f == hz {
			return true
		}
	}
	return false
}

// Config is the receive configuration applied by Configure.
type Config struct {
	FreqHz     uint64
	SampleRate uint32
	// BasebandFilterHz of 0 picks the widest filter not exceeding the sample rate.
	BasebandFilterHz uint32
	LNAGain          int  // RF/IF gain, 0..40 dB in 8 dB steps
	VGAGain          int  // baseband gain, 0..62 dB in 2 dB steps
	Amp              bool // +14 dB front-end amplifier
	BiasTee          bool // antenna port power
	// Extended asks a HackRF Pro for its extended precision: 12-bit samples,
	// each in 16 bits (see Device.SampleBytes), at ExtendedMinRate to
	// ExtendedMaxRate. Other devices refuse it.
	Extended bool
}

// Device is an open HackRF.
type Device struct {
	usb     usb.Device
	Serial  string
	BoardID uint8
	Version string
	// API is the firmware's USB API version, binary coded decimal (0x0107
	// is 1.07); zero where the host does not tell.
	API uint16

	// For a HackRF Pro: the gateware loaded, as far as this program knows,
	// and the standard gateware's registers from before it was replaced.
	gateware Gateware
	saved    [fpgaRegsSave + 1]uint8
}

// List returns the attached HackRF devices.
func List() ([]usb.DeviceInfo, error) {
	return usb.List(vendorID, productIDs...)
}

// BoardName names the hardware, from the board id the firmware reports.
func (d *Device) BoardName() string {
	switch d.BoardID {
	case 0:
		return "Jellybean"
	case 1:
		return "Jawbreaker"
	case 2:
		return "HackRF One"
	case 3:
		return "rad1o"
	case 4:
		return "HackRF One r9"
	case 5:
		return "HackRF Pro"
	}
	return fmt.Sprintf("board %d", d.BoardID)
}

// Open opens the first HackRF whose serial number ends with serial (any HackRF if empty).
func Open(serial string) (*Device, error) { return OpenProduct(serial, "") }

// OpenProduct is Open limited to units whose product name contains product.
// Of several matching units it takes the first that is not already open.
func OpenProduct(serial, product string) (*Device, error) {
	u, err := usb.OpenFree(vendorID, productIDs, serial, product)
	if err != nil {
		return nil, err
	}
	info := u.Info()
	d := &Device{usb: u, Serial: info.Serial, API: info.Release}

	var id [1]byte
	if _, err := u.Control(reqIn, reqBoardIDRead, 0, 0, id[:], ctrlTimeout); err != nil {
		u.Close()
		return nil, usb.AtPort(info, fmt.Errorf("hackrf: read board id: %w", err))
	}
	d.BoardID = id[0]

	ver := make([]byte, 255)
	n, err := u.Control(reqIn, reqVersionStringRead, 0, 0, ver, ctrlTimeout)
	if err != nil {
		u.Close()
		return nil, usb.AtPort(info, fmt.Errorf("hackrf: read firmware version: %w", err))
	}
	d.Version = strings.TrimRight(string(ver[:n]), "\x00")
	return d, nil
}

// Port returns the hub port the unit is on, in power_cycle's notation; empty
// where the host cannot tell.
func (d *Device) Port() string { return d.usb.Info().Port }

func (d *Device) out(request uint8, value, index uint16, data []byte) error {
	_, err := d.usb.Control(reqOut, request, value, index, data, ctrlTimeout)
	return err
}

// Configure applies the receive settings. The device must not be streaming.
func (d *Device) Configure(c Config) error {
	if c.Extended {
		if err := d.checkExtended(c); err != nil {
			return err
		}
	}
	// Make sure a previous (possibly crashed) session is not still streaming.
	if err := d.out(reqSetTransceiverMode, modeOff, 0, nil); err != nil {
		return fmt.Errorf("hackrf: transceiver off: %w", err)
	}
	// The radio is set up with the standard gateware loaded, which is the
	// one the firmware knows how to set up; extended precision takes over
	// its settings at the end.
	if d.gateware != GatewareStandard {
		if err := d.switchGateware(GatewareStandard); err != nil {
			return err
		}
	}

	var rate [8]byte
	binary.LittleEndian.PutUint32(rate[0:], c.SampleRate)
	binary.LittleEndian.PutUint32(rate[4:], 1) // divider
	if err := d.out(reqSampleRateSet, 0, 0, rate[:]); err != nil {
		return fmt.Errorf("hackrf: set sample rate: %w", err)
	}

	bw := c.BasebandFilterHz
	if bw == 0 {
		bw = FilterAtMost(c.SampleRate)
	}
	if !validFilter(bw) {
		return fmt.Errorf("hackrf: %d Hz is not a valid baseband filter bandwidth", bw)
	}
	if err := d.out(reqBasebandFilterBWSet, uint16(bw&0xffff), uint16(bw>>16), nil); err != nil {
		return fmt.Errorf("hackrf: set baseband filter: %w", err)
	}

	if err := d.SetFreq(c.FreqHz); err != nil {
		return err
	}

	if err := d.out(reqAmpEnable, b2u(c.Amp), 0, nil); err != nil {
		return fmt.Errorf("hackrf: set amp: %w", err)
	}
	if err := d.out(reqAntennaEnable, b2u(c.BiasTee), 0, nil); err != nil {
		return fmt.Errorf("hackrf: set bias tee: %w", err)
	}
	if err := d.setGain(reqSetLNAGain, c.LNAGain, 40, 8, "LNA"); err != nil {
		return err
	}
	if err := d.setGain(reqSetVGAGain, c.VGAGain, 62, 2, "VGA"); err != nil {
		return err
	}
	if c.Extended {
		return d.switchGateware(GatewareExtendedRX)
	}
	return nil
}

// SetFreq tunes the radio to hz. It may be called while Receive is running;
// the samples change over a millisecond or so later, at no marked point in
// the stream.
func (d *Device) SetFreq(hz uint64) error {
	var freq [8]byte
	binary.LittleEndian.PutUint32(freq[0:], uint32(hz/1e6))
	binary.LittleEndian.PutUint32(freq[4:], uint32(hz%1e6))
	if err := d.out(reqSetFreq, 0, 0, freq[:]); err != nil {
		return fmt.Errorf("hackrf: set frequency: %w", err)
	}
	return nil
}

// SetGains changes the amplifier and gain stages. It may be called while
// Receive is running; the change takes effect within a few milliseconds.
func (d *Device) SetGains(lna, vga int, amp bool) error {
	if err := d.out(reqAmpEnable, b2u(amp), 0, nil); err != nil {
		return fmt.Errorf("hackrf: set amp: %w", err)
	}
	if err := d.setGain(reqSetLNAGain, lna, 40, 8, "LNA"); err != nil {
		return err
	}
	return d.setGain(reqSetVGAGain, vga, 62, 2, "VGA")
}

func (d *Device) setGain(request uint8, gain, max, step int, name string) error {
	if gain < 0 || gain > max {
		return fmt.Errorf("hackrf: %s gain %d out of range 0..%d", name, gain, max)
	}
	gain -= gain % step
	var ok [1]byte
	n, err := d.usb.Control(reqIn, request, 0, uint16(gain), ok[:], ctrlTimeout)
	if err != nil {
		return fmt.Errorf("hackrf: set %s gain: %w", name, err)
	}
	if n != 1 || ok[0] == 0 {
		return fmt.Errorf("hackrf: device rejected %s gain %d", name, gain)
	}
	return nil
}

func b2u(b bool) uint16 {
	if b {
		return 1
	}
	return 0
}

// Receive switches the radio to receive mode and passes every block of
// interleaved int8 I/Q samples to fn, in order, until ctx is cancelled, the
// device fails, or no samples arrive for stall. The slice is only valid during
// the call. Receive always returns a non-nil error.
func (d *Device) Receive(ctx context.Context, stall time.Duration, fn func([]byte)) error {
	if err := d.out(reqSetTransceiverMode, modeReceive, 0, nil); err != nil {
		return fmt.Errorf("hackrf: start receive: %w", err)
	}
	err := d.usb.ReadStream(ctx, rxEndpoint, TransferSize, transferCount, stall, fn)
	// Best effort: leave the radio idle. Fails harmlessly if the device is gone.
	d.out(reqSetTransceiverMode, modeOff, 0, nil)
	if err == nil {
		err = errors.New("hackrf: stream ended")
	}
	return err
}

// Reset asks the host to reset the device at the USB level.
func (d *Device) Reset() error { return d.usb.Reset() }

// Reboot tells the firmware to restart, as if the RESET button were pressed.
// The device drops off the bus and re-enumerates; this handle is dead afterwards.
// It may be called while Receive is running.
func (d *Device) Reboot() error {
	if err := d.out(reqReset, 0, 0, nil); err != nil {
		return fmt.Errorf("hackrf: reboot: %w", err)
	}
	return nil
}

// Close releases the device, a HackRF Pro in the gateware it started with.
func (d *Device) Close() error {
	if d.gateware != GatewareStandard {
		d.switchGateware(GatewareStandard) // best effort: the device may be gone
	}
	return d.usb.Close()
}

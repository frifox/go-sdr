// Package rtlsdr drives RTL2832U based receivers ("RTL-SDR" dongles) with a
// Rafael Micro R820T/R820T2 or R828D tuner, speaking the chip's USB vendor
// protocol directly (no librtlsdr, no rtl_tcp).
//
// The register sequences follow the behaviour of librtlsdr (osmocom,
// GPL-2.0-or-later), from which the knowledge of these otherwise undocumented
// chips comes.
package rtlsdr

import (
	"context"
	"errors"
	"fmt"
	"sync"
	"time"

	"github.com/frifox/go-sdr/usb"
)

const (
	vendorID = 0x0bda // Realtek

	rxEndpoint = 0x81

	// Sixteen 64 KiB transfers queued: at 2.1 Msps one transfer is 16 ms of
	// signal, so timestamps stay tight and a late host costs little.
	transferSize  = 65536
	transferCount = 16

	ctrlTimeout = 300 * time.Millisecond

	ctrlOut = 0x40 // host-to-device | vendor | device
	ctrlIn  = 0xC0 // device-to-host | vendor | device

	// xtalHz is the RTL2832U reference crystal, also feeding the tuner on
	// R820T and RTL-SDR Blog V4 sticks.
	xtalHz = 28_800_000
	// r828dXtalHz is the separate tuner crystal of ordinary R828D sticks.
	r828dXtalHz = 16_000_000

	// defaultIFHz is the R82xx intermediate frequency before a bandwidth is set.
	defaultIFHz = 3_570_000
)

// The generic RTL2832U product ids; nearly every SDR dongle uses one of them.
var productIDs = []uint16{0x2832, 0x2838}

// Register blocks addressed through the index field of a control transfer.
const (
	blockDemod = 0
	blockUSB   = 1
	blockSys   = 2
	blockI2C   = 6
)

// USB and system block registers.
const (
	usbSysCtl    = 0x2000
	usbEPACtl    = 0x2148
	usbEPAMaxPkt = 0x2158

	sysDemodCtl  = 0x3000
	sysGPO       = 0x3001
	sysGPOE      = 0x3003
	sysGPD       = 0x3004
	sysDemodCtl1 = 0x300b
)

// firDefault is the RTL2832U's decimation filter: eight 8-bit then eight
// 12-bit signed coefficients, the first half of a symmetric 32-tap filter.
var firDefault = [16]int{
	-54, -36, -41, -40, -32, -14, 14, 53,
	101, 156, 215, 273, 327, 372, 404, 421,
}

// Gain is a tuner gain setting. The LNA and mixer are either left to the
// tuner's own AGC (Auto) or fixed at the steps adding up to TenthDB. Behind
// them sits the IF amplifier (VGA), always fixed: step 0 to 15, 3.5 dB each
// from -12 dB. VGA 0 with HasVGA unset means the usual choice, step 11
// (26.5 dB) with AGC and step 8 (16.3 dB) with a fixed gain.
type Gain struct {
	Auto    bool
	TenthDB int
	HasVGA  bool
	VGA     int
}

func (g Gain) vgaStep() uint8 {
	switch {
	case g.HasVGA:
		return uint8(g.VGA)
	case g.Auto:
		return 0x0b
	}
	return 0x08
}

func (g Gain) String() string {
	s := "auto"
	if !g.Auto {
		s = fmt.Sprintf("%.1f dB", float64(g.TenthDB)/10)
	}
	if g.HasVGA {
		s += fmt.Sprintf(" vga %d", g.VGA)
	}
	return s
}

// Config is the receive configuration applied by Configure.
type Config struct {
	FreqHz     uint32
	SampleRate uint32
	Gain       Gain
	PPM        int  // crystal error, parts per million
	BiasTee    bool // antenna port power (RTL-SDR Blog sticks)
}

// Device is an open RTL-SDR.
type Device struct {
	usb     usb.Device
	Serial  string
	Product string
	// BlogV4 marks an RTL-SDR Blog V4: an R828D clocked from the 28.8 MHz
	// crystal, with three switched inputs and an HF upconverter.
	BlogV4 bool

	// mu serialises everything that talks to the tuner: a gain change made
	// while receiving must not interleave with Close.
	mu    sync.Mutex
	tuner *r82xx
	cfg   Config
	rate  uint32 // actual sample rate after rounding to what the chip can do
}

// List returns the attached RTL2832U devices.
func List() ([]usb.DeviceInfo, error) {
	return usb.List(vendorID, productIDs...)
}

// Open opens the first RTL-SDR whose serial number ends with serial (any if
// empty), powers up its demodulator and initialises the tuner.
func Open(serial string) (*Device, error) { return OpenProduct(serial, "") }

// OpenProduct is Open limited to dongles whose product name contains product.
// Of several matching dongles it takes the first that is not already open.
func OpenProduct(serial, product string) (*Device, error) {
	u, err := usb.OpenFree(vendorID, productIDs, serial, product)
	if err != nil {
		return nil, err
	}
	info := u.Info()
	d := &Device{usb: u, Serial: info.Serial, Product: info.Product, BlogV4: info.Product == "Blog V4"}
	if err := d.init(); err != nil {
		u.Close()
		return nil, usb.AtPort(info, err)
	}
	return d, nil
}

// Port returns the hub port the dongle is on, in power_cycle's notation;
// empty where the host cannot tell.
func (d *Device) Port() string { return d.usb.Info().Port }

// Location returns the dongle's position on the bus, readable and stable
// while it stays plugged in.
func (d *Device) Location() string { return d.usb.Info().Location }

// Config returns the settings in effect: those of the last Configure, with
// any gain set since.
func (d *Device) Config() Config {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.cfg
}

func (d *Device) init() error {
	err := d.writeReg(blockUSB, usbSysCtl, 0x09, 1)
	if errors.Is(err, usb.ErrTimeout) {
		time.Sleep(50 * time.Millisecond)
		err = d.writeReg(blockUSB, usbSysCtl, 0x09, 1)
	}
	// No answer at all, twice: the chip's control side has stopped (it can
	// do that while still delivering samples). Only cutting its power brings
	// it back; a reset would just make it drop off the bus.
	if errors.Is(err, usb.ErrTimeout) {
		return fmt.Errorf("rtlsdr: %w (%v)", usb.ErrUnresponsive, err)
	}
	// A first write that fails otherwise means the chip is in a bad state,
	// typically left there by a process that died while streaming. Reset it;
	// the handle does not survive that on every host, so the caller has to
	// open again.
	if err != nil {
		if errors.Is(err, usb.ErrDisconnected) {
			return err
		}
		if rerr := d.usb.Reset(); rerr != nil {
			return fmt.Errorf("rtlsdr: device does not respond (%v) and could not be reset: %w", err, rerr)
		}
		return fmt.Errorf("rtlsdr: device did not respond (%w); it has been reset", err)
	}
	if err := d.initBaseband(); err != nil {
		return fmt.Errorf("rtlsdr: baseband init: %w", err)
	}

	if err := d.openGate(); err != nil {
		return err
	}
	defer d.closeGate()

	t := &r82xx{dev: d, xtal: xtalHz}
	switch {
	case d.probe(r820tAddr, 0x00) == r82xxID:
		t.addr, t.chip = r820tAddr, chipR820T
	case d.probe(r828dAddr, 0x00) == r82xxID:
		t.addr, t.chip, t.blogV4 = r828dAddr, chipR828D, d.BlogV4
		if !d.BlogV4 {
			t.xtal = r828dXtalHz
		}
	default:
		name := "unknown"
		switch {
		case d.probe(0xc8, 0x02) == 0x40:
			name = "Elonics E4000"
		case d.probe(0xc6, 0x00) == 0xa3:
			name = "Fitipower FC0013"
		case d.probe(0xc6, 0x00) == 0xa1:
			name = "Fitipower FC0012"
		}
		return fmt.Errorf("rtlsdr: tuner %s is not supported (R820T, R820T2 and R828D are)", name)
	}
	d.tuner = t

	// The R82xx is a low-IF tuner feeding only the in-phase ADC: leave
	// zero-IF mode, take the I input alone, shift by the IF digitally and
	// undo the tuner's spectrum inversion.
	if err := d.demodWrite(1, 0xb1, 0x1a, 1); err != nil {
		return err
	}
	if err := d.demodWrite(0, 0x08, 0x4d, 1); err != nil {
		return err
	}
	if err := d.setIF(defaultIFHz); err != nil {
		return err
	}
	if err := d.demodWrite(1, 0x15, 0x01, 1); err != nil {
		return err
	}
	if err := t.init(); err != nil {
		return fmt.Errorf("rtlsdr: tuner init: %w", err)
	}
	return nil
}

// TunerName names the detected tuner.
func (d *Device) TunerName() string {
	switch {
	case d.tuner == nil:
		return "none"
	case d.tuner.chip == chipR828D && d.BlogV4:
		return "R828D (RTL-SDR Blog V4)"
	case d.tuner.chip == chipR828D:
		return "R828D"
	default:
		return "R820T"
	}
}

// SampleRate returns the exact rate the device was set to.
func (d *Device) SampleRate() uint32 { return d.rate }

// --- register access ---

func (d *Device) writeArray(block uint8, addr uint16, data []byte) error {
	_, err := d.usb.Control(ctrlOut, 0, addr, uint16(block)<<8|0x10, data, ctrlTimeout)
	return err
}

func (d *Device) readArray(block uint8, addr uint16, data []byte) error {
	n, err := d.usb.Control(ctrlIn, 0, addr, uint16(block)<<8, data, ctrlTimeout)
	if err == nil && n != len(data) {
		err = fmt.Errorf("rtlsdr: short read (%d of %d bytes)", n, len(data))
	}
	return err
}

// writeReg writes a 1- or 2-byte register (big endian) in the USB or system block.
func (d *Device) writeReg(block uint8, addr, val uint16, n int) error {
	data := []byte{byte(val)}
	if n == 2 {
		data = []byte{byte(val >> 8), byte(val)}
	}
	return d.writeArray(block, addr, data)
}

func (d *Device) readReg(block uint8, addr uint16) (uint8, error) {
	var data [1]byte
	err := d.readArray(block, addr, data[:])
	return data[0], err
}

// demodWrite writes a demodulator register; they are addressed by page.
func (d *Device) demodWrite(page uint8, addr uint16, val uint16, n int) error {
	data := []byte{byte(val)}
	if n == 2 {
		data = []byte{byte(val >> 8), byte(val)}
	}
	if _, err := d.usb.Control(ctrlOut, 0, addr<<8|0x20, 0x10|uint16(page), data, ctrlTimeout); err != nil {
		return err
	}
	// The chip latches the write on the next read.
	d.demodRead(0x0a, 0x01)
	return nil
}

func (d *Device) demodRead(page uint8, addr uint16) (uint8, error) {
	var data [1]byte
	_, err := d.usb.Control(ctrlIn, 0, addr<<8|0x20, uint16(page), data[:], ctrlTimeout)
	return data[0], err
}

// openGate connects the tuner's I2C bus (the chip's "I2C repeater"), and
// closeGate isolates it again. Exactly as librtlsdr does, the bus is
// connected immediately before every tuner operation, the operation follows
// without a pause, and the bus is disconnected straight after. Leaving it
// connected and coming back to it later (100 ms later, or even 5 ms) locked
// up the RTL2832U's control side within a few gain changes, where librtlsdr
// made 77 on the same dongle without trouble.
func (d *Device) openGate() error  { return d.demodWrite(1, 0x01, 0x18, 1) }
func (d *Device) closeGate() error { return d.demodWrite(1, 0x01, 0x10, 1) }

func (d *Device) i2cWrite(addr uint8, data []byte) error {
	return d.writeArray(blockI2C, uint16(addr), data)
}

func (d *Device) i2cRead(addr uint8, data []byte) error {
	return d.readArray(blockI2C, uint16(addr), data)
}

// probe reads one register of a possible tuner; 0xff+1 values cannot occur,
// so a failed read is reported as -1.
func (d *Device) probe(addr, reg uint8) int {
	if err := d.i2cWrite(addr, []byte{reg}); err != nil {
		return -1
	}
	var v [1]byte
	if err := d.i2cRead(addr, v[:]); err != nil {
		return -1
	}
	return int(v[0])
}

// --- RTL2832U ---

func (d *Device) initBaseband() error {
	var err error
	usbw := func(addr, val uint16, n int) {
		if err == nil {
			err = d.writeReg(blockUSB, addr, val, n)
		}
	}
	sysw := func(addr, val uint16) {
		if err == nil {
			err = d.writeReg(blockSys, addr, val, 1)
		}
	}
	dw := func(page uint8, addr, val uint16, n int) {
		if err == nil {
			err = d.demodWrite(page, addr, val, n)
		}
	}

	// USB endpoint setup.
	usbw(usbSysCtl, 0x09, 1)
	usbw(usbEPAMaxPkt, 0x0002, 2)
	usbw(usbEPACtl, 0x1002, 2)

	// Power on the demodulator and ADCs.
	sysw(sysDemodCtl1, 0x22)
	sysw(sysDemodCtl, 0xe8)

	// Soft reset.
	dw(1, 0x01, 0x14, 1)
	dw(1, 0x01, 0x10, 1)

	// No spectrum inversion, no adjacent channel rejection.
	dw(1, 0x15, 0x00, 1)
	dw(1, 0x16, 0x0000, 2)

	// Clear the DDC shift and IF frequency registers.
	for i := uint16(0); i < 6; i++ {
		dw(1, 0x16+i, 0x00, 1)
	}
	if err == nil {
		err = d.setFIR()
	}

	dw(0, 0x19, 0x05, 1) // SDR mode, digital AGC off
	dw(1, 0x93, 0xf0, 1) // FSM state-holding registers
	dw(1, 0x94, 0x0f, 1)
	dw(1, 0x11, 0x00, 1) // AGC off
	dw(1, 0x04, 0x00, 1) // RF and IF AGC loops off
	dw(0, 0x61, 0x60, 1) // PID filter off
	dw(0, 0x06, 0x80, 1) // default ADC I/Q datapath
	dw(1, 0xb1, 0x1b, 1) // zero-IF mode, DC cancellation, I/Q compensation
	dw(0, 0x0d, 0x83, 1) // no clock output on TP_CK0
	return err
}

func (d *Device) setFIR() error {
	var fir [20]byte
	for i := 0; i < 8; i++ {
		fir[i] = byte(int8(firDefault[i]))
	}
	// Pack the eight 12-bit coefficients into twelve bytes.
	for i := 0; i < 8; i += 2 {
		v0, v1 := firDefault[8+i], firDefault[8+i+1]
		fir[8+i*3/2] = byte(v0 >> 4)
		fir[8+i*3/2+1] = byte(v0<<4) | byte(v1>>8)&0x0f
		fir[8+i*3/2+2] = byte(v1)
	}
	for i, v := range fir {
		if err := d.demodWrite(1, 0x1c+uint16(i), uint16(v), 1); err != nil {
			return err
		}
	}
	return nil
}

// xtal returns a crystal frequency corrected by the configured ppm error.
func (d *Device) xtal(nominal uint32) uint32 {
	return uint32(float64(nominal) * (1 + float64(d.cfg.PPM)/1e6))
}

// setIF tells the demodulator's digital down-converter where the tuner put
// the wanted signal.
func (d *Device) setIF(hz uint32) error {
	v := int32(-(int64(hz) << 22) / int64(d.xtal(xtalHz)))
	if err := d.demodWrite(1, 0x19, uint16(v>>16)&0x3f, 1); err != nil {
		return err
	}
	if err := d.demodWrite(1, 0x1a, uint16(v>>8)&0xff, 1); err != nil {
		return err
	}
	return d.demodWrite(1, 0x1b, uint16(v)&0xff, 1)
}

// ValidRate reports whether the RTL2832U's resampler can produce rate.
func ValidRate(rate int) bool {
	return (rate > 225000 && rate <= 300000) || (rate > 900000 && rate <= 3200000)
}

// ExactRate returns the rate the chip will really produce when asked for rate.
func ExactRate(rate uint32) float64 {
	ratio := resampleRatio(rate)
	real := ratio | (ratio&0x08000000)<<1
	return float64(xtalHz) * (1 << 22) / float64(real)
}

func resampleRatio(rate uint32) uint32 {
	return uint32((uint64(xtalHz)<<22)/uint64(rate)) & 0x0ffffffc
}

func (d *Device) setSampleRate(rate uint32) error {
	if !ValidRate(int(rate)) {
		return fmt.Errorf("rtlsdr: sample rate %d Hz is outside 225001-300000 and 900001-3200000", rate)
	}
	ratio := uint32((uint64(d.xtal(xtalHz))<<22)/uint64(rate)) & 0x0ffffffc
	real := ratio | (ratio&0x08000000)<<1
	d.rate = uint32(float64(d.xtal(xtalHz)) * (1 << 22) / float64(real))

	// The tuner's IF filter follows the sample rate; that moves the IF.
	if err := d.openGate(); err != nil {
		return err
	}
	ifHz, err := d.tuner.setBandwidth(d.rate)
	d.closeGate()
	if err != nil {
		return err
	}
	if err := d.setIF(ifHz); err != nil {
		return err
	}

	if err := d.demodWrite(1, 0x9f, uint16(ratio>>16), 2); err != nil {
		return err
	}
	if err := d.demodWrite(1, 0xa1, uint16(ratio), 2); err != nil {
		return err
	}
	if err := d.setSampleCorrection(); err != nil {
		return err
	}
	// Soft reset so the new rate takes effect.
	if err := d.demodWrite(1, 0x01, 0x14, 1); err != nil {
		return err
	}
	return d.demodWrite(1, 0x01, 0x10, 1)
}

func (d *Device) setSampleCorrection() error {
	offs := int16(-d.cfg.PPM * (1 << 24) / 1000000)
	if err := d.demodWrite(1, 0x3f, uint16(offs)&0xff, 1); err != nil {
		return err
	}
	return d.demodWrite(1, 0x3e, uint16(offs>>8)&0x3f, 1)
}

func (d *Device) setCenterFreq(hz uint32) error {
	if err := d.openGate(); err != nil {
		return err
	}
	defer d.closeGate()
	return d.tuner.setFreq(hz)
}

func (d *Device) setGain(g Gain) error {
	if err := d.openGate(); err != nil {
		return err
	}
	defer d.closeGate()
	return d.tuner.setGain(!g.Auto, g.TenthDB, g.vgaStep())
}

// setGPIO drives one of the RTL2832U's GPIO pins as an output.
func (d *Device) setGPIO(pin uint, on bool) error {
	bit := uint8(1) << pin
	v, err := d.readReg(blockSys, sysGPD)
	if err != nil {
		return err
	}
	if err = d.writeReg(blockSys, sysGPD, uint16(v&^bit), 1); err != nil {
		return err
	}
	if v, err = d.readReg(blockSys, sysGPOE); err != nil {
		return err
	}
	if err = d.writeReg(blockSys, sysGPOE, uint16(v|bit), 1); err != nil {
		return err
	}
	if v, err = d.readReg(blockSys, sysGPO); err != nil {
		return err
	}
	if on {
		v |= bit
	} else {
		v &^= bit
	}
	return d.writeReg(blockSys, sysGPO, uint16(v), 1)
}

// Configure applies the receive settings. The device must not be streaming.
func (d *Device) Configure(c Config) error {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.cfg = c
	d.tuner.xtal = d.xtal(d.tuner.nominalXtal())
	if err := d.setSampleRate(c.SampleRate); err != nil {
		return fmt.Errorf("rtlsdr: set sample rate: %w", err)
	}
	if err := d.setCenterFreq(c.FreqHz); err != nil {
		return fmt.Errorf("rtlsdr: set frequency: %w", err)
	}
	if err := d.setGain(c.Gain); err != nil {
		return fmt.Errorf("rtlsdr: set gain: %w", err)
	}
	// GPIO 0 switches the bias tee on RTL-SDR Blog sticks.
	if err := d.setGPIO(0, c.BiasTee); err != nil {
		return fmt.Errorf("rtlsdr: set bias tee: %w", err)
	}
	return nil
}

// SetFreq retunes to hz. It may be called while Receive is running: the
// samples change over some milliseconds later, at no marked point in the
// stream (Sweep deals with that).
func (d *Device) SetFreq(hz uint32) error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if err := d.setCenterFreq(hz); err != nil {
		return fmt.Errorf("rtlsdr: set frequency: %w", err)
	}
	d.cfg.FreqHz = hz
	return nil
}

// MinFreq returns the lowest frequency this dongle tunes to at its sample
// rate: MinFreqBlogV4Hz for an RTL-SDR Blog V4, and for others what the
// tuner's oscillator allows, 25.84 MHz at 2.4 Msps.
func (d *Device) MinFreq() uint32 { return d.tuner.minFreq() }

// SetGain changes the tuner gain. It may be called while Receive is running.
func (d *Device) SetGain(g Gain) error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if err := d.setGain(g); err != nil {
		return fmt.Errorf("rtlsdr: set gain: %w", err)
	}
	d.cfg.Gain = g
	return nil
}

// Receive passes every block of interleaved unsigned 8-bit I/Q samples to fn,
// in order, until ctx is cancelled, the device fails, or no samples arrive
// for stall. The slice is only valid during the call. Receive always returns
// a non-nil error.
func (d *Device) Receive(ctx context.Context, stall time.Duration, fn func([]byte)) error {
	return d.receive(ctx, stall, transferSize, transferCount, fn)
}

// receive is Receive with size-byte transfers, count of them queued.
func (d *Device) receive(ctx context.Context, stall time.Duration, size, count int, fn func([]byte)) error {
	// Flush the endpoint FIFO so the stream starts with fresh samples. This
	// must not fall between the requests of a retune or a gain change made
	// at the same moment (a sweep retunes as its stream starts): a request
	// of another kind in the middle of a visit to the tuner made an RTL-SDR
	// Blog V4 refuse the visit's next one.
	d.mu.Lock()
	err := d.writeReg(blockUSB, usbEPACtl, 0x1002, 2)
	if err == nil {
		err = d.writeReg(blockUSB, usbEPACtl, 0x0000, 2)
	}
	d.mu.Unlock()
	if err != nil {
		return fmt.Errorf("rtlsdr: start receive: %w", err)
	}
	err = d.usb.ReadStream(ctx, rxEndpoint, size, count, stall, fn)
	if err == nil {
		err = errors.New("rtlsdr: stream ended")
	}
	return err
}

// Reset asks the host to reset the device at the USB level.
func (d *Device) Reset() error { return d.usb.Reset() }

// Close puts the tuner in standby, powers the demodulator down and releases
// the device. All of it is best effort: the device may already be gone.
func (d *Device) Close() error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.tuner != nil {
		if d.openGate() == nil {
			d.tuner.standby()
			d.closeGate()
		}
		d.writeReg(blockSys, sysDemodCtl, 0x20, 1)
	}
	return d.usb.Close()
}

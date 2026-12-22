package rtlsdr

import (
	"bytes"
	"errors"
	"fmt"
	"math/bits"
)

// Rafael Micro R820T / R820T2 / R828D tuner. The chip has 32 registers:
// 0x00-0x04 are read-only status, 0x05-0x1f are write-only configuration
// (kept in a shadow copy here so single bits can be changed).

const (
	r820tAddr = 0x34
	r828dAddr = 0x74
	r82xxID   = 0x69 // register 0 of every R82xx, as it comes off the bus

	regShadowStart = 0x05
	numShadowRegs  = 27

	// maxI2CData is how many register bytes fit one I2C message through the
	// RTL2832U's repeater (8 bytes including the register address).
	maxI2CData = 7
	// maxI2CRead is the longest read asked of the tuner. The reference
	// drivers never read more than five bytes at once, and longer reads are
	// suspected of locking up the RTL2832U's control side.
	maxI2CRead = 5

	// The tuner's local oscillator divides a VCO running at 1.77 - 3.54 GHz.
	vcoMinKHz = 1770000
	vcoMaxKHz = 2 * vcoMinKHz

	// MinFreqHz and MaxFreqHz bound the frequencies the tuner can be set to.
	// The real lower end is a little higher and depends on the sample rate,
	// through the intermediate frequency: the local oscillator stops at
	// pllMinHz, which puts it at 25.84 MHz at 2.4 Msps. Device.MinFreq
	// gives it for a configured device.
	MinFreqHz = 24_000_000
	MaxFreqHz = 1_766_000_000
	// pllMinHz is the lowest frequency the local oscillator reaches: the
	// VCO's lower end through the largest output divider, 64, as setPLL
	// rounds it.
	pllMinHz = 27_656_500
	// MinFreqBlogV4Hz is the lower end of an RTL-SDR Blog V4, which reaches
	// below the tuner's own range through its HF upconverter.
	MinFreqBlogV4Hz = 500_000

	// blogV4UpconvertHz is what the V4's upconverter adds to an HF signal,
	// and the frequency below which its HF input is used.
	blogV4UpconvertHz = 28_800_000
	// blogV4UHFHz is where the V4 changes from its VHF to its UHF input.
	blogV4UHFHz = 250_000_000
	// r828dAirHz: ordinary R828D sticks use the air input above this and the
	// cable 1 input below, where both have about the same noise floor.
	r828dAirHz = 345_000_000
)

const (
	chipR820T = iota
	chipR828D
)

// Inputs of an RTL-SDR Blog V4.
const (
	bandNone = iota
	bandHF
	bandVHF
	bandUHF
)

// r82xxInit is the power-on configuration of registers 0x05-0x1f.
var r82xxInit = [numShadowRegs]uint8{
	0x83, 0x32, 0x75, // 05 to 07
	0xc0, 0x40, 0xd6, 0x6c, // 08 to 0b
	0xf5, 0x63, 0x75, 0x68, // 0c to 0f
	0x6c, 0x83, 0x80, 0x00, // 10 to 13
	0x0f, 0x00, 0xc0, 0x30, // 14 to 17
	0x48, 0xcc, 0x60, 0x00, // 18 to 1b
	0x54, 0xae, 0x4a, 0xc0, // 1c to 1f
}

// Gain added by each LNA and mixer step, in tenths of a dB.
var (
	lnaGainSteps   = [16]int{0, 9, 13, 40, 38, 13, 31, 22, 26, 31, 26, 14, 19, 5, 35, 13}
	mixerGainSteps = [16]int{0, 5, 10, 10, 19, 9, 10, 25, 17, 10, 8, 16, 13, 6, 3, -8}
)

// Gains lists the total gains the LNA and mixer steps add up to, in tenths of a dB.
var Gains = []int{
	0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254, 280,
	297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496,
}

// ifLowPass lists the IF low-pass filter bandwidths in Hz, widest first.
var ifLowPass = [...]int{1700000, 1600000, 1550000, 1450000, 1200000, 900000, 700000, 550000, 450000, 350000}

const (
	filtHPBW1 = 350000
	filtHPBW2 = 380000
)

type r82xx struct {
	dev    *Device
	addr   uint8
	chip   int
	blogV4 bool
	xtal   uint32 // tuner reference in Hz, ppm corrected

	regs    [numShadowRegs]uint8
	written bool // regs reflects the chip (the init block has been sent)
	ifHz    uint32
	filCal  uint8
	hasLock bool
	band    int // selected input of a Blog V4
	input   uint8
}

func (t *r82xx) nominalXtal() uint32 {
	if t.chip == chipR828D && !t.blogV4 {
		return r828dXtalHz
	}
	return xtalHz
}

// --- register access ---

func (t *r82xx) write(reg uint8, vals []uint8) error {
	// As in librtlsdr, a write that would change nothing is not sent.
	shadow := t.regs[reg-regShadowStart:][:len(vals)]
	if t.written && bytes.Equal(shadow, vals) {
		return nil
	}
	copy(shadow, vals)
	for len(vals) > 0 {
		n := len(vals)
		if n > maxI2CData {
			n = maxI2CData
		}
		msg := append([]byte{reg}, vals[:n]...)
		if err := t.dev.i2cWrite(t.addr, msg); err != nil {
			return fmt.Errorf("tuner register 0x%02x: %w", reg, err)
		}
		reg += uint8(n)
		vals = vals[n:]
	}
	t.written = true
	return nil
}

func (t *r82xx) writeReg(reg, val uint8) error {
	return t.write(reg, []uint8{val})
}

// writeMask changes only the bits of reg selected by mask.
func (t *r82xx) writeMask(reg, val, mask uint8) error {
	old := t.regs[reg-regShadowStart]
	return t.writeReg(reg, old&^mask|val&mask)
}

// read returns the first n registers. The chip sends every byte bit-reversed.
func (t *r82xx) read(n int) ([]uint8, error) {
	if n > maxI2CRead {
		return nil, fmt.Errorf("tuner read of %d bytes refused (limit %d)", n, maxI2CRead)
	}
	if err := t.dev.i2cWrite(t.addr, []byte{0x00}); err != nil {
		return nil, fmt.Errorf("tuner read: %w", err)
	}
	buf := make([]byte, n)
	if err := t.dev.i2cRead(t.addr, buf); err != nil {
		return nil, fmt.Errorf("tuner read: %w", err)
	}
	for i, v := range buf {
		buf[i] = bits.Reverse8(v)
	}
	return buf, nil
}

// steps runs register writes until one fails.
type steps struct {
	t   *r82xx
	err error
}

func (s *steps) mask(reg, val, mask uint8) {
	if s.err == nil {
		s.err = s.t.writeMask(reg, val, mask)
	}
}

func (s *steps) reg(reg, val uint8) {
	if s.err == nil {
		s.err = s.t.writeReg(reg, val)
	}
}

// --- setup ---

func (t *r82xx) init() error {
	if err := t.write(regShadowStart, r82xxInit[:]); err != nil {
		return err
	}
	if err := t.setStandard(); err != nil {
		return err
	}
	return t.setSystem()
}

// setStandard calibrates the IF filter and sets the wide (6 MHz) channel mode
// the SDR use starts from.
func (t *r82xx) setStandard() error {
	const (
		filtCalLO   = 56000000
		filtGain    = 0x10 // +3 dB, 6 MHz on
		imgR        = 0x00 // image negative
		filtQ       = 0x10 // low Q
		hpCor       = 0x6b // 1.7 MHz disable, +2 cap, 1.0 MHz
		extEnable   = 0x60 // filter extension at LNA max-1
		loopThrough = 0x00 // loop-through on
		ltAtt       = 0x00
		fltExtWide  = 0x00
		polyfilCur  = 0x60 // minimum
	)
	t.regs = r82xxInit
	s := &steps{t: t}
	s.mask(0x0c, 0x00, 0x0f) // init flag and crystal check result
	s.mask(0x13, 49, 0x3f)   // version
	s.mask(0x1d, 0x00, 0x38) // LNA top for loop-through gain test
	if s.err != nil {
		return s.err
	}
	t.ifHz = defaultIFHz

	for i := 0; i < 2; i++ {
		s.mask(0x0b, hpCor, 0x60) // filter capacitor
		s.mask(0x0f, 0x04, 0x04)  // calibration clock on
		s.mask(0x10, 0x00, 0x03)  // crystal capacitor 0 pF for the PLL
		if s.err != nil {
			return s.err
		}
		if err := t.setPLL(filtCalLO); err != nil {
			return err
		}
		if !t.hasLock {
			return errors.New("tuner PLL did not lock for filter calibration")
		}
		s.mask(0x0b, 0x10, 0x10) // start trigger
		s.mask(0x0b, 0x00, 0x10) // stop trigger
		s.mask(0x0f, 0x00, 0x04) // calibration clock off
		if s.err != nil {
			return s.err
		}
		data, err := t.read(5)
		if err != nil {
			return err
		}
		t.filCal = data[4] & 0x0f
		if t.filCal != 0 && t.filCal != 0x0f {
			break
		}
	}
	if t.filCal == 0x0f {
		t.filCal = 0 // narrowest
	}

	s.mask(0x0a, filtQ|t.filCal, 0x1f)
	s.mask(0x0b, hpCor, 0xef)       // bandwidth, filter gain, high-pass corner
	s.mask(0x07, imgR, 0x80)        // image rejection side
	s.mask(0x06, filtGain, 0x30)    // filter 3 dB, 6 MHz
	s.mask(0x1e, extEnable, 0x60)   // channel filter extension
	s.mask(0x05, loopThrough, 0x80) // loop through
	s.mask(0x1f, ltAtt, 0x80)       // loop-through attenuation
	s.mask(0x0f, fltExtWide, 0x80)  // filter extension widest
	s.mask(0x19, polyfilCur, 0x60)  // RF poly filter current
	return s.err
}

// setSystem sets the AGC detector thresholds and currents for digital
// reception.
func (t *r82xx) setSystem() error {
	const (
		mixerTop     = 0x24 // mixer top 13, top-1, low discharge
		lnaTop       = 0xe5 // detect bandwidth 3, LNA top 4, pre-detect top 2
		cpCur        = 0x38 // charge pump current auto
		divBufCur    = 0x30 // 150 uA
		lnaVthL      = 0x53 // LNA vth 0.84, vtl 0.64
		mixerVthL    = 0x75 // mixer vth 1.04, vtl 0.84
		airCable1In  = 0x00
		cable2In     = 0x00
		lnaDischarge = 14
		filterCur    = 0x40 // low
	)
	s := &steps{t: t}
	s.mask(0x1d, lnaTop, 0xc7)
	s.mask(0x1c, mixerTop, 0xf8)
	s.reg(0x0d, lnaVthL)
	s.reg(0x0e, mixerVthL)
	t.input = airCable1In
	s.mask(0x05, airCable1In, 0x60)
	s.mask(0x06, cable2In, 0x08)
	s.mask(0x11, cpCur, 0x38)
	s.mask(0x17, divBufCur, 0x30)
	s.mask(0x0a, filterCur, 0x60)

	s.mask(0x1d, 0, 0x38)            // LNA top lowest
	s.mask(0x1c, 0, 0x04)            // normal mode
	s.mask(0x06, 0, 0x40)            // pre-detect off
	s.mask(0x1a, 0x30, 0x30)         // AGC clock 250 Hz
	s.mask(0x1d, 0x18, 0x38)         // LNA top 3
	s.mask(0x1c, mixerTop, 0x04)     // discharge mode
	s.mask(0x1e, lnaDischarge, 0x1f) // LNA discharge current
	s.mask(0x1a, 0x20, 0x30)         // AGC clock 60 Hz
	return s.err
}

// muxRange is the RF path for local oscillator frequencies from fromMHz up
// to the next entry: the open-drain output, the RF mux and poly filter
// (register 0x1a: low-pass or bypass, and the band), and the tracking
// filter's band (register 0x1b).
type muxRange struct {
	fromMHz   uint32
	openDrain uint8
	rfMux     uint8
	tfBand    uint8
}

// muxRanges is librtlsdr's table of frequency ranges.
var muxRanges = [...]muxRange{
	{0, 0x08, 0x02, 0xdf},
	{50, 0x08, 0x02, 0xbe},
	{55, 0x08, 0x02, 0x8b},
	{60, 0x08, 0x02, 0x7b},
	{65, 0x08, 0x02, 0x69},
	{70, 0x08, 0x02, 0x58},
	{75, 0x00, 0x02, 0x44},
	{80, 0x00, 0x02, 0x44},
	{90, 0x00, 0x02, 0x34},
	{100, 0x00, 0x02, 0x34},
	{110, 0x00, 0x02, 0x24},
	{120, 0x00, 0x02, 0x24},
	{140, 0x00, 0x02, 0x14},
	{180, 0x00, 0x02, 0x13},
	{220, 0x00, 0x02, 0x13},
	{250, 0x00, 0x02, 0x11},
	{280, 0x00, 0x02, 0x00},
	{310, 0x00, 0x41, 0x00}, // tracking filter bypassed from here up
	{450, 0x00, 0x41, 0x00},
	{588, 0x00, 0x40, 0x00},
	{650, 0x00, 0x40, 0x00},
}

// muxFor returns the RF path for a local oscillator at loHz.
func muxFor(loHz uint32) muxRange {
	mhz := loHz / 1000000
	i := 0
	for ; i < len(muxRanges)-1; i++ {
		if mhz < muxRanges[i+1].fromMHz {
			break
		}
	}
	return muxRanges[i]
}

// setMux selects the RF path for a local oscillator at loHz.
func (t *r82xx) setMux(loHz uint32) error {
	r := muxFor(loHz)
	s := &steps{t: t}
	s.mask(0x17, r.openDrain, 0x08)
	s.mask(0x1a, r.rfMux, 0xc3)
	s.reg(0x1b, r.tfBand)
	// The crystal's load capacitors, which the table also lists per range,
	// are at 0 pF with high drive in every range, as librtlsdr leaves them.
	s.mask(0x10, 0x00, 0x0b)
	s.mask(0x08, 0x00, 0x3f) // image gain
	s.mask(0x09, 0x00, 0x3f) // image phase
	return s.err
}

// blogV4Band is the input of an RTL-SDR Blog V4 that hz comes in on.
func blogV4Band(hz uint32) int {
	switch {
	case hz <= blogV4UpconvertHz:
		return bandHF
	case hz < blogV4UHFHz:
		return bandVHF
	}
	return bandUHF
}

// blogV4Notch is the open-drain output for hz on an RTL-SDR Blog V4, where
// it switches the notch filters (AM broadcast, FM broadcast, DAB): off
// (0x00) when tuned inside one of the notched bands, on (0x08) outside them.
func blogV4Notch(hz uint32) uint8 {
	if hz <= 2_200_000 || (hz >= 85_000_000 && hz <= 112_000_000) || (hz >= 172_000_000 && hz <= 242_000_000) {
		return 0x00
	}
	return 0x08
}

// setPLL tunes the local oscillator to hz.
func (t *r82xx) setPLL(hz uint32) error {
	freqKHz := (hz + 500) / 1000
	pllRef := uint64(t.xtal)

	s := &steps{t: t}
	s.mask(0x10, 0x00, 0x10) // reference divider off
	s.mask(0x1a, 0x00, 0x0c) // PLL autotune 128 kHz
	s.mask(0x12, 0x80, 0xe0) // VCO current 100
	if s.err != nil {
		return s.err
	}

	// Pick the output divider that puts the VCO in range.
	var mixDiv uint32 = 2
	var divNum uint8
	for ; mixDiv <= 64; mixDiv <<= 1 {
		if v := freqKHz * mixDiv; v >= vcoMinKHz && v < vcoMaxKHz {
			for b := mixDiv; b > 2; b >>= 1 {
				divNum++
			}
			break
		}
	}
	if mixDiv > 64 {
		return fmt.Errorf("tuner cannot reach %d Hz", hz)
	}

	data, err := t.read(5)
	if err != nil {
		return err
	}
	var vcoPowerRef uint8 = 2
	if t.chip == chipR828D {
		vcoPowerRef = 1
	}
	if fine := data[4] & 0x30 >> 4; fine > vcoPowerRef {
		divNum--
	} else if fine < vcoPowerRef {
		divNum++
	}
	s.mask(0x10, divNum<<5, 0xe0)

	// vco / (2 * ref) = nint + sdm/65536.
	vco := uint64(hz) * uint64(mixDiv)
	vcoDiv := (pllRef + 65536*vco) / (2 * pllRef)
	nint := uint32(vcoDiv / 65536)
	sdm := uint32(vcoDiv % 65536)
	if nint > uint32(128/vcoPowerRef)-1 {
		return fmt.Errorf("tuner has no PLL setting for %d Hz", hz)
	}
	ni := uint8((nint - 13) / 4)
	si := uint8(nint) - 4*ni - 13
	s.reg(0x14, ni+si<<6)

	// Sigma-delta modulator off when there is no fractional part.
	var pwSDM uint8
	if sdm == 0 {
		pwSDM = 0x08
	}
	s.mask(0x12, pwSDM, 0x08)
	s.reg(0x16, uint8(sdm>>8))
	s.reg(0x15, uint8(sdm))
	if s.err != nil {
		return s.err
	}

	t.hasLock = false
	for i := 0; i < 2; i++ {
		if data, err = t.read(3); err != nil {
			return err
		}
		if data[2]&0x40 != 0 {
			t.hasLock = true
			break
		}
		if i == 0 {
			// Not locked: raise the VCO current and look again.
			if err := t.writeMask(0x12, 0x60, 0xe0); err != nil {
				return err
			}
		}
	}
	if !t.hasLock {
		return nil
	}
	return t.writeMask(0x1a, 0x08, 0x08) // PLL autotune 8 kHz
}

// minFreq is the lowest frequency this device can be asked for, at the
// intermediate frequency in use.
func (t *r82xx) minFreq() uint32 {
	if t.blogV4 {
		return MinFreqBlogV4Hz
	}
	if t.ifHz < pllMinHz-MinFreqHz {
		return pllMinHz - t.ifHz
	}
	return MinFreqHz
}

// setFreq tunes the tuner so that hz lands on the IF. The sequence, with
// its handling of the RTL-SDR Blog V4's inputs, is librtlsdr's.
func (t *r82xx) setFreq(hz uint32) error {
	if min := t.minFreq(); hz < min || hz > MaxFreqHz {
		return fmt.Errorf("%.3f MHz is outside the %.1f-%d MHz this device tunes to",
			float64(hz)/1e6, float64(min)/1e6, MaxFreqHz/1000000)
	}
	// A V4 shifts HF up by 28.8 MHz ahead of the tuner.
	tune := hz
	if t.blogV4 && hz < blogV4UpconvertHz {
		tune += blogV4UpconvertHz
	}
	lo := tune + t.ifHz
	if err := t.setMux(lo); err != nil {
		return err
	}
	if err := t.setPLL(lo); err != nil {
		return err
	}
	if !t.hasLock {
		return fmt.Errorf("tuner PLL did not lock at %.3f MHz", float64(lo)/1e6)
	}
	s := &steps{t: t}
	switch {
	case t.blogV4:
		s.mask(0x17, blogV4Notch(hz), 0x08)
		band := blogV4Band(hz)
		if band == bandHF {
			// The upconverter's path gains nothing from the tracking
			// filter, which setMux has just set again: bypass it.
			s.mask(0x1a, 0x40, 0xc3)
			s.reg(0x1b, 0x00)
		}
		if band != t.band {
			var cable2, cable1, air uint8 = 0x00, 0x00, 0x20
			switch band {
			case bandHF:
				cable2 = 0x08
			case bandVHF:
				cable1 = 0x40
			case bandUHF:
				air = 0x00
			}
			s.mask(0x06, cable2, 0x08) // cable 2 (HF) input
			if s.err == nil {
				// GPIO 5 switches the HF upconverter on newer batches.
				s.err = t.dev.setGPIO(5, band != bandHF)
			}
			s.mask(0x05, cable1, 0x40) // cable 1 (VHF) input
			s.mask(0x05, air, 0x20)    // air (UHF) input
			t.band = band
			if s.err != nil {
				t.band = bandNone // switch again on the next tuning
			}
		}
	case t.chip == chipR828D:
		var in uint8 = 0x60 // cable 1
		if hz > r828dAirHz {
			in = 0x00 // air
		}
		if in != t.input {
			s.mask(0x05, in, 0x60)
			if s.err == nil {
				t.input = in
			}
		}
	}
	return s.err
}

// setBandwidth sets the IF filters for a signal bw Hz wide and returns the
// intermediate frequency that centres it in them.
func (t *r82xx) setBandwidth(bw uint32) (uint32, error) {
	var reg0a, reg0b uint8
	b := int(bw)
	switch {
	case b > 7000000: // 8 MHz
		reg0a, reg0b, t.ifHz = 0x10, 0x0b, 4570000
	case b > 6000000: // 7 MHz
		reg0a, reg0b, t.ifHz = 0x10, 0x2a, 4570000
	case b > ifLowPass[0]+filtHPBW1+filtHPBW2: // 6 MHz
		reg0a, reg0b, t.ifHz = 0x10, 0x6b, 3570000
	default:
		reg0a, reg0b = 0x00, 0x80
		ifHz, real := 2300000, 0
		if b > ifLowPass[0]+filtHPBW1 {
			b -= filtHPBW2
			ifHz += filtHPBW2
			real += filtHPBW2
		} else {
			reg0b |= 0x20
		}
		if b > ifLowPass[0] {
			b -= filtHPBW1
			ifHz += filtHPBW1
			real += filtHPBW1
		} else {
			reg0b |= 0x40
		}
		i := 0
		for ; i < len(ifLowPass); i++ {
			if b > ifLowPass[i] {
				break
			}
		}
		i--
		if i < 0 {
			i = 0
		}
		reg0b |= uint8(15 - i)
		real += ifLowPass[i]
		t.ifHz = uint32(ifHz - real/2)
	}
	s := &steps{t: t}
	s.mask(0x0a, reg0a, 0x10)
	s.mask(0x0b, reg0b, 0xef)
	return t.ifHz, s.err
}

// setGain selects the tuner's own AGC, or fixes the LNA and mixer at the
// steps that add up to at least tenthDB. vga is the IF amplifier step (0-15).
//
// The sequence, including the status read in the manual case, is librtlsdr's.
func (t *r82xx) setGain(manual bool, tenthDB int, vga uint8) error {
	s := &steps{t: t}
	if manual {
		s.mask(0x05, 0x10, 0x10) // LNA manual
		s.mask(0x07, 0x00, 0x10) // mixer manual
	} else {
		s.mask(0x05, 0x00, 0x10) // LNA auto
		s.mask(0x07, 0x10, 0x10) // mixer auto
	}
	if !manual {
		s.mask(0x0c, vga&0x0f, 0x9f) // VGA fixed
		return s.err
	}
	if s.err != nil {
		return s.err
	}
	if _, err := t.status(); err != nil {
		return err
	}
	s.mask(0x0c, vga&0x0f, 0x9f) // VGA fixed

	var total int
	var lna, mix uint8
	for i := 0; i < 15; i++ {
		if total >= tenthDB {
			break
		}
		lna++
		total += lnaGainSteps[lna]
		if total >= tenthDB {
			break
		}
		mix++
		total += mixerGainSteps[mix]
	}
	s.mask(0x05, lna, 0x0f)
	s.mask(0x07, mix, 0x0f)
	return s.err
}

// status reads the tuner's four status registers and checks that it is the
// tuner answering. The RTL2832U does not report a write the tuner never
// acknowledged, so without this a dead I2C bus looks like success. It must
// be followed by a write before the tuner's bus is disconnected.
func (t *r82xx) status() ([]uint8, error) {
	data, err := t.read(4)
	if err != nil {
		return nil, err
	}
	if id := bits.Reverse8(data[0]); id != r82xxID {
		return nil, fmt.Errorf("tuner does not answer on its bus (id register reads 0x%02x, want 0x%02x)", id, r82xxID)
	}
	return data, nil
}

// standby powers the tuner down.
func (t *r82xx) standby() error {
	s := &steps{t: t}
	s.reg(0x06, 0xb1)
	s.reg(0x05, 0xa0)
	s.reg(0x07, 0x3a)
	s.reg(0x08, 0x40)
	s.reg(0x09, 0xc0)
	s.reg(0x0a, 0x36)
	s.reg(0x0c, 0x35)
	s.reg(0x0f, 0x68)
	s.reg(0x11, 0x03)
	s.reg(0x17, 0xf4)
	s.reg(0x19, 0x0c)
	return s.err
}

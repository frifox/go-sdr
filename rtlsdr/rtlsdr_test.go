package rtlsdr

import "testing"

func TestResampleRatio(t *testing.T) {
	// 2,097,152 samples/s is 28.8 MHz * 2^22 / 57,600,000 exactly.
	if got := resampleRatio(2097152); got != 57600000 {
		t.Errorf("ratio = %d, want 57600000", got)
	}
	if got := ExactRate(2097152); got != 2097152 {
		t.Errorf("exact rate = %v, want 2097152", got)
	}
	for _, r := range []int{2097152, 2400000, 1024000, 250000, 3200000} {
		if !ValidRate(r) {
			t.Errorf("rate %d should be valid", r)
		}
	}
	for _, r := range []int{225000, 500000, 900000, 3200001, 10485760} {
		if ValidRate(r) {
			t.Errorf("rate %d should be invalid", r)
		}
	}
}

func TestParseGain(t *testing.T) {
	for spec, want := range map[string]Gain{
		"auto": {Auto: true}, " AUTO ": {Auto: true},
		"40.2": {TenthDB: 402}, "0": {TenthDB: 0}, "49.6": {TenthDB: 496},
		"auto/13": {Auto: true, HasVGA: true, VGA: 13}, "49.6 / 0": {TenthDB: 496, HasVGA: true},
	} {
		got, err := ParseGain(spec)
		if err != nil || got != want {
			t.Errorf("ParseGain(%q) = %+v, %v; want %+v", spec, got, err, want)
		}
	}
	for _, spec := range []string{"", "loud", "-1", "60", "auto/16", "40/x"} {
		if _, err := ParseGain(spec); err == nil {
			t.Errorf("ParseGain(%q) should fail", spec)
		}
	}
}

// The IF filter choice for the default sample rate was checked against a
// register dump taken from the same dongle after librtlsdr had configured it:
// register 0x0b = 0x8c, IF 1.94 MHz.
func TestBandwidthForDefaultRate(t *testing.T) {
	// setBandwidth ends in two register writes, which need a device; compute
	// the same decision here from its tables.
	b := 2097152
	ifHz, real := 2300000, 0
	reg0b := uint8(0x80)
	if b > ifLowPass[0]+filtHPBW1 {
		b -= filtHPBW2
		ifHz += filtHPBW2
		real += filtHPBW2
	}
	if b > ifLowPass[0] {
		b -= filtHPBW1
		ifHz += filtHPBW1
		real += filtHPBW1
	}
	i := 0
	for ; i < len(ifLowPass); i++ {
		if b > ifLowPass[i] {
			break
		}
	}
	i--
	reg0b |= uint8(15 - i)
	real += ifLowPass[i]
	if got := ifHz - real/2; got != 1940000 || reg0b != 0x8c {
		t.Errorf("IF %d Hz, register 0x%02x; want 1940000, 0x8c", got, reg0b)
	}
}

func TestGainStepsAddUp(t *testing.T) {
	// The advertised gains are the running sum of alternating LNA and mixer
	// steps; the last one skips a 0.3 dB mixer step and ends on the final LNA step.
	total, lna, mix := 0, 0, 0
	got := []int{0}
	for i := 0; i < 14; i++ {
		lna++
		total += lnaGainSteps[lna]
		got = append(got, total)
		mix++
		total += mixerGainSteps[mix]
		got = append(got, total)
	}
	last := len(Gains) - 1
	for i, want := range Gains[:last] {
		if got[i] != want {
			t.Fatalf("gain step %d = %d, want %d", i, got[i], want)
		}
	}
	if top := total + lnaGainSteps[15]; top != Gains[last] {
		t.Fatalf("top gain = %d, want %d", top, Gains[last])
	}
}

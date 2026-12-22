package rtlsdr

import (
	"fmt"
	"math"
	"strconv"
	"strings"
)

// UnmarshalTOML accepts gain = "auto", gain = 40.2, or either with an IF
// amplifier step appended: gain = "auto/13", gain = "49.6/12".
func (g *Gain) UnmarshalTOML(v any) error {
	switch x := v.(type) {
	case string:
		parsed, err := ParseGain(x)
		if err != nil {
			return err
		}
		*g = parsed
	case int64:
		*g = Gain{TenthDB: int(x) * 10}
	case float64:
		*g = Gain{TenthDB: int(math.Round(x * 10))}
	default:
		return fmt.Errorf("gain must be \"auto\" or a number of dB")
	}
	return g.Check()
}

// Check reports whether the tuner can be set to g.
func (g Gain) Check() error {
	if !g.Auto && (g.TenthDB < 0 || g.TenthDB > Gains[len(Gains)-1]) {
		return fmt.Errorf("gain %.1f dB is outside 0 to %.1f", float64(g.TenthDB)/10, float64(Gains[len(Gains)-1])/10)
	}
	if g.HasVGA && (g.VGA < 0 || g.VGA > 15) {
		return fmt.Errorf("IF amplifier step %d is outside 0 to 15", g.VGA)
	}
	return nil
}

// ParseGain reads "auto" or a gain in dB, optionally followed by "/" and an
// IF amplifier step (0-15).
func ParseGain(spec string) (Gain, error) {
	var g Gain
	main, vga, hasVGA := strings.Cut(strings.TrimSpace(spec), "/")
	main = strings.TrimSpace(main)
	if strings.EqualFold(main, "auto") {
		g.Auto = true
	} else {
		v, err := strconv.ParseFloat(main, 64)
		if err != nil {
			return Gain{}, fmt.Errorf("%q is neither \"auto\" nor a gain in dB", spec)
		}
		g.TenthDB = int(math.Round(v * 10))
	}
	if hasVGA {
		n, err := strconv.Atoi(strings.TrimSpace(vga))
		if err != nil {
			return Gain{}, fmt.Errorf("%q: the part after \"/\" is the IF amplifier step, 0 to 15", spec)
		}
		g.HasVGA, g.VGA = true, n
	}
	return g, g.Check()
}

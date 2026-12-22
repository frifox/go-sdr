package rtlsdr

import (
	"context"
	"errors"
	"fmt"
	"time"
)

// SetTestMode makes the chip send an 8-bit counter in place of samples, or
// goes back to samples. A reader that sees the count jump knows bytes were
// lost on the way, which nothing in a stream of samples shows.
func (d *Device) SetTestMode(on bool) error {
	val := uint16(0x05)
	if on {
		val = 0x03
	}
	return d.demodWrite(0, 0x19, val, 1)
}

// Loss is the result of a LossTest.
type Loss struct {
	Rate  float64 // samples per second the chip was really set to
	Bytes uint64  // received while counting
	Gaps  int     // times the counter jumped
	Lost  uint64  // bytes missing at those jumps, at least (the counter wraps at 256)
	Time  time.Duration
}

// LossTest streams the chip's test counter at the given sample rate for dur
// and reports what went missing. It is the way to find out what rate a
// dongle, and the USB bus it shares with others, can carry: the chip has a
// small buffer and drops whatever the host does not collect in time. The
// first half second is not counted (a stream always starts with a jump).
func (d *Device) LossTest(ctx context.Context, rate uint32, dur time.Duration) (Loss, error) {
	const settle = 500 * time.Millisecond
	if err := d.Configure(Config{FreqHz: 912600000, SampleRate: rate, Gain: Gain{Auto: true}}); err != nil {
		return Loss{}, err
	}
	if err := d.SetTestMode(true); err != nil {
		return Loss{}, fmt.Errorf("rtlsdr: test mode: %w", err)
	}
	defer d.SetTestMode(false)

	res := Loss{Rate: ExactRate(rate)}
	ctx, cancel := context.WithTimeout(ctx, settle+dur)
	defer cancel()
	start := time.Now()
	var began time.Time
	var next byte
	synced := false
	err := d.Receive(ctx, 2*time.Second, func(b []byte) {
		if len(b) == 0 || time.Since(start) < settle {
			return
		}
		if !synced {
			next, synced, began = b[0], true, time.Now()
		}
		for _, v := range b {
			if v != next {
				res.Gaps++
				res.Lost += uint64(v - next)
				next = v
			}
			next++
		}
		res.Bytes += uint64(len(b))
		res.Time = time.Since(began)
	})
	if ctx.Err() != nil && errors.Is(ctx.Err(), context.DeadlineExceeded) {
		err = nil // ran its time
	}
	return res, err
}

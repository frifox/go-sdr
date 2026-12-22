package rtlsdr

import (
	"context"
	"errors"
	"fmt"
	"sync"
	"time"
)

// An RTL-SDR sees some 2 MHz at a time, so covering more means hopping: tune,
// wait for the tuner to settle, take samples, tune again. Unlike a HackRF,
// which sweeps by itself, the dongle is retuned from here, one USB request
// after another, and that takes most of the time a hop takes: the RTL2832U
// answers a request in about 2 ms, and a retune is 14 of them (measured on
// an RTL-SDR Blog V4: 29 ms).
//
// What is left to wait for after that is little. Hopping between a strong
// FM station and a quiet frequency 20 dB below it, the quiet one read the
// same whether 20 ms were thrown away after the retune or nothing but one
// 512-byte transfer (TestHardwareSettle, on the same V4 and on an R820T2):
// the tuner has settled by the time the last request of a retune is
// answered. The defaults keep a margin over that.

const (
	// DefaultSettle is how much signal is thrown away after a retune when a
	// Sweep does not say.
	DefaultSettle = time.Millisecond
	// DefaultSweepTransfer is the USB transfer size a Sweep uses when it
	// does not say. One transfer is thrown away at every hop, so it is kept
	// short: 0.85 ms of signal at 2.4 Msps.
	DefaultSweepTransfer = 4096
)

// Sweep describes a hopping sweep. The sample rate and gain are those of the
// last Configure.
type Sweep struct {
	// Freqs are the centre frequencies in Hz, visited in order, round and
	// round. HopCentres lays them out over a range.
	Freqs []uint32
	// Samples is the number of I/Q samples taken at each frequency.
	Samples int
	// Settle is how much signal is thrown away after a retune, on top of
	// one USB transfer. 0 means DefaultSettle.
	Settle time.Duration
	// TransferSize is the USB transfer size in bytes, a multiple of 512.
	// 0 means DefaultSweepTransfer.
	TransferSize int
}

// Hop is the capture at one frequency of a Sweep.
type Hop struct {
	// FreqHz is the centre frequency.
	FreqHz uint32
	// IQ holds the samples, interleaved unsigned 8-bit I/Q with zero at
	// 127.5. It is only valid during the call.
	IQ []byte
}

// HopCentres returns the centre frequencies that cover startHz to stopHz in
// hops stepHz apart, each standing for the stepHz around it: the first is
// startHz + stepHz/2, and the last reaches stopHz or beyond. stepHz is the
// part of the capture that is kept, which is less than the sample rate: the
// outer fifth or so of what an RTL-SDR captures is rolled off by its filters.
func HopCentres(startHz, stopHz, stepHz uint32) []uint32 {
	if stepHz == 0 || stopHz <= startHz {
		return nil
	}
	var out []uint32
	for lo := uint64(startHz); lo < uint64(stopHz); lo += uint64(stepHz) {
		c := lo + uint64(stepHz)/2
		if c > 0xffffffff {
			break
		}
		out = append(out, uint32(c))
	}
	return out
}

func (s Sweep) transferSize() int {
	if s.TransferSize == 0 {
		return DefaultSweepTransfer
	}
	return s.TransferSize
}

func (s Sweep) settle() time.Duration {
	if s.Settle == 0 {
		return DefaultSettle
	}
	return s.Settle
}

func (s Sweep) check() error {
	if len(s.Freqs) == 0 {
		return errors.New("rtlsdr: a sweep needs at least one frequency")
	}
	if s.Samples < 1 || s.Samples > 1<<26 {
		return fmt.Errorf("rtlsdr: %d samples per hop is out of range", s.Samples)
	}
	if s.Settle < 0 || s.Settle > time.Second {
		return fmt.Errorf("rtlsdr: settling time %v is out of range", s.Settle)
	}
	if n := s.transferSize(); n < 512 || n%512 != 0 || n > 1<<20 {
		return fmt.Errorf("rtlsdr: sweep transfer size %d is not a multiple of 512 up to 1 MiB", n)
	}
	return nil
}

// hopper sorts the stream into hops. The stream itself carries no mark of
// where a retune took effect, so after each one a fixed amount is thrown
// away: one transfer, which may have been filling while the tuner was still
// moving, and the settling time.
type hopper struct {
	mu     sync.Mutex
	freq   uint32
	skip   int    // bytes still to throw away
	want   int    // bytes still to collect; 0 when no hop is being taken
	buf    []byte // the hop so far
	fn     func(Hop)
	done   chan struct{} // receives once per hop taken
	skipBy int           // bytes thrown away after a retune
}

func newHopper(samples, skipBytes int, fn func(Hop)) *hopper {
	return &hopper{
		buf:    make([]byte, 0, 2*samples),
		fn:     fn,
		done:   make(chan struct{}, 1),
		skipBy: skipBytes &^ 1, // whole samples
	}
}

// arm starts a hop: the tuner has just been set to freq.
func (h *hopper) arm(freq uint32) {
	h.mu.Lock()
	h.freq, h.skip, h.want, h.buf = freq, h.skipBy, cap(h.buf), h.buf[:0]
	h.mu.Unlock()
}

// feed takes the next transfer of the stream.
func (h *hopper) feed(b []byte) {
	h.mu.Lock()
	if h.want == 0 {
		h.mu.Unlock()
		return // between hops: the tuner is moving
	}
	if h.skip > 0 {
		n := min(h.skip, len(b))
		h.skip -= n
		b = b[n:]
	}
	n := min(h.want, len(b))
	h.buf = append(h.buf, b[:n]...)
	h.want -= n
	complete := h.want == 0 && n > 0
	hop := Hop{FreqHz: h.freq, IQ: h.buf}
	h.mu.Unlock()
	if complete {
		h.fn(hop)
		h.done <- struct{}{}
	}
}

// Sweep hops through s.Freqs for as long as it runs and passes the capture
// at each to fn, until ctx is cancelled, the device fails, a frequency cannot
// be tuned, or no samples arrive for stall. It always returns a non-nil
// error. The device must not be streaming, and should have been given its
// sample rate and gain with Configure.
//
// A hop lasts as long as the retune (a few dozen USB requests), one transfer,
// the settling time and the samples take together. fn runs on the stream's
// own goroutine and holds up nothing but the next retune.
func (d *Device) Sweep(ctx context.Context, stall time.Duration, s Sweep, fn func(Hop)) error {
	if err := s.check(); err != nil {
		return err
	}
	size := s.transferSize()
	settle := int(float64(d.SampleRate()) * s.settle().Seconds())
	h := newHopper(s.Samples, size+2*settle, fn)

	// The dongle is only ever retuned while its stream is either not there
	// or running steadily. A retune that overlapped a stream starting or
	// stopping made an RTL-SDR Blog V4 on a Raspberry Pi 5 leave a request
	// unanswered, and refuse the ones after it. So the first frequency is
	// set before the stream starts, and no retune is begun once the sweep
	// has been told to stop.
	if err := d.SetFreq(s.Freqs[0]); err != nil {
		return err
	}
	ctx, cancel := context.WithCancel(ctx)
	defer cancel()
	stream := make(chan error, 1)
	go func() { stream <- d.receive(ctx, stall, size, transferCount, h.feed) }()

	for i := 0; ; {
		h.arm(s.Freqs[i])
		select {
		case <-h.done:
		case err := <-stream:
			return err
		}
		i = (i + 1) % len(s.Freqs)
		if ctx.Err() != nil {
			return <-stream // the stream is on its way out
		}
		if len(s.Freqs) == 1 {
			continue // nowhere to go: the next capture follows on
		}
		if err := d.SetFreq(s.Freqs[i]); err != nil {
			cancel()
			<-stream // the stream has stopped before this returns
			return err
		}
	}
}

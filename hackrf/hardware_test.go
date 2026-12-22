package hackrf

import (
	"context"
	"errors"
	"os"
	"runtime"
	"strconv"
	"testing"
	"time"

	"github.com/frifox/go-sdr/usb"
)

// These tests need a HackRF on USB. Run them with:
//
//	ERTD_HARDWARE=1 go test -v -run Hardware ./internal/hackrf/
func hardware(t *testing.T) *Device {
	t.Helper()
	if os.Getenv("ERTD_HARDWARE") == "" {
		t.Skip("set ERTD_HARDWARE=1 to run against a real HackRF")
	}
	d, err := Open("")
	if err != nil {
		t.Fatalf("open: %v", err)
	}
	t.Cleanup(func() { d.Close() })
	return d
}

var testConfig = Config{FreqHz: 915e6, SampleRate: 10485760, LNAGain: 16, VGAGain: 20}

// The stream must deliver the configured rate with full-size transfers.
func TestHardwareStreamRate(t *testing.T) {
	d := hardware(t)
	if err := d.Configure(testConfig); err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), 3*time.Second)
	defer cancel()
	var bytes, short int
	start := time.Now()
	err := d.Receive(ctx, 2*time.Second, func(b []byte) {
		bytes += len(b)
		if len(b) != TransferSize {
			short++
		}
	})
	if !errors.Is(err, context.DeadlineExceeded) {
		t.Fatalf("receive ended early: %v", err)
	}
	rate := float64(bytes) / 2 / time.Since(start).Seconds()
	t.Logf("%.3f Msps, %d short transfers", rate/1e6, short)
	if rate < 0.98*float64(testConfig.SampleRate) || rate > 1.02*float64(testConfig.SampleRate) {
		t.Errorf("rate %.0f, want about %d", rate, testConfig.SampleRate)
	}
	if short != 0 {
		t.Errorf("%d short transfers", short)
	}
}

// A stream that silently stops must be reported as a stall, and the device
// must be usable again afterwards without reopening it.
func TestHardwareStallDetected(t *testing.T) {
	d := hardware(t)
	if err := d.Configure(testConfig); err != nil {
		t.Fatal(err)
	}
	const stall = 700 * time.Millisecond
	var stopped time.Time
	go func() {
		time.Sleep(time.Second)
		stopped = time.Now()
		// Turn the receiver off behind the stream's back.
		d.out(reqSetTransceiverMode, modeOff, 0, nil)
	}()
	ctx, cancel := context.WithTimeout(context.Background(), 10*time.Second)
	defer cancel()
	err := d.Receive(ctx, stall, func([]byte) {})
	if !errors.Is(err, usb.ErrStall) {
		t.Fatalf("got %v, want a stall", err)
	}
	took := time.Since(stopped)
	t.Logf("stall reported %v after the samples stopped", took.Round(time.Millisecond))
	if took > stall+time.Second {
		t.Errorf("stall detection took %v", took)
	}

	if err := d.Configure(testConfig); err != nil {
		t.Fatalf("reconfigure after stall: %v", err)
	}
	ctx2, cancel2 := context.WithTimeout(context.Background(), time.Second)
	defer cancel2()
	n := 0
	d.Receive(ctx2, stall, func(b []byte) { n += len(b) })
	if n < TransferSize*20 {
		t.Errorf("after the stall only %d bytes arrived in 1s", n)
	}
}

// A second open while the device is in use must fail cleanly as busy.
func TestHardwareBusy(t *testing.T) {
	d := hardware(t)
	_ = d
	if _, err := Open(""); !errors.Is(err, usb.ErrBusy) {
		t.Fatalf("second open: got %v, want busy", err)
	}
}

// TestHardwareControlAborts counts how often the host returns a harmless
// control request as aborted. ERTD_REQUESTS sets how many are sent;
// ERTD_LOAD=1 adds goroutines that keep the Go scheduler and collector busy.
func TestHardwareControlAborts(t *testing.T) {
	d := hardware(t)
	n := 4000
	if v, err := strconv.Atoi(os.Getenv("ERTD_REQUESTS")); err == nil && v > 0 {
		n = v
	}
	stop := make(chan struct{})
	defer close(stop)
	if os.Getenv("ERTD_LOAD") != "" {
		for i := 0; i < 4; i++ {
			go func() {
				var keep [][]byte
				for {
					select {
					case <-stop:
						return
					default:
					}
					keep = append(keep, make([]byte, 64<<10))
					if len(keep) > 64 {
						keep = nil
					}
				}
			}()
		}
	}
	if os.Getenv("ERTD_PIN") != "" {
		// Every request from one OS thread.
		runtime.LockOSThread()
		defer runtime.UnlockOSThread()
	}
	before := usb.ControlAborts.Load()
	failed := 0
	start := time.Now()
	var id [1]byte
	for i := 0; i < n; i++ {
		if _, err := d.usb.Control(reqIn, reqBoardIDRead, 0, 0, id[:], ctrlTimeout); err != nil {
			failed++
		}
	}
	t.Logf("%d requests in %v: %d returned as aborted, %d failed",
		n, time.Since(start).Round(time.Millisecond), usb.ControlAborts.Load()-before, failed)
}

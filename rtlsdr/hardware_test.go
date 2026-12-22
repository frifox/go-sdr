package rtlsdr

import (
	"context"
	"fmt"
	"os"
	"strconv"
	"strings"
	"testing"
	"time"

	"github.com/frifox/go-sdr/usb"
)

// These tests need an RTL-SDR on USB: ERTD_HARDWARE=1 go test ./internal/rtlsdr

func needHardware(t *testing.T) {
	if os.Getenv("ERTD_HARDWARE") == "" {
		t.Skip("set ERTD_HARDWARE=1 to run against an attached RTL-SDR")
	}
}

// dumpRegisters reads back the demodulator state without changing it, so
// that the state left by this driver can be compared with the state left by
// another one.
func dumpRegisters(t *testing.T) string {
	info, err := usb.Find(vendorID, productIDs, "", "")
	if err != nil {
		t.Fatal(err)
	}
	u, err := usb.Open(info)
	if err != nil {
		t.Fatal(err)
	}
	defer u.Close()
	d := &Device{usb: u}
	var b strings.Builder

	// The tuner is left alone: its configuration registers cannot be read
	// back, and a visit to it that ends in a read can lock the chip up.
	demod := map[uint8][]uint16{
		0: {0x06, 0x08, 0x0d, 0x19, 0x61},
		1: {0x04, 0x11, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x3e, 0x3f, 0x93, 0x94, 0x9f, 0xa0, 0xa1, 0xa2, 0xb1},
	}
	for a := uint16(0x1c); a < 0x30; a++ {
		demod[1] = append(demod[1], a)
	}
	for _, page := range []uint8{0, 1} {
		for _, addr := range demod[page] {
			v, err := d.demodRead(page, addr)
			if err != nil {
				t.Fatalf("demod %d/%02x: %v", page, addr, err)
			}
			fmt.Fprintf(&b, "demod %d/%02x = %02x\n", page, addr, v)
		}
	}
	for name, addr := range map[string]uint16{"demod_ctl": sysDemodCtl, "demod_ctl1": sysDemodCtl1, "gpo": sysGPO, "gpoe": sysGPOE, "gpd": sysGPD} {
		v, err := d.readReg(blockSys, addr)
		if err != nil {
			t.Fatalf("sys %s: %v", name, err)
		}
		fmt.Fprintf(&b, "sys %s = %02x\n", name, v)
	}
	return b.String()
}

// TestHardwareDump prints the device's current register state.
func TestHardwareDump(t *testing.T) {
	needHardware(t)
	out := dumpRegisters(t)
	if path := os.Getenv("ERTD_DUMP"); path != "" {
		if err := os.WriteFile(path, []byte(out), 0o644); err != nil {
			t.Fatal(err)
		}
	}
	t.Log("\n" + out)
}

// TestHardwareStream configures the device the way the daemon does, checks
// the sample rate, and leaves it configured (no standby) for TestHardwareDump.
func TestHardwareStream(t *testing.T) {
	needHardware(t)
	d, err := Open("")
	if err != nil {
		t.Fatal(err)
	}
	t.Logf("tuner: %s", d.TunerName())
	gain := Gain{TenthDB: 402}
	if os.Getenv("ERTD_GAIN") == "auto" {
		gain = Gain{Auto: true}
	}
	if err := d.Configure(Config{FreqHz: 912600000, SampleRate: 2097152, Gain: gain}); err != nil {
		d.usb.Close()
		t.Fatal(err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), 3*time.Second)
	defer cancel()
	var n int
	start := time.Now()
	err = d.Receive(ctx, time.Second, func(b []byte) { n += len(b) })
	secs := time.Since(start).Seconds()
	d.usb.Close() // not d.Close: keep the registers as configured
	if ctx.Err() == nil {
		t.Fatalf("stream ended early: %v", err)
	}
	rate := float64(n) / 2 / secs
	t.Logf("%.0f samples/s over %.1f s", rate, secs)
	if rate < 2097152*0.97 || rate > 2097152*1.03 {
		t.Errorf("sample rate %.0f, want 2097152", rate)
	}
}

// TestHardwareReopen opens, configures and closes the device repeatedly, the
// way the daemon's supervisor does after a fault.
func TestHardwareReopen(t *testing.T) {
	needHardware(t)
	failed := 0
	for i := 0; i < 12; i++ {
		d, err := Open("")
		if err == nil {
			err = d.Configure(Config{FreqHz: 912600000, SampleRate: 2097152, Gain: Gain{Auto: true}})
			d.Close()
		}
		if err != nil {
			failed++
			t.Logf("attempt %d: %v", i, err)
			time.Sleep(2 * time.Second)
			continue
		}
		time.Sleep(300 * time.Millisecond)
	}
	t.Logf("control requests the host aborted: %d", usb.ControlAborts.Load())
	if failed > 0 {
		t.Errorf("%d of 12 open/configure cycles failed", failed)
	}
}

// TestHardwareGain steps through gain settings the way a sweep does.
func TestHardwareGain(t *testing.T) {
	needHardware(t)
	var d *Device
	var err error
	if os.Getenv("ERTD_VIA_LIBUSB") != "" {
		t.Log("control requests go through libusb")
		d, err = openVia(t)
	} else {
		d, err = Open("")
	}
	if err != nil {
		t.Fatal(err)
	}
	defer d.Close()
	if err := d.Configure(Config{FreqHz: 912600000, SampleRate: 2097152, Gain: Gain{Auto: true}}); err != nil {
		t.Fatal(err)
	}
	rounds := 1
	if v, err := strconv.Atoi(os.Getenv("ERTD_ROUNDS")); err == nil && v > 0 {
		rounds = v
	}
	changes := 0
	var slowest time.Duration
	for r := 0; r < rounds; r++ {
		for _, g := range []Gain{{TenthDB: 0}, {TenthDB: 9}, {TenthDB: 197}, {TenthDB: 297}, {TenthDB: 402}, {TenthDB: 496}, {Auto: true}} {
			start := time.Now()
			if err := d.SetGain(g); err != nil {
				t.Fatalf("round %d, change %d, gain %s after %v (requests the host aborted: %d): %v",
					r, changes+1, g, time.Since(start).Round(time.Millisecond), usb.ControlAborts.Load(), err)
			}
			changes++
			took := time.Since(start)
			if took > slowest {
				slowest = took
			}
			if r == 0 {
				t.Logf("gain %-8s set in %v: lna step %d, mixer step %d", g, took.Round(100*time.Microsecond),
					d.tuner.regs[0x05-regShadowStart]&0x0f, d.tuner.regs[0x07-regShadowStart]&0x0f)
			}
			time.Sleep(100 * time.Millisecond)
		}
	}
	t.Logf("%d gain changes, slowest %v, requests the host aborted: %d", changes, slowest.Round(100*time.Microsecond), usb.ControlAborts.Load())
}

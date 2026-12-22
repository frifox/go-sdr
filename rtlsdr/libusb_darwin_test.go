//go:build darwin

package rtlsdr

import (
	"context"
	"errors"
	"fmt"
	"sync"
	"testing"
	"time"
	"unsafe"

	"github.com/ebitengine/purego"

	"github.com/frifox/go-sdr/usb"
)

// A test-only USB backend that sends this driver's control requests through
// libusb (the library librtlsdr uses) instead of this project's own IOKit
// code, to tell a fault in the request sequence from a fault in how the
// requests are issued. ERTD_VIA_LIBUSB=1 selects it in the hardware tests.

const libusbPath = "/opt/homebrew/lib/libusb-1.0.dylib"

var libusb struct {
	once    sync.Once
	err     error
	init    func(ctx uintptr) int32
	open    func(ctx uintptr, vid, pid uint16) uintptr
	claim   func(h uintptr, intf int32) int32
	release func(h uintptr, intf int32) int32
	control func(h uintptr, reqType, req uint8, value, index uint16, data unsafe.Pointer, length uint16, timeoutMs uint32) int32
	close   func(h uintptr)
}

type libusbDevice struct {
	mu  sync.Mutex
	h   uintptr
	buf []byte
}

func openLibusb(t *testing.T) *libusbDevice {
	loadLibusb(t)
	var h uintptr
	for _, pid := range productIDs {
		if h = libusb.open(0, vendorID, pid); h != 0 {
			break
		}
	}
	if h == 0 {
		t.Fatal("libusb: no RTL-SDR found")
	}
	return claimLibusb(t, h)
}

func openLibusbVidPid(t *testing.T, vid, pid uint16) *libusbDevice {
	loadLibusb(t)
	h := libusb.open(0, vid, pid)
	if h == 0 {
		t.Fatalf("libusb: no device %04x:%04x found", vid, pid)
	}
	return claimLibusb(t, h)
}

func claimLibusb(t *testing.T, h uintptr) *libusbDevice {
	if rc := libusb.claim(h, 0); rc != 0 {
		libusb.close(h)
		t.Fatalf("libusb_claim_interface: %d", rc)
	}
	return &libusbDevice{h: h, buf: make([]byte, 256)}
}

func loadLibusb(t *testing.T) {
	libusb.once.Do(func() {
		lib, err := purego.Dlopen(libusbPath, purego.RTLD_NOW|purego.RTLD_GLOBAL)
		if err != nil {
			libusb.err = err
			return
		}
		purego.RegisterLibFunc(&libusb.init, lib, "libusb_init")
		purego.RegisterLibFunc(&libusb.open, lib, "libusb_open_device_with_vid_pid")
		purego.RegisterLibFunc(&libusb.claim, lib, "libusb_claim_interface")
		purego.RegisterLibFunc(&libusb.release, lib, "libusb_release_interface")
		purego.RegisterLibFunc(&libusb.control, lib, "libusb_control_transfer")
		purego.RegisterLibFunc(&libusb.close, lib, "libusb_close")
		if rc := libusb.init(0); rc != 0 {
			libusb.err = fmt.Errorf("libusb_init: %d", rc)
		}
	})
	if libusb.err != nil {
		t.Fatalf("libusb: %v", libusb.err)
	}
}

func (d *libusbDevice) Info() usb.DeviceInfo { return usb.DeviceInfo{VendorID: vendorID} }

func (d *libusbDevice) Control(reqType, request uint8, value, index uint16, data []byte, timeout time.Duration) (int, error) {
	d.mu.Lock()
	defer d.mu.Unlock()
	in := reqType&0x80 != 0
	if !in {
		copy(d.buf, data)
	}
	rc := libusb.control(d.h, reqType, request, value, index, unsafe.Pointer(&d.buf[0]), uint16(len(data)), uint32(timeout/time.Millisecond))
	switch {
	case rc == -7:
		return 0, fmt.Errorf("libusb control: %w", usb.ErrTimeout)
	case rc == -4:
		return 0, fmt.Errorf("libusb control: %w", usb.ErrDisconnected)
	case rc < 0:
		return 0, fmt.Errorf("libusb control: error %d", rc)
	}
	if in {
		copy(data, d.buf[:rc])
	}
	return int(rc), nil
}

func (d *libusbDevice) ReadStream(context.Context, uint8, int, int, time.Duration, func([]byte)) error {
	return errors.New("the libusb test backend does not stream")
}

func (d *libusbDevice) Reset() error { return errors.New("the libusb test backend does not reset") }

func (d *libusbDevice) Close() error {
	libusb.release(d.h, 0)
	libusb.close(d.h)
	return nil
}

// openVia opens the dongle through libusb.
func openVia(t *testing.T) (*Device, error) {
	u := openLibusb(t)
	info, err := usb.Find(vendorID, productIDs, "", "")
	if err != nil {
		u.Close()
		return nil, err
	}
	d := &Device{usb: u, Serial: info.Serial, Product: info.Product, BlogV4: info.Product == "Blog V4"}
	if err := d.init(); err != nil {
		u.Close()
		return nil, err
	}
	return d, nil
}

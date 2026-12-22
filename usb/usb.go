// Package usb is a minimal, cgo-free USB host layer: device discovery,
// control transfers and a queued bulk-IN stream. Linux talks to usbfs
// directly; macOS calls IOKit through purego.
package usb

import (
	"context"
	"errors"
	"fmt"
	"strings"
	"sync/atomic"
	"time"
)

var (
	// ErrNotFound means no matching device is attached.
	ErrNotFound = errors.New("usb: device not found")
	// ErrDisconnected means the device went away (unplugged, bus reset, hub power loss).
	ErrDisconnected = errors.New("usb: device disconnected")
	// ErrStall means the stream stopped delivering data without an explicit error.
	ErrStall = errors.New("usb: stream stalled (no data)")
	// ErrBusy means another process holds the device.
	ErrBusy = errors.New("usb: device busy (opened by another process)")
	// ErrTimeout means the device did not answer a control request in time.
	ErrTimeout = errors.New("usb: control request timed out")
	// ErrUnresponsive means the device is on the bus but no longer answers
	// control requests. Opening it again or resetting it does not help (a
	// reset only makes it drop off the bus): its power has to be cut.
	ErrUnresponsive = errors.New("device does not answer control requests; it needs a power cycle (unplug and replug)")
)

// ControlAborts counts control requests the host returned as aborted. With a
// healthy device it stays at zero.
var ControlAborts atomic.Uint64

// DeviceInfo identifies one attached USB device.
type DeviceInfo struct {
	VendorID  uint16
	ProductID uint16
	Product   string // product name string, e.g. "HackRF One"
	Serial    string
	// Release is the device's release number (bcdDevice), binary coded
	// decimal: 0x0107 is 1.07. Zero where the host does not tell.
	Release uint16
	// Location is a human readable bus position, stable while the device stays plugged in.
	Location string
	// Port is the hub port the device is plugged into, in the form PowerCycle
	// takes ("1-1.2"). Empty where the host cannot switch port power.
	Port string

	// handle is the backend's way of finding the device again (sysfs dir / registry entry id).
	handle string
}

func (i DeviceInfo) String() string {
	return fmt.Sprintf("%04x:%04x %q serial=%s at %s", i.VendorID, i.ProductID, i.Product, i.Serial, i.Location)
}

// Device is an opened USB device with interface 0 claimed.
type Device interface {
	Info() DeviceInfo

	// Control performs a control transfer on endpoint 0. The direction is taken
	// from bit 7 of reqType. It returns the number of data bytes transferred.
	Control(reqType, request uint8, value, index uint16, data []byte, timeout time.Duration) (int, error)

	// ReadStream keeps numBufs bulk-IN transfers of bufSize bytes queued on
	// endpoint ep and hands every completed buffer to fn, in order. The slice
	// passed to fn is only valid during the call. ReadStream returns when ctx is
	// cancelled, on any transfer error, or when no data arrived for stall.
	// It never returns nil.
	ReadStream(ctx context.Context, ep uint8, bufSize, numBufs int, stall time.Duration, fn func([]byte)) error

	// Reset asks the host to reset (re-enumerate) the device. Best effort.
	Reset() error

	Close() error
}

// Find returns the first device matching vid, any of pids, and (where
// non-empty) a serial number ending in serial and a product name containing
// product. Case is ignored in both.
func Find(vid uint16, pids []uint16, serial, product string) (DeviceInfo, error) {
	devs, err := FindAll(vid, pids, serial, product)
	if err != nil {
		return DeviceInfo{}, err
	}
	return devs[0], nil
}

// FindAll returns every device Find could return, in bus order. With none
// it returns an error wrapping ErrNotFound.
func FindAll(vid uint16, pids []uint16, serial, product string) ([]DeviceInfo, error) {
	devs, err := List(vid, pids...)
	if err != nil {
		return nil, err
	}
	var out []DeviceInfo
	for _, d := range devs {
		if Matches(d.Serial, d.Product, serial, product) {
			out = append(out, d)
		}
	}
	if len(out) > 0 {
		return out, nil
	}
	return nil, notFound(serial, product, len(devs))
}

// OpenFree opens the first device FindAll returns that is not already open,
// in this process or another. That lets several users that do not care which
// unit they get (identical dongles, all with the same serial number) share
// out the attached ones. With every match in use it returns an error that is
// ErrBusy and, when there were several, ErrNotFound too: for the caller its
// own device is missing.
func OpenFree(vid uint16, pids []uint16, serial, product string) (Device, error) {
	devs, err := FindAll(vid, pids, serial, product)
	if err != nil {
		return nil, err
	}
	var busy error
	for _, info := range devs {
		d, err := Open(info)
		if errors.Is(err, ErrBusy) {
			busy = err
			continue
		}
		return d, err
	}
	if len(devs) == 1 {
		return nil, busy
	}
	return nil, allBusyError(len(devs))
}

// PortError is an error from a device whose hub port is known, so that a
// caller that power cycles ports can tell which one this device is on even
// though opening it failed.
type PortError struct {
	Port string
	Err  error
}

func (e *PortError) Error() string { return e.Err.Error() }
func (e *PortError) Unwrap() error { return e.Err }

// AtPort wraps err in a PortError if the host knows the device's hub port.
func AtPort(info DeviceInfo, err error) error {
	if err == nil || info.Port == "" {
		return err
	}
	return &PortError{Port: info.Port, Err: err}
}

// allBusyError is OpenFree's error for several matching devices, all in use.
type allBusyError int

func (e allBusyError) Error() string {
	return fmt.Sprintf("all %d attached devices are in use", int(e))
}

func (e allBusyError) Is(target error) bool { return target == ErrNotFound || target == ErrBusy }

func notFound(serial, product string, others int) error {
	switch {
	case serial != "" && product != "":
		return fmt.Errorf("%w: none with serial %q and product %q (%d other attached)", ErrNotFound, serial, product, others)
	case serial != "":
		return fmt.Errorf("%w: none with serial %q (%d other attached)", ErrNotFound, serial, others)
	case product != "":
		return fmt.Errorf("%w: none with product %q (%d other attached)", ErrNotFound, product, others)
	}
	return ErrNotFound
}

// Matches reports whether a device with the given serial number and product
// name is one that wantSerial (a tail of the serial) and wantProduct (a part
// of the product name) select. An empty want matches anything.
func Matches(serial, product, wantSerial, wantProduct string) bool {
	return hasSuffixFold(serial, wantSerial) &&
		strings.Contains(strings.ToLower(product), strings.ToLower(wantProduct))
}

func hasSuffixFold(s, suffix string) bool {
	if len(suffix) > len(s) {
		return false
	}
	a, b := s[len(s)-len(suffix):], suffix
	for i := 0; i < len(a); i++ {
		x, y := a[i], b[i]
		if 'A' <= x && x <= 'Z' {
			x += 'a' - 'A'
		}
		if 'A' <= y && y <= 'Z' {
			y += 'a' - 'A'
		}
		if x != y {
			return false
		}
	}
	return true
}

func matchPID(pid uint16, pids []uint16) bool {
	if len(pids) == 0 {
		return true
	}
	for _, p := range pids {
		if p == pid {
			return true
		}
	}
	return false
}

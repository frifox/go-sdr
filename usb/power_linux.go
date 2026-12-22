//go:build linux && (amd64 || arm64 || arm || 386 || riscv64 || loong64)

package usb

import (
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"time"
	"unsafe"

	"golang.org/x/sys/unix"
)

// Hub class requests (USB 2.0 specification, 11.24.2).
const (
	hubPortRequest     = 0x23 // host to device, class, recipient "other" (a port)
	reqClearFeature    = 1
	reqSetFeature      = 3
	featurePortPower   = 8
	hubRequestTimeoutM = 1000
)

// PowerCycle cuts the bus power of the given hub ports, waits for off, and
// restores it: the software equivalent of unplugging what is attached. It
// only does anything on hubs that can switch port power, and on hubs that
// switch all ports together every port has to be named.
//
// The kernel's own per-port switch (Linux 6.0 and later) is used where it
// exists; otherwise the request is sent to the hub directly. Both need root
// or a udev rule.
func PowerCycle(ports []HubPort, off time.Duration) error {
	var all []HubPort
	for _, p := range ports {
		if p.Port > 0 {
			all = append(all, p)
			continue
		}
		n, ok := readSysfsUint(filepath.Join(sysfsRoot, p.Hub), "maxchild", 10)
		if !ok || n == 0 {
			return fmt.Errorf("usb: %s is not a hub on this system", p.Hub)
		}
		for i := 1; i <= int(n); i++ {
			all = append(all, HubPort{Hub: p.Hub, Port: i})
		}
	}
	if len(all) == 0 {
		return errors.New("usb: no hub ports to power cycle")
	}

	var errs []error
	for _, p := range all {
		if err := setPortPower(p, false); err != nil {
			errs = append(errs, err)
		}
	}
	// Power is restored even if switching it off failed part way.
	time.Sleep(off)
	for _, p := range all {
		if err := setPortPower(p, true); err != nil {
			errs = append(errs, err)
		}
	}
	return errors.Join(errs...)
}

func setPortPower(p HubPort, on bool) error {
	// /sys/bus/usb/devices/1-1:1.0/1-1-port2/disable, and for a root hub
	// /sys/bus/usb/devices/2-0:1.0/usb2-port3/disable.
	intf := p.Hub
	if len(p.Hub) > 3 && p.Hub[:3] == "usb" {
		intf = p.Hub[3:] + "-0"
	}
	path := filepath.Join(sysfsRoot, intf+":1.0", fmt.Sprintf("%s-port%d", p.Hub, p.Port), "disable")
	val := "1"
	if on {
		val = "0"
	}
	serr := os.WriteFile(path, []byte(val), 0)
	if serr == nil {
		return nil
	}

	// Older kernel, or no permission on sysfs: ask the hub itself.
	dir := filepath.Join(sysfsRoot, p.Hub)
	bus, ok1 := readSysfsUint(dir, "busnum", 10)
	dev, ok2 := readSysfsUint(dir, "devnum", 10)
	if !ok1 || !ok2 {
		return fmt.Errorf("usb: port %s: hub %s not found (%v)", p, p.Hub, serr)
	}
	fd, err := unix.Open(fmt.Sprintf("/dev/bus/usb/%03d/%03d", bus, dev), unix.O_RDWR|unix.O_CLOEXEC, 0)
	if err != nil {
		return fmt.Errorf("usb: port %s: %v; opening the hub: %w", p, serr, err)
	}
	defer unix.Close(fd)
	ct := ctrlTransfer{
		RequestType: hubPortRequest,
		Request:     reqClearFeature,
		Value:       featurePortPower,
		Index:       uint16(p.Port),
		Timeout:     hubRequestTimeoutM,
	}
	if on {
		ct.Request = reqSetFeature
	}
	if _, err := ioctl(fd, reqControl, unsafe.Pointer(&ct)); err != nil {
		return fmt.Errorf("usb: port %s: %v; hub request: %w", p, serr, err)
	}
	return nil
}

package hackrf

import (
	"fmt"
	"time"

	"golang.org/x/sys/unix"

	"github.com/frifox/go-sdr/usb"
)

// A HackRF carrying a PortaPack with Mayhem firmware boots into the
// PortaPack's own user interface, where it is not a HackRF as far as USB is
// concerned: it shows up as a "PortaPack Mayhem" serial console instead. The
// console's "hackrf" command switches it to HackRF mode, exactly like picking
// HackRF from its on-screen menu.
const (
	portaPackProductID = 0x6018 // shared with other OpenMoko-registered devices, so the name is checked too
	portaPackName      = "PortaPack Mayhem"
)

// SwitchPortaPack looks for a PortaPack sitting in its own UI and tells it to
// enter HackRF mode. It returns false if there is none attached. After a
// successful switch the device re-enumerates as a HackRF about a second later.
func SwitchPortaPack() (bool, error) {
	devs, err := usb.List(vendorID, portaPackProductID)
	if err != nil {
		return false, err
	}
	for _, d := range devs {
		if d.Product != portaPackName {
			continue
		}
		port, err := usb.SerialPort(d)
		if err != nil {
			return false, fmt.Errorf("hackrf: PortaPack found, but %w", err)
		}
		if err := consoleCommand(port, "hackrf"); err != nil {
			return false, fmt.Errorf("hackrf: PortaPack console %s: %w", port, err)
		}
		return true, nil
	}
	return false, nil
}

// consoleCommand writes one command line to a serial console.
func consoleCommand(port, cmd string) error {
	fd, err := unix.Open(port, unix.O_RDWR|unix.O_NOCTTY|unix.O_NONBLOCK|unix.O_CLOEXEC, 0)
	if err != nil {
		return err
	}
	defer unix.Close(fd)

	// Raw mode. With the default line discipline the host would echo the
	// console's own prompt back at it as input.
	t, err := unix.IoctlGetTermios(fd, ioctlGetTermios)
	if err != nil {
		return err
	}
	t.Iflag = 0
	t.Oflag = 0
	t.Lflag = 0
	t.Cflag &^= unix.CSIZE | unix.PARENB
	t.Cflag |= unix.CS8 | unix.CREAD | unix.CLOCAL
	if err := unix.IoctlSetTermios(fd, ioctlSetTermios, t); err != nil {
		return err
	}

	// Let the console print its banner/prompt and throw that away.
	time.Sleep(200 * time.Millisecond)
	buf := make([]byte, 4096)
	for {
		if n, err := unix.Read(fd, buf); n <= 0 || err != nil {
			break
		}
	}
	if _, err := unix.Write(fd, []byte(cmd+"\r\n")); err != nil {
		return err
	}
	// Give it time to act before the port is closed under it.
	time.Sleep(300 * time.Millisecond)
	return nil
}

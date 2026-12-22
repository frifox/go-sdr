//go:build darwin

package usb

import (
	"errors"
	"time"
)

// PowerCycle is not implemented on macOS.
func PowerCycle(ports []HubPort, off time.Duration) error {
	return errors.New("usb: switching port power is only implemented on Linux")
}

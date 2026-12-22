//go:build !darwin

package rtlsdr

import (
	"errors"
	"testing"
)

func openVia(*testing.T) (*Device, error) {
	return nil, errors.New("the libusb test backend is only built on macOS")
}

package usb

import (
	"errors"
	"testing"
)

func TestMatches(t *testing.T) {
	for _, c := range []struct {
		serial, product, wantSerial, wantProduct string
		want                                     bool
	}{
		{"00000001", "Blog V4", "", "", true},
		{"00000001", "Blog V4", "0001", "", true},
		{"00000001", "Blog V4", "0002", "", false},
		{"00000001", "NESDR SMArt v5", "", "nesdr", true},
		{"00000001", "NESDR SMArt v5", "", "Blog", false},
		{"00000001", "Blog V4", "1", "blog v4", true},
		{"ABCDEF", "HackRF One", "cdef", "", true},
	} {
		if got := Matches(c.serial, c.product, c.wantSerial, c.wantProduct); got != c.want {
			t.Errorf("Matches(%q, %q, %q, %q) = %v, want %v", c.serial, c.product, c.wantSerial, c.wantProduct, got, c.want)
		}
	}
}

// With several matching devices all in use, the caller's own device is
// missing: the error has to count as both busy and not found.
func TestAllBusyError(t *testing.T) {
	var err error = allBusyError(3)
	if !errors.Is(err, ErrBusy) || !errors.Is(err, ErrNotFound) {
		t.Errorf("allBusyError is busy=%v notfound=%v, want both", errors.Is(err, ErrBusy), errors.Is(err, ErrNotFound))
	}
	if errors.Is(err, ErrDisconnected) {
		t.Error("allBusyError must not count as disconnected")
	}
	if got, want := err.Error(), "all 3 attached devices are in use"; got != want {
		t.Errorf("message %q, want %q", got, want)
	}
}

package usb

import "testing"

func TestParseHubPort(t *testing.T) {
	good := map[string]HubPort{
		"1-1.2":   {Hub: "1-1", Port: 2},
		"1-1.*":   {Hub: "1-1"},
		"1-1.3.4": {Hub: "1-1.3", Port: 4},
		"2-3":     {Hub: "usb2", Port: 3},
		"2-*":     {Hub: "usb2"},
	}
	for in, want := range good {
		got, err := ParseHubPort(in)
		if err != nil || got != want {
			t.Errorf("ParseHubPort(%q) = %+v, %v; want %+v", in, got, err, want)
		}
		if got.String() != in {
			t.Errorf("%+v prints as %q, want %q", got, got.String(), in)
		}
	}
	for _, in := range []string{"", "1", "usb1", "1-", "-1", "1-1.", "1-1.0", "1-0", "a-1", "1-1.x", "1-1:2", "1-1.2 ", "1-.2", "1-1..2"} {
		if got, err := ParseHubPort(in); err == nil {
			t.Errorf("ParseHubPort(%q) = %+v, want an error", in, got)
		}
	}
}

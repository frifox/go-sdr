package usb

import (
	"fmt"
	"strconv"
	"strings"
)

// HubPort is one downstream port of a hub. Port 0 stands for every port.
type HubPort struct {
	Hub  string // sysfs name of the hub: "1-1", or "usb2" for a root hub
	Port int
}

func (p HubPort) String() string {
	port := "*"
	if p.Port > 0 {
		port = strconv.Itoa(p.Port)
	}
	if bus, ok := strings.CutPrefix(p.Hub, "usb"); ok {
		return bus + "-" + port
	}
	return p.Hub + "." + port
}

// ParseHubPort reads a port written the way Linux names a device plugged
// into it: "1-1.2" is port 2 of hub 1-1, "2-3" is port 3 of bus 2's root
// hub. A "*" in place of the port number means every port of that hub.
func ParseHubPort(s string) (HubPort, error) {
	bad := func() (HubPort, error) {
		return HubPort{}, fmt.Errorf("usb: %q is not a hub port (want something like \"1-1.2\", \"1-1.*\" or \"2-*\")", s)
	}
	var hub, port string
	if i := strings.LastIndexByte(s, '.'); i >= 0 {
		hub, port = s[:i], s[i+1:]
		bus, path, ok := strings.Cut(hub, "-")
		if !ok || !isNumber(bus) {
			return bad()
		}
		for _, part := range strings.Split(path, ".") {
			if !isNumber(part) {
				return bad()
			}
		}
	} else {
		bus, p, ok := strings.Cut(s, "-")
		if !ok || !isNumber(bus) {
			return bad()
		}
		hub, port = "usb"+bus, p
	}
	if port == "*" {
		return HubPort{Hub: hub}, nil
	}
	n, err := strconv.Atoi(port)
	if !isNumber(port) || err != nil || n < 1 || n > 255 {
		return bad()
	}
	return HubPort{Hub: hub, Port: n}, nil
}

func isNumber(s string) bool {
	if s == "" {
		return false
	}
	for _, c := range s {
		if c < '0' || c > '9' {
			return false
		}
	}
	return true
}

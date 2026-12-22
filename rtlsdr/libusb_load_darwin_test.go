//go:build darwin

package rtlsdr

import (
	"os"
	"testing"
	"time"
)

// TestLibusbUnderLoad sends harmless control requests to a HackRF through
// libusb while the Go runtime is kept busy, for comparison with
// TestHardwareControlAborts in the hackrf package.
func TestLibusbUnderLoad(t *testing.T) {
	needHardware(t)
	probe := openLibusbVidPid(t, 0x1d50, 0x6089)
	defer probe.Close()
	stop := make(chan struct{})
	defer close(stop)
	if os.Getenv("ERTD_LOAD") != "" {
		for i := 0; i < 4; i++ {
			go func() {
				var keep [][]byte
				for {
					select {
					case <-stop:
						return
					default:
					}
					keep = append(keep, make([]byte, 64<<10))
					if len(keep) > 64 {
						keep = nil
					}
				}
			}()
		}
	}
	const n = 8000
	failed := map[string]int{}
	start := time.Now()
	var id [1]byte
	for i := 0; i < n; i++ {
		if _, err := probe.Control(0xC0, 14, 0, 0, id[:], 300*time.Millisecond); err != nil {
			failed[err.Error()]++
		}
	}
	t.Logf("%d requests through libusb in %v: failures %v", n, time.Since(start).Round(time.Millisecond), failed)
}

//go:build arm64

package dsp

import (
	"os"
	"runtime"
	"strings"
)

// fastestKernels lists the forms of the kernels in the order to try them on
// this processor. Measured in December 2026, a HackRF sweep block at
// 39 kHz a channel: on an Apple M5 16 us with the SIMD package against 18
// with the assembly, and the same order under Linux on it; on a Raspberry
// Pi 5 (Cortex-A76) 63 us with the assembly against 75, and on a Raspberry
// Pi 4 (Cortex-A72) 231 against 285.
func fastestKernels() []string {
	if appleProcessor() {
		return []string{"simd", "assembly"}
	}
	return []string{"assembly", "simd"}
}

// appleProcessor reports whether this is one of Apple's processors: always
// under macOS, and under Linux (a virtual machine on a Mac, or Asahi) by
// the implementer the kernel reports, 0x61.
func appleProcessor() bool {
	if runtime.GOOS == "darwin" || runtime.GOOS == "ios" {
		return true
	}
	info, err := os.ReadFile("/proc/cpuinfo")
	if err != nil {
		return false
	}
	for _, line := range strings.Split(string(info), "\n") {
		if name, value, ok := strings.Cut(line, ":"); ok && strings.TrimSpace(name) == "CPU implementer" {
			return strings.TrimSpace(value) == "0x61"
		}
	}
	return false
}

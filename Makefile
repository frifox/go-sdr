# Everything builds with cgo disabled, so cross-compiling needs no toolchain.
#
# On 64-bit ARM the dsp package's inner loops are vector kernels, of which
# there are two sets: in assembly, used on Linux, and in Go's SIMD package,
# used on macOS. The SIMD package is experimental in Go 1.27 and only exists
# when GOEXPERIMENT=simd is set; a build without it uses the assembly
# everywhere. The installed go command may be older than 1.27 (it fetches the
# toolchain go.mod names), but an older one fails when handed that setting,
# so the toolchain's own go command is what gets it.
GO := $(shell go env GOROOT)/bin/go
GOENV := CGO_ENABLED=0 GOTOOLCHAIN=local GOEXPERIMENT=simd
# The set of kernels a build on this machine does not use by default.
OTHER_KERNELS := $(if $(filter Darwin,$(shell uname -s)),asmkernels,simdkernels)

# The last line runs the dsp tests again on the other set of kernels (which
# only differs from the first run on 64-bit ARM).
test:
	$(GOENV) $(GO) vet ./...
	$(GOENV) $(GO) test ./...
	$(GOENV) $(GO) test -tags $(OTHER_KERNELS) ./dsp

# Needs the radio in question on USB.
hwtest:
	ERTD_HARDWARE=1 $(GOENV) $(GO) test -count=1 -v -run Hardware ./hackrf/

hwtest-rtl:
	ERTD_HARDWARE=1 ERTD_ROUNDS=11 $(GOENV) $(GO) test -count=1 -v -run 'HardwareStream|HardwareReopen|HardwareGain|HardwareSweep|HardwareTuneRange|HardwareSettle' ./rtlsdr/

.PHONY: test hwtest hwtest-rtl

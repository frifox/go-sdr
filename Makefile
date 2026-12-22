# Everything builds with cgo disabled, so cross-compiling needs no toolchain.
#
# The dsp package's inner loops are vector kernels: in assembly on 64-bit
# ARM, and in Go's SIMD package on 64-bit ARM and x64. A build holds both
# where it can and picks the faster for its processor as it starts (see
# dsp/kernels.go). The SIMD package is experimental in Go 1.27 and only
# exists when GOEXPERIMENT=simd is set; a build without it has the assembly
# on ARM and plain loops on x64.
GO := $(shell go env GOROOT)/bin/go
GOENV := CGO_ENABLED=0 GOTOOLCHAIN=local GOEXPERIMENT=simd
# The set of kernels a build on this machine does not use by default: these
# build tags make it the default, so that the tests run on it too.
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

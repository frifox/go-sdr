# go-sdr

Software-defined radios driven from Go with no cgo and no C libraries: no
libusb, no libhackrf, no librtlsdr. `CGO_ENABLED=0` builds and cross-compiles
as is.

The code was written for ertd, a utility-meter receiver, and moved here on
21 December 2026 so that other projects can use it.

| Package | What it is |
|---|---|
| `usb` | A minimal USB host layer: device discovery, control transfers, a queued bulk-IN stream with stall detection, and hub port power. Raw usbfs on Linux; IOKit through [purego](https://github.com/ebitengine/purego) on macOS |
| `hackrf` | HackRF One (and Pro) as a receiver, speaking the firmware's vendor protocol directly; switches a PortaPack (Mayhem) into HackRF mode |
| `rtlsdr` | RTL2832U dongles with an R820T, R820T2 or R828D tuner, including the RTL-SDR Blog V4; a test-counter mode that counts bytes lost on the bus |
| `dsp` | A 2x-oversampled polyphase filter bank that reports the power in each channel, and the vector kernels under it (sample conversion, FFT, power, and the chip and bit-slicing kernels of ertd's demodulator) |

```go
import (
	"github.com/frifox/go-sdr/hackrf"
	"github.com/frifox/go-sdr/rtlsdr"
)

h, err := hackrf.Open("")            // any HackRF; or the tail of a serial number
err = h.Configure(hackrf.Config{FreqHz: 915_650_000, SampleRate: 12_582_912, LNAGain: 40, VGAGain: 16})
err = h.Receive(ctx, 2*time.Second, func(iq []byte) { /* interleaved int8 I/Q */ })

r, err := rtlsdr.Open("")
err = r.Configure(rtlsdr.Config{FreqHz: 912_600_000, SampleRate: 2_097_152, Gain: rtlsdr.Gain{Auto: true}})
err = r.Receive(ctx, 2*time.Second, func(iq []byte) { /* interleaved uint8 I/Q */ })
```

## Building

`make test` runs `go vet` and the tests. Go 1.27 is needed.

On 64-bit ARM the `dsp` kernels come in two sets that compute the same thing:
assembly (`dsp/kernels_arm64.s`), and Go's experimental SIMD package
(`dsp/kernels_simd.go`), which only exists when `GOEXPERIMENT=simd` is set.
macOS builds with that setting use the SIMD package; everything else on ARM
uses the assembly; other processors use plain loops. The build tags
`simdkernels` and `asmkernels` force one set or the other, and
`dsp.Kernels()` says which a binary has.

## Tests

```bash
make test        # filter bank and resampler, device lookup, gain notation
make hwtest      # with a HackRF attached: stream rate, stall detection, busy device
make hwtest-rtl  # with an RTL-SDR attached: stream rate, 77 gain changes, repeated open/configure/close
```

The hardware tests and the debugging switches still carry ertd's names:
`ERTD_HARDWARE=1` enables the hardware tests, `ERTD_USB_TRACE=1` prints every
control request on macOS with its duration and result, and
`ERTD_VIA_LIBUSB=1` sends the RTL-SDR gain test's requests through libusb
instead of this module's own USB code.

## Limits

- Devices are opened at one fixed frequency: there is no retuning while
  receiving and no HackRF sweep mode yet.
- The RTL-SDR driver only carries the tuner's top band, 650 - 1766 MHz;
  E4000 and FC001x tuners are detected and refused.
- The RTL-SDR driver ran on an RTL-SDR Blog V4 (macOS) and a Nooelec NESDR
  SMArt v5 (Raspberry Pi); the HackRF driver has not been run on Linux.
- A HackRF Pro must be sampled at 16.8 Msps or more to keep out-of-band
  signals out of the capture.
- Samples are 8-bit throughout.

## Licence

GNU Affero General Public License, version 3; see [LICENSE](LICENSE).

The RTL-SDR driver follows the register sequences of librtlsdr (osmocom,
GPL-2.0-or-later), from which the knowledge of those otherwise undocumented
chips comes.

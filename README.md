# go-sdr

Software-defined radios driven from Go with no cgo and no C libraries: no
libusb, no libhackrf, no librtlsdr. `CGO_ENABLED=0` builds and cross-compiles
as is.

The code was written for ertd, a utility-meter receiver, and moved here on
21 December 2026 so that other projects can use it.

| Package | What it is |
|---|---|
| `usb` | A minimal USB host layer: device discovery, control transfers, a queued bulk-IN stream with stall detection, and hub port power. Raw usbfs on Linux; IOKit through [purego](https://github.com/ebitengine/purego) on macOS |
| `hackrf` | HackRF One and Pro as a receiver, speaking the firmware's vendor protocol directly: streaming, the firmware's sweep mode, and a Pro's extended precision; switches a PortaPack (Mayhem) into HackRF mode |
| `rtlsdr` | RTL2832U dongles with an R820T, R820T2 or R828D tuner, including the RTL-SDR Blog V4: streaming, retuning, and sweeping by hopping; a test-counter mode that counts bytes lost on the bus |
| `dsp` | A 2x-oversampled polyphase filter bank that reports the power in each channel, as a stream (`Process`) or one capture at a time (`BlockPower`, for sweeps), from samples at its own rate or at a lower one that it brings up first (`Resample`), and the vector kernels under it (sample conversion, FFT, power, and the chip and bit-slicing kernels of ertd's demodulator) |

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

## Sweeping

Both radios can cover more spectrum than they see at once, in different ways.

A HackRF sweeps by itself: its firmware retunes as fast as the radio can
and sends one block of 8187 samples from every tuning, labelled with its
frequency. A HackRF One makes 814 tunings a second, which with the standard
arrangement is 8.1 GHz a second: the whole 1 - 6000 MHz in 0.74 s.

```go
err = h.Configure(hackrf.Config{SampleRate: hackrf.SweepRate, BasebandFilterHz: hackrf.SweepFilterHz, LNAGain: 16, VGAGain: 20})
s := hackrf.StandardSweep(470, 608) // MHz; what the hackrf_sweep tool does
err = h.Sweep(ctx, 2*time.Second, s, func(b hackrf.SweepBlock) {
	// b.IQ is centred on b.CenterHz. The clean parts of it are
	// b.FreqHz to +5 MHz and b.FreqHz+10 MHz to +15 MHz; over a pass
	// (s.Tunings() lists it) those cover the range exactly once.
})
```

An RTL-SDR is hopped from the host: tune, throw away what arrives while the
tuner settles, take samples, tune again. `Sweep` does that and hands over one
capture per hop; `SetFreq` alone retunes a running stream. It is some 150
times slower than a HackRF: a retune alone takes 27 to 31 ms (some 14 USB
requests that the RTL2832U answers in 2 ms each), so a hop of 16384 samples
takes 36 to 40 ms, which is about 53 MHz a second, and 470 - 608 MHz takes
2.5 to 2.8 s.

```go
err = r.Configure(rtlsdr.Config{FreqHz: 471_000_000, SampleRate: 2_400_000, Gain: rtlsdr.Gain{TenthDB: 297}})
s := rtlsdr.Sweep{
	Freqs:   rtlsdr.HopCentres(470_000_000, 608_000_000, 2_000_000), // keep 2 of the 2.4 MHz
	Samples: 16384,
}
err = r.Sweep(ctx, 2*time.Second, s, func(h rtlsdr.Hop) { /* h.IQ is centred on h.FreqHz */ })
```

Use a fixed gain for both: with the tuner's own AGC the levels of two hops
cannot be compared.

## A HackRF Pro's extended precision

A HackRF Pro has an FPGA, and what is loaded into it decides the form of the
samples. `Config.Extended` asks for its extended-precision gateware: 12-bit
samples, each in 16 bits, at 0.2 to 2.5 Msps (it reduces the converter's
rate by 16 or 32).

```go
err = h.Configure(hackrf.Config{FreqHz: 100_000_000, SampleRate: 2_000_000, LNAGain: 16, VGAGain: 20, Extended: true})
err = h.Receive(ctx, 2*time.Second, func(iq []byte) {
	// h.SampleBytes() is 4: int16 I then int16 Q, little-endian,
	// within +-hackrf.ExtendedFullScale.
})
```

Configuring without `Extended`, or closing the device, puts the standard
gateware back. Sweeping needs the standard gateware.

This follows the firmware and gateware sources and has not run on a HackRF
Pro. Two things in it are read from those sources, not from documentation,
and are what `TestHardwareExtended` checks first: that a sample is four
bytes, I before Q, and that a gateware just loaded needs the settings of the
one before it written to it again, because the firmware does not write a
value it believes is already there.

## Building

`make test` runs `go vet` and the tests. Go 1.27 is needed.

The `dsp` kernels exist in three forms that compute the same thing:

| Kernels | Processor | Needs |
|---|---|---|
| assembly, `dsp/kernels_arm64.s` | 64-bit ARM (NEON) | nothing |
| Go's SIMD package, `dsp/kernels_simd*.go` | 64-bit ARM (NEON) and x64 (AVX2 and FMA) | Go 1.27 built with `GOEXPERIMENT=simd` |
| plain loops | any | nothing |

A build holds every form its processor can run, and picks one as the
program starts: the fastest as measured, unless told otherwise.

| Processor | Default | A HackRF sweep block, 39 kHz a channel |
|---|---|---|
| Apple (macOS, or Linux on one) | SIMD package | 15 us, against 18 with the assembly and 43 plain (M5) |
| Raspberry Pi 5 (Cortex-A76) and other 64-bit ARM | assembly | 63 us, against 75 with the SIMD package |
| Raspberry Pi 4 (Cortex-A72) | assembly | 231 us, against 285 |
| x64 with AVX2 and FMA | SIMD package | not measured on real hardware; plain loops without the instructions |

To pick another:

- `GOSDR_KERNELS=assembly`, `simd` or `plain` in the environment, for one
  run of any program built on this module (a form the build does not have
  for the processor is passed over, and the default runs);
- `dsp.UseKernels("assembly")` from the program itself, at any time
  (`dsp.KernelSets()` lists what there is, `dsp.Kernels()` says what is in
  use);
- the build tags `asmkernels` and `simdkernels`, to make one the default
  of a build.

Go's SIMD package is experimental in Go 1.27 and only exists when
`GOEXPERIMENT=simd` is set: a build without it has the assembly on ARM and
plain loops on x64. `go test ./dsp -bench KernelSets` times the forms
against each other on the machine it runs on.

## Tests

```bash
make test        # filter bank and resampler, device lookup, gain notation
make hwtest      # with HackRFs attached: stream rate, stall detection, busy device, sweeps, a Pro's extended precision
make hwtest-rtl  # with an RTL-SDR attached: stream rate, 77 gain changes, repeated open/configure/close, sweeps
```

The sweep tests print what they measure. For a HackRF: tunings a second and
the level at each; the power in every MHz, laid out like the output of the
`hackrf_sweep` tool so that the two can be set side by side; and every
attached HackRF sweeping at once (a PortaPack showing its own UI is switched
to HackRF mode for it). For an RTL-SDR: the time a retune and a whole hop
take and the level at each hop; a walk over the whole tuning range; and how
much has to be thrown away after a retune.

`ERTD_SWEEP=470-608` picks the range in MHz (default 2400-2500 for a HackRF,
80-120 for its spectrum, and 88-108, the FM broadcast band, for an RTL-SDR),
`ERTD_SECONDS` how long the HackRFs sweep together, and `ERTD_SERIAL` one of
several HackRFs by the tail of its serial number.

The hardware tests and the debugging switches still carry ertd's names:
`ERTD_HARDWARE=1` enables the hardware tests, `ERTD_USB_TRACE=1` prints every
control request on macOS with its duration and result, and
`ERTD_VIA_LIBUSB=1` sends the RTL-SDR gain test's requests through libusb
instead of this module's own USB code.

## Limits

- Sweeping was tried on 21 December 2026 on a Mac with two HackRF Ones
  (firmware 2026.01.3 and a PortaPack Mayhem nightly) and an RTL-SDR Blog
  V4, all three at once, and then with a Nooelec NESDR SMArt v5 (R820T2).
  The power per MHz from each HackRF agreed with the `hackrf_sweep` tool's
  within 1 dB over 80 - 120 MHz, and both dongles found the same FM
  stations. It has not run on Linux, on a HackRF Pro, or on a dongle with
  an ordinary R828D.
- The RTL-SDR driver tunes from 25.84 MHz (at 2.4 Msps; `MinFreq` says
  where for a configured device) to 1766 MHz, and an RTL-SDR Blog V4 from
  0.5 MHz through its upconverter, with its three inputs and notch filters
  switched as librtlsdr switches them. Both dongles' tuners locked at every
  one of 287 frequencies tried across their range; that signals are
  received was only checked in the FM band. The RTL-SDR Blog V4L is not
  told apart from other dongles; E4000 and FC001x tuners are detected and
  refused.
- An RTL-SDR needs no settling time that could be measured after a retune
  (see `rtlsdr/sweep.go`); a sweep throws away one 4096-byte USB transfer
  and 1 ms of signal all the same. Both can be set.
- Neither radio reports calibrated power, and their gain varies with
  frequency.
- Streaming at a fixed frequency also ran on a Nooelec NESDR SMArt v5
  (R820T2, Raspberry Pi).
- A HackRF Pro must be sampled at 16.8 Msps or more to keep out-of-band
  signals out of the capture.
- Samples are 8-bit throughout.

## Licence

GNU Affero General Public License, version 3; see [LICENSE](LICENSE).

The RTL-SDR driver follows the register sequences of librtlsdr (osmocom,
GPL-2.0-or-later), from which the knowledge of those otherwise undocumented
chips comes.

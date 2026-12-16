# s-apu

[![CI](https://github.com/TusanHomichi/snes-apu/actions/workflows/ci.yml/badge.svg)](https://github.com/TusanHomichi/snes-apu/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/s-apu.svg)](https://crates.io/crates/s-apu)
[![docs.rs](https://docs.rs/s-apu/badge.svg)](https://docs.rs/s-apu)

A clean-room, dependency-free, `#![no_std]` Rust emulator of the Super
Nintendo (SNES / Super Famicom) audio subsystem: the Sony **S-SMP** (SPC700
CPU, 3 hardware timers, 64 KiB ARAM, bidirectional CPUIO ports, clean-room
`$AA/$BB/$CC` IPL boot ROM) and **S-DSP** (8-voice BRR ADPCM, 11-bit Gaussian
interpolation, ADSR/GAIN envelopes, LFSR noise, pitch modulation, and 8-tap
FIR echo).

The library forbids unsafe code, has zero third-party dependencies, runs
without a proprietary IPL ROM or external audio library, and is released
under the [MIT license](LICENSE). Part of a clean-room retro audio family
alongside [opn2](https://github.com/TusanHomichi/opn2) and
[sn76489](https://github.com/TusanHomichi/sn76489).

## Hear it

With Rust 1.88 or later, synthesize a stereo BRR melody with SNES hardware
echo ([`examples/tone.rs`](examples/tone.rs)), render an `.spc` soundtrack
snapshot ([`examples/spc.rs`](examples/spc.rs)), or run the throughput
benchmark ([`examples/bench.rs`](examples/bench.rs)):

```sh
git clone https://github.com/TusanHomichi/snes-apu.git
cd snes-apu
cargo run --release --example tone -- tone.wav
cargo run --release --example spc -- track.spc track.wav
cargo run --release --example bench -- [track.spc ...]
```

Both `tone` and `spc` create a new WAV file and refuse to overwrite an
existing one. `spc` also accepts `--band-limited` / `--linear`,
`--filter none|dc-block|snes|lp:<hz>`, `--rate <hz>`, `--duration <secs>`,
`--fade <secs>`, and `--mute <mask>`.

## Use it in a Rust project

```sh
cargo add s-apu
```

```rust
use s_apu::SnesApu;

let mut apu = SnesApu::new();
// Program a looping 16-sample BRR wave in ARAM and key on Voice 0:
apu.cpu_mut().aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
apu.cpu_mut().aram[0x2000] = (11 << 4) | 0x03;
apu.cpu_mut().aram[0x2001..0x2009]
    .copy_from_slice(&[0x6A, 0x6A, 0x6A, 0x6A, 0xA6, 0xA6, 0xA6, 0xA6]);

let dsp = apu.dsp_mut();
dsp.write_reg(0x5D, 0x1E); // DIR = $1E00
dsp.write_reg(0x0C, 0x7F); // MVOLL
dsp.write_reg(0x1C, 0x7F); // MVOLR
dsp.write_reg(0x6C, 0x20); // unmute, echo writes disabled
dsp.write_reg(0x00, 0x7F); // Voice 0 L/R volume
dsp.write_reg(0x01, 0x7F);
dsp.write_reg(0x03, 0x10); // Pitch = 0x1000
dsp.write_reg(0x05, 0xFF); // Fast attack
dsp.write_reg(0x06, 0xE0);
dsp.write_reg(0x4C, 0x01); // Key on Voice 0

let mut frames = [[0.0_f32; 2]; 512];
apu.render_stereo_f32(48_000, &mut frames);
assert!(frames.iter().any(|[l, r]| l.abs() > 0.05 && l == r));
```

| If your host needs | Use |
| --- | --- |
| Loading `.spc` v0.30 soundtracks (zero-copy `#![no_std]`) | `SnesApu::from_spc_bytes(&bytes)` or `apu.load_spc(&bytes)` |
| SNES 65816 ↔ S-SMP I/O ports (`$2140..$2143`) | `write_cpu_port(port, val)` and `read_cpu_port(port)` |
| Cycle-level stepping (1.024 MHz S-SMP) | `step_cycles(cycles, on_sample)` |
| Native 32 kHz stereo, batch, or per-voice output | `clock_native_sample()`, `clock_native_samples(&mut buf)`, `clock_native_voices()` |
| Band-limited (32-tap sinc) or linear resampled stereo | `render_stereo_f32(rate_hz, &mut frames)` / `render_stereo_i16(...)` |
| Additive mixing into an existing stereo buffer | `mix_stereo_f32(rate_hz, gain, &mut frames)` / `mix_stereo_i16(...)` |
| Optional DC-blocking & SNES analog LPF | `with_output_filter(OutputFilter::SnesAnalog)` / `DcBlock` / `LowPass` |
| Host 8-voice muting & state inspection | `set_voice_muted(v, muted)`, `voice_state(v)`, `timer_state(t)`, `cpu_state()` |
| Standalone S-DSP or BRR decoding | `Dsp`, `decode_brr_block`, `decode_brr_into` |
| Deterministic binary save states | `save_state_into(&mut buf)` and `load_state(&buf)` |

## Hardware fidelity

- **S-SMP (SPC700):** All 256 opcodes, restoring `DIV` algorithm, `MUL`
  flags from `Y`, `TSET1`/`TCLR1` flags, `DAA`/`DAS`, full `$F0` TEST
  register (timer freeze, RAM write-disable, CPU and timer clock dividers),
  hardware store dummy-read on `$FD..$FF`, write-only `$F1` CONTROL, ARAM
  write-through on I/O ports, three hardware timers (8 kHz / 8 kHz / 64 kHz
  with target `0` = `256`), and a 64-byte clean-room `$AA/$BB/$CC` IPL boot
  ROM overlay.
- **S-DSP:** 8 voices, 4-sample BRR group decoding into a 12-sample circular
  ring buffer (filters 0–3, shift >12 clamp, signed 15-bit wrap, hardware
  1-block non-looping `KON` silence), pre-packed 512-entry 11-bit Gaussian
  interpolation with hardware 15-bit intermediate wrap, zero-division `0x7800`
  global rate counter, ADSR and all 5 GAIN modes, lazy 32-slot (`T0..T31`)
  TDM micro-timing on mid-sample `$00F3` register accesses, `T29` 2-sample
  `KON`/`KOF` polling with 5-sample `KON` startup prefetch and mute,
  continuous BRR/pitch advancement in `Release` for accurate `ENDX`, 15-bit
  LFSR noise (`NON`), `>> 5` pitch modulation (`PMON`, 14-bit clamp, disabled
  on voice 0), per-voice accumulator clipping, optional `clear_echo_buffer()`,
  and the 8-tap FIR echo filter with hardware 16-bit wrapping on taps 0–6 and
  clamping on tap 7.
- **Performance & efficiency:** Single-counter register-cached SPC700 fast
  loop with inline `$00F2` / no-op `$00F3` elision and O(1) low-page ARAM
  conflict checks, lazy S-DSP catch-up with 128-sample voice-major batching
  (`Dsp::step_samples`), O(1) lazy rate-counter event skipping and hoisted
  FIR echo loops, universal zero-mutation fixed-point idle-loop acceleration
  (covering multi-timer and `CALL`/`RET`/`JMP` wait loops), lazy power-of-two
  timer syncing, unrolled 3:2 48 kHz polyphase sinc kernels with 4-lane
  SIMD-friendly accumulation, 1:1 native 32 kHz pass-through, and compact
  `66,321`-byte atomic save states.

## Contribute

See [Contributing](CONTRIBUTING.md) for clean-room guidelines and test
commands, or run `cargo doc --no-deps --open` for the API. This crate began
in [pendulum](https://github.com/TusanHomichi/pendulum).

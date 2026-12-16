# Changelog

All notable changes to `s-apu` are documented in this file.

## [Unreleased]

## [0.2.0] - 2026-12-16

### Changed
- **Package name:** Published on crates.io as `s-apu` (`use s_apu::SnesApu;`) matching the Sony S-SMP / S-DSP hardware family naming alongside `opn2` and `sn76489`.
- **S-DSP hardware fidelity:** Replaced 16-sample BRR block buffering with hardware-accurate 4-sample BRR group decoding into a doubled 12-sample circular ring buffer (prefetched during `KON` delay 5/4/3 with zero leading-zero phase lag), added hardware 1-block non-looping (`end=1, loop=0`) `KON` kill, moved 2-sample `KON`/`KOF` polling to `T29`, and added lazy 32-slot (`T0..T31`) TDM micro-timing for mid-sample `$00F3` register reads and writes.
- **S-SMP hardware fidelity:** Fixed `CMP dp, #imm` (`0x78`, 5 cycles) and `CMP dp, dp` (`0x69`, 6 cycles) cycle counts, added full `$F0` TEST register support (bit 1 ARAM write-disable, bits 4–5 timer clock divider, bits 6–7 CPU clock divider), and implemented hardware destination dummy-read clearing on `$FD..$FF` stores (excluding `0xAF`/`0xFA`).
- **Performance (~5× faster):** Added a single-counter register-cached SPC700 fast loop with inline `$00F2` / no-op `$00F3` write elision and O(1) low-page ARAM conflict caching, zero-division 32-bit rate-counter event masks with O(1) per-batch rate-fire checks, pre-packed 256×4 Gaussian tap tables, hoisted branch-free 1-tap and 8-tap FIR echo loops, branch-free constant-envelope 128-sample voice-major `Dsp::step_samples` batching (preserving batching even with persistent `KOF` bits on already-released voices and wrap-safe per-voice `DIR` conflict checks), lazy S-DSP catch-up in `Spc700::clock_native_samples`, lazy power-of-two timer syncing, a universal zero-mutation fixed-point idle-loop accelerator (supporting arbitrary `CALL`/`RET`/`JMP` and multi-timer wait loops bit-identically), unrolled 3:2 48 kHz polyphase sinc kernels with 4-lane SIMD-friendly accumulation, and 1:1 native 32 kHz pass-through across all render/mix APIs.
- **Save-state v2:** Compacted per-voice serialized state from 60 to 44 bytes (`STATE_SIZE` reduced from `66_449` to `66_321` bytes; format version bumped to `2`).

### Added
- `SnesApu::clear_echo_buffer` and `Dsp::clear_echo_buffer` helpers for `.spc` players wanting silent echo startup.
- `Dsp::step_samples` and `Spc700::clock_native_samples` public batch synthesis APIs (bit-identical to single-sample stepping).
- Optional `.spc` file path arguments on `examples/bench` for benchmarking real soundtracks.

## [0.1.0] - 2026-12-16

### Added
- Clean-room `#![no_std]`, `#![forbid(unsafe_code)]`, zero-dependency SNES Sony S-SMP (SPC700) and S-DSP audio subsystem emulator.
- Full 256-opcode SPC700 CPU, 64 KiB ARAM, three hardware timers (8 kHz / 8 kHz / 64 kHz), `$F0` TEST timer gating, `$F1` CONTROL, `$F4..$F7` bidirectional CPUIO ports, and a clean-room 64-byte `$AA/$BB/$CC` IPL boot overlay.
- 8-voice 32 kHz S-DSP with 9-byte BRR decoding, 512-entry 11-bit Gaussian interpolation (with 15-bit wrap), `0x7800` global rate counter, ADSR and all 5 GAIN modes, 2-sample `KON`/`KOF` polling and 5-sample `KON` startup mute, `Release` BRR/ENDX continuity, 15-bit LFSR noise, `>> 5` PMON pitch modulation, per-voice clipping, and 8-tap FIR echo (16-bit wrapping on taps 0–6, clamping on tap 7).
- Zero-dependency `#![no_std]` `.spc` v0.30 parser/serializer (`SpcFile`, `SnesApu::load_spc`).
- Exact-fraction stereo resamplers (`ResampleMode::BandLimited` 32-tap Blackman-windowed sinc with doubled SoA ring buffer, plus `ResampleMode::Linear`) with `render_stereo_f32`, `render_stereo_i16`, `mix_stereo_f32`, and `mix_stereo_i16`.
- Optional `#![no_std]` output filters (`OutputFilter::DcBlock`, `SnesAnalog`, and custom `LowPass`).
- Per-voice native output (`clock_native_voices`), host 8-voice mute masks, read-only state inspection (`voice_state`, `timer_state`, `cpu_state`), and deterministic atomic binary save-state snapshots (`save_state_into`, `load_state`, `STATE_SIZE = 66_449`).
- Examples: `tone` (BRR melody + SNES FIR echo WAV), `spc` (`.spc` soundtrack WAV renderer), and `bench` (throughput benchmark).

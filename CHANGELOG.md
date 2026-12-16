# Changelog

All notable changes to `snes-apu` are documented in this file.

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

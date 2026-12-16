//! A clean-room, `#![no_std]` model of the Super Nintendo (SNES / Super Famicom)
//! audio subsystem: Sony S-SMP (SPC700 CPU, 3 hardware timers, 64 KiB ARAM,
//! clean-room `$AA/$BB/$CC` IPL boot ROM) and Sony S-DSP (8-voice BRR ADPCM +
//! Gaussian interpolation + ADSR/GAIN + LFSR noise + PMON + 8-tap FIR echo).
//!
//! # Quick start
//!
//! ```
//! use snes_apu::SnesApu;
//!
//! let mut apu = SnesApu::new();
//! // Set up a 16-sample looping BRR block in ARAM and key on Voice 0:
//! apu.cpu_mut().aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
//! apu.cpu_mut().aram[0x2000] = (11 << 4) | 0x03; // shift 11, loop + end
//! apu.cpu_mut().aram[0x2001..0x2009]
//!     .copy_from_slice(&[0x6A, 0x6A, 0x6A, 0x6A, 0xA6, 0xA6, 0xA6, 0xA6]);
//!
//! let dsp = apu.dsp_mut();
//! dsp.write_reg(0x5D, 0x1E); // DIR = $1E00
//! dsp.write_reg(0x0C, 0x7F); // MVOLL
//! dsp.write_reg(0x1C, 0x7F); // MVOLR
//! dsp.write_reg(0x6C, 0x20); // unmute, echo writes off
//! dsp.write_reg(0x00, 0x7F); // Voice 0 L/R volume
//! dsp.write_reg(0x01, 0x7F);
//! dsp.write_reg(0x03, 0x10); // Pitch = 0x1000 (1:1 at 32 kHz)
//! dsp.write_reg(0x05, 0xFF); // Fast ADSR attack
//! dsp.write_reg(0x06, 0xE0);
//! dsp.write_reg(0x4C, 0x01); // Key on Voice 0
//!
//! let mut frames = [[0.0_f32; 2]; 256];
//! apu.render_stereo_f32(48_000, &mut frames);
//! assert!(frames.iter().any(|[l, r]| l.abs() > 0.05 && l == r));
//! ```
//!
//! # Sources
//!
//! Derived strictly from public SNES hardware documentation:
//! - Sony SPC700 architecture manuals and Anomie's *SPC700 Reference*
//!   (all 256 opcodes, restoring `DIV` algorithm, `MUL` flag behavior,
//!   `TSET1`/`TCLR1` flags, `$F0`–`$FF` I/O register map, 8 kHz/64 kHz timers,
//!   and the `$AA/$BB/$CC` IPL boot protocol).
//! - Anomie's *S-DSP Register & Implementation Doc* and Martin Korth's
//!   *fullsnes* reference (9-byte BRR decoding, 512-entry 11-bit Gaussian
//!   table + 15-bit wrap, `0x7800` rate counter, ADSR/GAIN modes, 2-sample
//!   `KON`/`KOF` polling and 5-sample `KON` startup mute, `PMON` `>> 5` +
//!   14-bit clamp, per-voice accumulator clamping, and 8-tap echo FIR 16-bit
//!   wrapping on taps 0–6 with clamping on tap 7).

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

#[cfg(doctest)]
#[doc = include_str!("../README.md")]
mod readme {}

pub mod dsp;
pub mod filter;
pub mod inspect;
pub mod resample;
mod resample_sinc;
pub mod spc700;
pub mod spc_file;
pub mod state;

pub use dsp::{DSP_SAMPLE_RATE, Dsp, EnvelopeMode, VOICE_COUNT, decode_brr_block, decode_brr_into};
pub use filter::{DC_BLOCK_CUTOFF_HZ, OutputFilter, SNES_ANALOG_CUTOFF_HZ};
pub use inspect::{CpuState, TimerState, VoiceState};
pub use resample::ResampleMode;
pub use spc_file::{SPC_FILE_SIZE, SPC_HEADER_MAGIC, SpcError, SpcFile};
pub use spc700::{
    ARAM_SIZE, CLEAN_ROOM_IPL_ROM, FLAG_B, FLAG_C, FLAG_H, FLAG_I, FLAG_N, FLAG_P, FLAG_V, FLAG_Z,
    SPC_CLOCK_HZ, SPC_CYCLES_PER_DSP_SAMPLE, Spc700,
};
pub use state::{STATE_SIZE, StateError};

use filter::FilterState;
use resample::Resampler;

/// Complete SNES audio subsystem: Sony S-SMP (SPC700 + timers + 64 KiB ARAM),
/// Sony S-DSP (8-voice BRR/Gaussian/ADSR/echo), exact-fraction resampler, and
/// optional analog output filter.
#[derive(Debug, Clone)]
pub struct SnesApu {
    pub(crate) cpu: Spc700,
    pub(crate) resampler: Resampler,
    pub(crate) output_filter: FilterState,
}

impl Default for SnesApu {
    fn default() -> Self {
        Self::new()
    }
}

impl SnesApu {
    /// Creates an APU in its power-on state (IPL boot ROM active at `$FFC0`,
    /// S-DSP muted in soft reset, 32-tap Blackman-windowed sinc resampling).
    pub fn new() -> Self {
        Self {
            cpu: Spc700::new(),
            resampler: Resampler::default(),
            output_filter: FilterState::default(),
        }
    }

    /// Creates an APU initialized directly from an `.spc` v0.30 file buffer.
    pub fn from_spc_bytes(bytes: &[u8]) -> Result<Self, SpcError> {
        let mut apu = Self::new();
        apu.load_spc(bytes)?;
        Ok(apu)
    }

    /// Selects the resampling mode for [`SnesApu::render_stereo_f32`],
    /// [`SnesApu::render_stereo_i16`], [`SnesApu::mix_stereo_f32`], and
    /// [`SnesApu::mix_stereo_i16`].
    #[must_use]
    pub fn with_resample_mode(mut self, mode: ResampleMode) -> Self {
        self.set_resample_mode(mode);
        self
    }

    /// Changes the resampling mode, restarting the resampler if the mode changed.
    pub fn set_resample_mode(&mut self, mode: ResampleMode) {
        if self.resampler.mode != mode {
            self.resampler = Resampler::new(mode);
        }
    }

    /// The active resampling mode.
    pub fn resample_mode(&self) -> ResampleMode {
        self.resampler.mode
    }

    /// Selects an optional analog output filter.
    #[must_use]
    pub fn with_output_filter(mut self, filter: OutputFilter) -> Self {
        self.set_output_filter(filter);
        self
    }

    /// Changes the optional analog output filter, resetting delay state if changed.
    pub fn set_output_filter(&mut self, filter: OutputFilter) {
        if self.output_filter.kind != filter {
            self.output_filter = FilterState::new(filter);
        }
    }

    /// The active optional output filter.
    pub fn output_filter(&self) -> OutputFilter {
        self.output_filter.kind
    }

    /// Resets the S-SMP, S-DSP, ARAM, resampler, and filter delay state in place.
    /// The resample mode, output filter selection, and host voice mute mask stay.
    pub fn reset(&mut self) {
        let mode = self.resampler.mode;
        let filter = self.output_filter.kind;
        self.cpu.reset();
        self.resampler = Resampler::new(mode);
        self.output_filter = FilterState::new(filter);
    }

    /// Loads an `.spc` v0.30 snapshot directly from `bytes` (zero intermediate
    /// 64 KiB copy), preserving resample mode, output filter, and voice mutes.
    pub fn load_spc(&mut self, bytes: &[u8]) -> Result<(), SpcError> {
        let mode = self.resampler.mode;
        let filter = self.output_filter.kind;
        self.cpu.load_spc_bytes(bytes)?;
        self.resampler = Resampler::new(mode);
        self.output_filter = FilterState::new(filter);
        Ok(())
    }

    /// Loads a pre-parsed [`SpcFile`] snapshot into the APU.
    pub fn load_spc_file(&mut self, file: &SpcFile) {
        let mode = self.resampler.mode;
        let filter = self.output_filter.kind;
        self.cpu.load_spc_file(file);
        self.resampler = Resampler::new(mode);
        self.output_filter = FilterState::new(filter);
    }

    /// Zeroes the active ARAM echo buffer region `[ESA .. ESA + echo_len)` and
    /// clears the 8-tap FIR history ring.
    ///
    /// Real SNES hardware preserves ARAM echo contents across snapshots, so
    /// [`SnesApu::from_spc_bytes`] / [`SnesApu::load_spc`] leave ARAM intact by
    /// default; call this helper after loading an `.spc` file if you prefer a
    /// silent echo buffer start on snapshots with noisy stale ARAM.
    pub fn clear_echo_buffer(&mut self) {
        self.cpu.dsp.clear_echo_buffer(&mut self.cpu.aram);
    }

    /// Read-only access to the S-SMP (SPC700 CPU, timers, ARAM, S-DSP).
    pub fn cpu(&self) -> &Spc700 {
        &self.cpu
    }

    /// Mutable access to the S-SMP (SPC700 CPU, timers, ARAM, S-DSP).
    pub fn cpu_mut(&mut self) -> &mut Spc700 {
        &mut self.cpu
    }

    /// Read-only access to the S-DSP synthesizer.
    pub fn dsp(&self) -> &Dsp {
        &self.cpu.dsp
    }

    /// Mutable access to the S-DSP synthesizer.
    pub fn dsp_mut(&mut self) -> &mut Dsp {
        &mut self.cpu.dsp
    }

    /// Writes a byte from the SNES main CPU into APU I/O port `0..4` (`$2140..$2143`).
    pub fn write_cpu_port(&mut self, port: usize, value: u8) {
        self.cpu.write_cpu_port(port, value);
    }

    /// Reads a byte written by the SPC700 to APU I/O port `0..4` (`$2140..$2143`).
    pub fn read_cpu_port(&self, port: usize) -> u8 {
        self.cpu.read_cpu_port(port)
    }

    /// Sets the host 8-voice mute bitmask (bits 0..=7 mute voices 0..=7).
    pub fn set_voice_mute_mask(&mut self, mask: u8) {
        self.cpu.dsp.set_voice_mute_mask(mask);
    }

    /// Current host voice mute bitmask.
    pub fn voice_mute_mask(&self) -> u8 {
        self.cpu.dsp.voice_mute_mask()
    }

    /// Mutes or unmutes one voice (`0..8`) in the host mix.
    pub fn set_voice_muted(&mut self, voice: usize, muted: bool) {
        self.cpu.dsp.set_voice_muted(voice, muted);
    }

    /// Whether `voice` (`0..8`) is muted in the host mix.
    pub fn is_voice_muted(&self, voice: usize) -> bool {
        self.cpu.dsp.is_voice_muted(voice)
    }

    /// Read-only snapshot of S-SMP CPU registers.
    pub fn cpu_state(&self) -> CpuState {
        CpuState {
            pc: self.cpu.pc,
            a: self.cpu.a,
            x: self.cpu.x,
            y: self.cpu.y,
            sp: self.cpu.sp,
            psw: self.cpu.psw,
            halted: self.cpu.stopped,
        }
    }

    /// Read-only snapshot of S-SMP timer `index` (`0..3`).
    ///
    /// # Panics
    ///
    /// Panics when `index >= 3`.
    pub fn timer_state(&self, index: usize) -> TimerState {
        assert!(index < 3, "timer index {index} out of range");
        let t = self.cpu.timers[index];
        TimerState {
            enabled: t.enabled,
            target: t.target,
            output: t.output,
        }
    }

    /// Read-only snapshot of S-DSP voice `voice` (`0..8`).
    ///
    /// # Panics
    ///
    /// Panics when `voice >= VOICE_COUNT`.
    pub fn voice_state(&self, voice: usize) -> VoiceState {
        assert!(voice < VOICE_COUNT, "voice index {voice} out of range");
        let base = voice * 0x10;
        let regs = &self.cpu.dsp.regs;
        let v = &self.cpu.dsp.voices[voice];
        VoiceState {
            active: v.active,
            kon_delay: v.kon_delay,
            volume_left: regs[base] as i8,
            volume_right: regs[base + 1] as i8,
            pitch: u16::from_le_bytes([regs[base + 2], regs[base + 3] & 0x3F]),
            source_number: regs[base + 4],
            envelope_level: v.env as u16,
            envelope_mode: v.env_mode,
            envx: regs[base + 8],
            outx: regs[base + 9] as i8,
            brr_addr: v.brr_addr,
        }
    }

    /// Steps the S-SMP by `cycles` SPC700 cycles (`1.024 MHz`), invoking
    /// `on_sample` with each 32 kHz stereo `[left, right]` sample generated
    /// whenever 32 cycles elapse.
    pub fn step_cycles(&mut self, cycles: u32, mut on_sample: impl FnMut([i16; 2])) {
        let mut remaining = cycles;
        while remaining > 0 {
            let elapsed = self.cpu.step_instruction();
            self.cpu.cycle_accum += elapsed;
            while self.cpu.cycle_accum >= SPC_CYCLES_PER_DSP_SAMPLE {
                self.cpu.cycle_accum -= SPC_CYCLES_PER_DSP_SAMPLE;
                let sample = self.cpu.dsp.step_sample(&mut self.cpu.aram);
                on_sample(sample);
            }
            remaining = remaining.saturating_sub(elapsed);
        }
    }

    /// Generates one native 32 kHz stereo `[left, right]` 16-bit PCM sample
    /// (stepping the SPC700 by 32 cycles).
    #[inline]
    pub fn clock_native_sample(&mut self) -> [i16; 2] {
        self.cpu.step_dsp_frame()
    }

    /// Generates one native 32 kHz sample and returns `(per_voice_stereo, mixed_stereo)`.
    pub fn clock_native_voices(&mut self) -> ([[i16; 2]; VOICE_COUNT], [i16; 2]) {
        self.cpu.step_dsp_frame_voices()
    }

    /// Fills `out` with native 32 kHz 16-bit stereo PCM samples.
    pub fn clock_native_samples(&mut self, out: &mut [[i16; 2]]) {
        self.cpu.clock_native_samples(out);
    }

    /// Fills `out` with `[left, right]` normalized `f32` frames at
    /// `sample_rate_hz`, applying the active [`ResampleMode`] and
    /// [`OutputFilter`]. Calls continue seamlessly across chunks.
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn render_stereo_f32(&mut self, sample_rate_hz: u32, out: &mut [[f32; 2]]) {
        let cpu = &mut self.cpu;
        self.resampler
            .render_f32(sample_rate_hz, out, |buf| cpu.clock_native_samples(buf));
        self.output_filter.prepare(sample_rate_hz);
        if !self.output_filter.is_bypass() {
            for frame in out {
                *frame = self.output_filter.process(*frame);
            }
        }
    }

    /// Adds `gain`-scaled `[left, right]` normalized `f32` frames at
    /// `sample_rate_hz` into `out` without allocating a temporary buffer.
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn mix_stereo_f32(&mut self, sample_rate_hz: u32, gain: f32, out: &mut [[f32; 2]]) {
        let cpu = &mut self.cpu;
        let filter = &mut self.output_filter;
        filter.prepare(sample_rate_hz);
        self.resampler.mix_f32(
            sample_rate_hz,
            gain,
            out,
            |buf| cpu.clock_native_samples(buf),
            |frame| filter.process(frame),
        );
    }

    /// Fills `out` with 16-bit stereo PCM frames at `sample_rate_hz`, applying
    /// the active [`ResampleMode`] and [`OutputFilter`].
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn render_stereo_i16(&mut self, sample_rate_hz: u32, out: &mut [[i16; 2]]) {
        self.output_filter.prepare(sample_rate_hz);
        if sample_rate_hz == DSP_SAMPLE_RATE
            && !self.resampler.primed
            && self.resampler.mode == ResampleMode::Linear
            && self.output_filter.is_bypass()
        {
            self.clock_native_samples(out);
            return;
        }
        let cpu = &mut self.cpu;
        let filter = &mut self.output_filter;
        self.resampler.render_i16(
            sample_rate_hz,
            out,
            |buf| cpu.clock_native_samples(buf),
            |frame| filter.process(frame),
        );
    }

    /// Saturatingly adds `gain`-scaled 16-bit stereo PCM frames at
    /// `sample_rate_hz` into `out` without allocating a temporary buffer.
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn mix_stereo_i16(&mut self, sample_rate_hz: u32, gain: f32, out: &mut [[i16; 2]]) {
        let cpu = &mut self.cpu;
        let filter = &mut self.output_filter;
        filter.prepare(sample_rate_hz);
        self.resampler.mix_i16(
            sample_rate_hz,
            gain,
            out,
            |buf| cpu.clock_native_samples(buf),
            |frame| filter.process(frame),
        );
    }

    /// Writes the complete APU state into `out` (length [`STATE_SIZE`]).
    pub fn save_state_into(&self, out: &mut [u8]) -> Result<(), StateError> {
        state::save_into(self, out)
    }

    /// Atomically validates and restores a complete APU snapshot in place.
    /// On error, `self` is left unchanged.
    pub fn load_state(&mut self, data: &[u8]) -> Result<(), StateError> {
        state::load_into(self, data)
    }
}

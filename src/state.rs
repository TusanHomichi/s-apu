//! Deterministic, dependency-free binary save-state snapshots (`#![no_std]`).
//!
//! [`SnesApu::load_state`] validates the entire snapshot before mutating the target
//! [`SnesApu`], guaranteeing atomic error handling with zero stack copies of
//! 64 KiB ARAM.

use core::fmt;

use crate::SnesApu;
use crate::dsp::{BRR_RING_LEN, COUNTER_MODULO, EnvelopeMode, VOICE_COUNT};
use crate::filter::{FilterState, OutputFilter};
use crate::resample::{ResampleMode, Resampler};
use crate::resample_sinc::SINC_TAPS;
use crate::spc700::{ARAM_SIZE, SPC_CYCLES_PER_DSP_SAMPLE, TIMER_PERIOD_FAST, TIMER_PERIOD_SLOW};

const MAGIC: [u8; 4] = *b"SAPU";
const VERSION: u16 = 2;

/// Exact byte length of a serialized [`SnesApu`] snapshot.
pub const STATE_SIZE: usize = 66_321;

/// Error returned when saving to a wrong-sized slice or loading a corrupt
/// snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateError {
    /// The supplied buffer length did not equal [`STATE_SIZE`].
    InvalidLength { expected: usize, actual: usize },
    /// The snapshot did not start with the `"SAPU"` header magic.
    InvalidMagic,
    /// The snapshot version is not supported by this crate.
    UnsupportedVersion(u16),
    /// A serialized field failed validation.
    InvalidData(&'static str),
}

impl fmt::Display for StateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StateError::InvalidLength { expected, actual } => {
                write!(
                    f,
                    "invalid state length: expected {expected} bytes, got {actual}"
                )
            }
            StateError::InvalidMagic => write!(f, "invalid SNES APU state header magic"),
            StateError::UnsupportedVersion(v) => {
                write!(f, "unsupported SNES APU state version {v}")
            }
            StateError::InvalidData(msg) => write!(f, "invalid SNES APU state data: {msg}"),
        }
    }
}

impl core::error::Error for StateError {}

struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Writer<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn u8(&mut self, v: u8) {
        self.buf[self.pos] = v;
        self.pos += 1;
    }
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }
    fn u16(&mut self, v: u16) {
        self.buf[self.pos..self.pos + 2].copy_from_slice(&v.to_le_bytes());
        self.pos += 2;
    }
    fn i16(&mut self, v: i16) {
        self.u16(v as u16);
    }
    fn u32(&mut self, v: u32) {
        self.buf[self.pos..self.pos + 4].copy_from_slice(&v.to_le_bytes());
        self.pos += 4;
    }
    fn i32(&mut self, v: i32) {
        self.u32(v as u32);
    }
    fn u64(&mut self, v: u64) {
        self.buf[self.pos..self.pos + 8].copy_from_slice(&v.to_le_bytes());
        self.pos += 8;
    }
    fn f64(&mut self, v: f64) {
        self.u64(v.to_bits());
    }
    fn bytes(&mut self, slice: &[u8]) {
        let end = self.pos + slice.len();
        self.buf[self.pos..end].copy_from_slice(slice);
        self.pos = end;
    }
}

struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn u8(&mut self) -> u8 {
        let v = self.buf[self.pos];
        self.pos += 1;
        v
    }
    fn bool(&mut self, field: &'static str) -> Result<bool, StateError> {
        match self.u8() {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(StateError::InvalidData(field)),
        }
    }
    fn u16(&mut self) -> u16 {
        let v = u16::from_le_bytes([self.buf[self.pos], self.buf[self.pos + 1]]);
        self.pos += 2;
        v
    }
    fn i16(&mut self) -> i16 {
        self.u16() as i16
    }
    fn u32(&mut self) -> u32 {
        let v = u32::from_le_bytes([
            self.buf[self.pos],
            self.buf[self.pos + 1],
            self.buf[self.pos + 2],
            self.buf[self.pos + 3],
        ]);
        self.pos += 4;
        v
    }
    fn i32(&mut self) -> i32 {
        self.u32() as i32
    }
    fn u64(&mut self) -> u64 {
        let mut b = [0u8; 8];
        b.copy_from_slice(&self.buf[self.pos..self.pos + 8]);
        self.pos += 8;
        u64::from_le_bytes(b)
    }
    fn f64(&mut self, field: &'static str) -> Result<f64, StateError> {
        let v = f64::from_bits(self.u64());
        if !v.is_finite() || v.abs() > 1e6 {
            return Err(StateError::InvalidData(field));
        }
        Ok(v)
    }
    fn skip(&mut self, n: usize) {
        self.pos += n;
    }
    fn slice(&mut self, n: usize) -> &'a [u8] {
        let s = &self.buf[self.pos..self.pos + n];
        self.pos += n;
        s
    }
}

pub(crate) fn save_into(apu: &SnesApu, out: &mut [u8]) -> Result<(), StateError> {
    if out.len() != STATE_SIZE {
        return Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: out.len(),
        });
    }
    let cpu = &apu.cpu;
    let dsp = &cpu.dsp;
    let mut w = Writer::new(out);

    // Header: 8 bytes
    w.bytes(&MAGIC);
    w.u16(VERSION);
    w.u16(0);

    // CPU & I/O: 48 bytes
    w.u16(cpu.pc);
    w.u8(cpu.a);
    w.u8(cpu.x);
    w.u8(cpu.y);
    w.u8(cpu.sp);
    w.u8(cpu.psw);
    w.bool(cpu.stopped);
    w.u8(cpu.test_reg);
    w.u8(cpu.dsp_addr);
    w.u8(cpu.control);
    w.u8(0);
    w.bytes(&cpu.cpu_in);
    w.bytes(&cpu.cpu_out);
    w.u32(cpu.cycle_accum);
    for t in &cpu.timers {
        w.bool(t.enabled);
        w.u8(t.target);
        w.u32(t.stage1_accum);
        w.u8(t.stage2);
        w.u8(t.output);
    }

    // ARAM: 65,536 bytes
    w.bytes(&cpu.aram);

    // S-DSP: 560 bytes
    w.bytes(&dsp.regs);
    w.u8(dsp.kon_pending);
    w.bool(dsp.every_other_sample);
    w.u8(dsp.fir_pos);
    w.u8(dsp.voice_mute_mask);
    w.u32(dsp.counter);
    w.i32(dsp.noise);
    w.u16(dsp.echo_pos);
    w.u16(dsp.echo_len);
    for &v in &dsp.fir_l[..8] {
        w.i32(v);
    }
    for &v in &dsp.fir_r[..8] {
        w.i32(v);
    }
    for voice in &dsp.voices {
        w.bool(voice.active);
        w.u8(voice.kon_delay);
        w.u16(voice.brr_addr);
        w.u8(voice.brr_offset);
        w.u8(voice.brr_pos);
        for &s in &voice.brr_buf[..BRR_RING_LEN] {
            w.i16(s);
        }
        w.u16(voice.interp_pos);
        w.i32(voice.prev1);
        w.i32(voice.prev2);
        w.u16(voice.env as u16);
        let mode_tag = match voice.env_mode {
            EnvelopeMode::Attack => 0,
            EnvelopeMode::Decay => 1,
            EnvelopeMode::Sustain => 2,
            EnvelopeMode::Release => 3,
        };
        w.u8(mode_tag);
        w.u8(0);
    }

    // Resampler: 144 bytes
    let rmode = match apu.resampler.mode {
        ResampleMode::BandLimited => 0,
        ResampleMode::Linear => 1,
    };
    w.u8(rmode);
    w.bool(apu.resampler.primed);
    w.u8(apu.resampler.write_pos);
    w.u8(0);
    w.u32(apu.resampler.rate_hz);
    w.u64(apu.resampler.phase_num);
    for &[l, r] in &apu.resampler.history {
        w.i16(l);
        w.i16(r);
    }

    // Output filter: 25 bytes
    let (ftag, fcut) = match apu.output_filter.kind {
        OutputFilter::None => (0u8, 0u32),
        OutputFilter::DcBlock => (1, 0),
        OutputFilter::SnesAnalog => (2, 0),
        OutputFilter::LowPass { cutoff_hz } => (3, cutoff_hz),
    };
    w.u8(ftag);
    w.u32(fcut);
    w.u32(apu.output_filter.rate_hz);
    for &z in &apu.output_filter.z1 {
        w.f64(z);
    }

    debug_assert_eq!(w.pos, STATE_SIZE);
    Ok(())
}

/// Validates every field of `data` without mutating any state.
fn validate(data: &[u8]) -> Result<(), StateError> {
    if data.len() != STATE_SIZE {
        return Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: data.len(),
        });
    }
    let mut r = Reader::new(data);
    if r.slice(4) != MAGIC {
        return Err(StateError::InvalidMagic);
    }
    let version = r.u16();
    if version != VERSION {
        return Err(StateError::UnsupportedVersion(version));
    }
    if r.u16() != 0 {
        return Err(StateError::InvalidData("header flags"));
    }

    // CPU & I/O
    r.skip(7); // pc, a, x, y, sp, psw
    let _ = r.bool("cpu.stopped")?;
    r.skip(2); // test_reg, dsp_addr
    let control = r.u8();
    if control & !0x87 != 0 {
        return Err(StateError::InvalidData("cpu.control"));
    }
    r.skip(1 + 4 + 4); // pad, cpu_in, cpu_out
    let cycle_accum = r.u32();
    if cycle_accum >= SPC_CYCLES_PER_DSP_SAMPLE * 2 {
        return Err(StateError::InvalidData("cpu.cycle_accum"));
    }
    for (idx, period) in [TIMER_PERIOD_SLOW, TIMER_PERIOD_SLOW, TIMER_PERIOD_FAST]
        .into_iter()
        .enumerate()
    {
        let _ = r.bool("timer.enabled")?;
        r.skip(1); // target
        let accum = r.u32();
        if accum >= period {
            return Err(StateError::InvalidData(if idx == 2 {
                "timer2.stage1_accum"
            } else {
                "timer.stage1_accum"
            }));
        }
        r.skip(1); // stage2
        let output = r.u8();
        if output > 0x0F {
            return Err(StateError::InvalidData("timer.output"));
        }
    }

    // ARAM
    r.skip(ARAM_SIZE);

    // S-DSP
    r.skip(128 + 1); // regs, kon_pending
    let _ = r.bool("dsp.every_other_sample")?;
    if r.u8() >= 8 {
        return Err(StateError::InvalidData("dsp.fir_pos"));
    }
    r.skip(1); // voice_mute_mask
    if r.u32() >= COUNTER_MODULO {
        return Err(StateError::InvalidData("dsp.counter"));
    }
    let noise = r.i32();
    if !(0..=0x7FFF).contains(&noise) {
        return Err(StateError::InvalidData("dsp.noise"));
    }
    let echo_pos = r.u16();
    let echo_len = r.u16();
    if !(4..=(15 << 11)).contains(&echo_len) || (echo_len & 3) != 0 || (echo_pos & 3) != 0 {
        return Err(StateError::InvalidData("dsp.echo_len/pos"));
    }
    if echo_pos >= echo_len {
        return Err(StateError::InvalidData("dsp.echo_pos"));
    }
    for _ in 0..16 {
        let v = r.i32();
        if v.unsigned_abs() > 32_768 {
            return Err(StateError::InvalidData("dsp.fir"));
        }
    }
    for _ in 0..VOICE_COUNT {
        let _ = r.bool("voice.active")?;
        if r.u8() > 5 {
            return Err(StateError::InvalidData("voice.kon_delay"));
        }
        r.skip(2); // brr_addr
        if !matches!(r.u8(), 1 | 3 | 5 | 7) {
            return Err(StateError::InvalidData("voice.brr_offset"));
        }
        if !matches!(r.u8(), 0 | 4 | 8) {
            return Err(StateError::InvalidData("voice.brr_pos"));
        }
        r.skip(BRR_RING_LEN * 2); // brr_buf[0..12]
        if r.u16() >= 0x4000 {
            return Err(StateError::InvalidData("voice.interp_pos"));
        }
        if r.i32().unsigned_abs() > 32_768 || r.i32().unsigned_abs() > 32_768 {
            return Err(StateError::InvalidData("voice.prev"));
        }
        if r.u16() > 0x7FF {
            return Err(StateError::InvalidData("voice.env"));
        }
        if r.u8() > 3 {
            return Err(StateError::InvalidData("voice.env_mode"));
        }
        r.skip(1);
    }

    // Resampler
    if r.u8() > 1 {
        return Err(StateError::InvalidData("resampler.mode"));
    }
    let primed = r.bool("resampler.primed")?;
    if usize::from(r.u8()) >= SINC_TAPS {
        return Err(StateError::InvalidData("resampler.write_pos"));
    }
    r.skip(1);
    let rate_hz = r.u32();
    let phase_num = r.u64();
    if primed {
        if rate_hz == 0 || phase_num >= u64::from(rate_hz) {
            return Err(StateError::InvalidData("resampler.phase"));
        }
    } else if rate_hz != 0 || phase_num != 0 {
        return Err(StateError::InvalidData("unprimed resampler"));
    }
    r.skip(SINC_TAPS * 4);

    // Output filter
    if r.u8() > 3 {
        return Err(StateError::InvalidData("filter.kind"));
    }
    r.skip(8); // cutoff, rate_hz
    let _ = r.f64("filter.z1[0]")?;
    let _ = r.f64("filter.z1[1]")?;

    debug_assert_eq!(r.pos, STATE_SIZE);
    Ok(())
}

/// Atomically validates and restores a snapshot into `apu` in place.
pub(crate) fn load_into(apu: &mut SnesApu, data: &[u8]) -> Result<(), StateError> {
    validate(data)?;

    let mut r = Reader::new(data);
    r.skip(8); // verified header

    let cpu = &mut apu.cpu;
    cpu.pc = r.u16();
    cpu.a = r.u8();
    cpu.x = r.u8();
    cpu.y = r.u8();
    cpu.sp = r.u8();
    cpu.psw = r.u8();
    cpu.stopped = r.u8() != 0;
    cpu.test_reg = r.u8();
    cpu.dsp_addr = r.u8();
    cpu.control = r.u8();
    r.skip(1);
    cpu.cpu_in.copy_from_slice(r.slice(4));
    cpu.cpu_out.copy_from_slice(r.slice(4));
    cpu.cycle_accum = r.u32();
    cpu.timer_pending = 0;
    for t in &mut cpu.timers {
        t.enabled = r.u8() != 0;
        t.target = r.u8();
        t.stage1_accum = r.u32();
        t.stage2 = r.u8();
        t.output = r.u8();
    }

    cpu.aram.copy_from_slice(r.slice(ARAM_SIZE));

    let dsp = &mut cpu.dsp;
    dsp.regs.copy_from_slice(r.slice(128));
    dsp.kon_pending = r.u8();
    dsp.every_other_sample = r.u8() != 0;
    dsp.fir_pos = r.u8();
    dsp.voice_mute_mask = r.u8();
    dsp.counter = r.u32();
    dsp.noise = r.i32();
    dsp.echo_pos = r.u16();
    dsp.echo_len = r.u16();
    for slot in &mut dsp.fir_l[..8] {
        *slot = r.i32();
    }
    for slot in &mut dsp.fir_r[..8] {
        *slot = r.i32();
    }
    for voice in &mut dsp.voices {
        voice.active = r.u8() != 0;
        voice.kon_delay = r.u8();
        voice.brr_addr = r.u16();
        voice.brr_offset = r.u8();
        voice.brr_pos = r.u8();
        for s in &mut voice.brr_buf[..BRR_RING_LEN] {
            *s = r.i16();
        }
        voice.mirror_brr_ring();
        voice.interp_pos = r.u16();
        voice.prev1 = r.i32();
        voice.prev2 = r.i32();
        voice.env = i32::from(r.u16());
        voice.env_mode = match r.u8() {
            0 => EnvelopeMode::Attack,
            1 => EnvelopeMode::Decay,
            2 => EnvelopeMode::Sustain,
            _ => EnvelopeMode::Release,
        };
        r.skip(1);
    }
    dsp.rebuild_caches();

    let rmode = match r.u8() {
        0 => ResampleMode::BandLimited,
        _ => ResampleMode::Linear,
    };
    let primed = r.u8() != 0;
    let write_pos = r.u8();
    r.skip(1);
    let rate_hz = r.u32();
    let phase_num = r.u64();
    let mut resampler = Resampler::new(rmode);
    resampler.primed = primed;
    resampler.write_pos = write_pos;
    resampler.rate_hz = rate_hz;
    resampler.phase_num = phase_num;
    for slot in &mut resampler.history {
        *slot = [r.i16(), r.i16()];
    }
    resampler.rebuild_rings_from_history();
    apu.resampler = resampler;

    let ftag = r.u8();
    let fcut = r.u32();
    let frate = r.u32();
    let z1 = [f64::from_bits(r.u64()), f64::from_bits(r.u64())];
    let fkind = match ftag {
        0 => OutputFilter::None,
        1 => OutputFilter::DcBlock,
        2 => OutputFilter::SnesAnalog,
        _ => OutputFilter::LowPass { cutoff_hz: fcut },
    };
    let mut filter = FilterState::new(fkind);
    filter.rate_hz = frate;
    filter.z1 = z1;
    filter.recompute_coefficients();
    apu.output_filter = filter;

    debug_assert_eq!(r.pos, STATE_SIZE);
    Ok(())
}

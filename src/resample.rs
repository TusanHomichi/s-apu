//! Exact-fraction stereo resampling from the S-DSP native 32 kHz rate to any
//! host output sample rate (`#![no_std]`, zero heap allocation).

use crate::dsp::{DSP_BATCH_MAX, DSP_SAMPLE_RATE};
use crate::resample_sinc::{SINC_48K, SINC_PHASES, SINC_TABLE, SINC_TAPS};

const INV_I16_SCALE: f32 = 1.0 / 32_768.0;

/// Zero-allocation stack buffer that pulls exact native 32 kHz chunks from
/// `fill_native` (`clock_native_samples`) without ever over-advancing past the
/// exact sample count needed for the current output slice.
struct NativeBatcher<F> {
    fill: F,
    buf: [[i16; 2]; DSP_BATCH_MAX],
    pos: usize,
    len: usize,
    remaining: usize,
}

impl<F: FnMut(&mut [[i16; 2]])> NativeBatcher<F> {
    #[inline]
    fn new(fill: F, total_needed: usize) -> Self {
        Self {
            fill,
            buf: [[0; 2]; DSP_BATCH_MAX],
            pos: 0,
            len: 0,
            remaining: total_needed,
        }
    }

    #[inline(always)]
    fn next(&mut self) -> [i16; 2] {
        if self.pos == self.len {
            let take = self.remaining.min(DSP_BATCH_MAX);
            debug_assert!(take > 0);
            (self.fill)(&mut self.buf[..take]);
            self.pos = 0;
            self.len = take;
            self.remaining -= take;
        }
        let s = self.buf[self.pos];
        self.pos += 1;
        s
    }
}

/// Resampling quality mode for [`crate::SnesApu::render_stereo_f32`],
/// [`crate::SnesApu::render_stereo_i16`], [`crate::SnesApu::mix_stereo_f32`],
/// and [`crate::SnesApu::mix_stereo_i16`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ResampleMode {
    /// 32-tap Blackman-windowed sinc interpolation (default): removes 32 kHz
    /// upsampling imaging mirrors cleanly with >73 dB stopband rejection
    /// (16 native samples group delay).
    #[default]
    BandLimited,
    /// Linear interpolation between adjacent 32 kHz native samples (lowest
    /// latency and CPU cost).
    Linear,
}

/// Exact-fraction resampler with doubled SoA `f32` ring buffers for
/// wrap-free, SIMD-friendly 32-tap sinc convolution.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Resampler {
    pub(crate) mode: ResampleMode,
    pub(crate) rate_hz: u32,
    pub(crate) phase_num: u64,
    pub(crate) primed: bool,
    pub(crate) write_pos: u8,
    pub(crate) history: [[i16; 2]; SINC_TAPS],
    ring_l: [f32; SINC_TAPS * 2],
    ring_r: [f32; SINC_TAPS * 2],
}

impl Default for Resampler {
    fn default() -> Self {
        Self::new(ResampleMode::BandLimited)
    }
}

impl Resampler {
    pub(crate) fn new(mode: ResampleMode) -> Self {
        Self {
            mode,
            rate_hz: 0,
            phase_num: 0,
            primed: false,
            write_pos: 0,
            history: [[0; 2]; SINC_TAPS],
            ring_l: [0.0; SINC_TAPS * 2],
            ring_r: [0.0; SINC_TAPS * 2],
        }
    }

    pub(crate) fn rebuild_rings_from_history(&mut self) {
        for (i, &[l, r]) in self.history.iter().enumerate() {
            let fl = f32::from(l) * INV_I16_SCALE;
            let fr = f32::from(r) * INV_I16_SCALE;
            self.ring_l[i] = fl;
            self.ring_l[i + SINC_TAPS] = fl;
            self.ring_r[i] = fr;
            self.ring_r[i + SINC_TAPS] = fr;
        }
    }

    #[inline]
    fn push_sample(&mut self, sample: [i16; 2]) {
        let pos = usize::from(self.write_pos) & (SINC_TAPS - 1);
        self.history[pos] = sample;
        let fl = f32::from(sample[0]) * INV_I16_SCALE;
        let fr = f32::from(sample[1]) * INV_I16_SCALE;
        self.ring_l[pos] = fl;
        self.ring_l[pos + SINC_TAPS] = fl;
        self.ring_r[pos] = fr;
        self.ring_r[pos + SINC_TAPS] = fr;
        self.write_pos = ((pos + 1) & (SINC_TAPS - 1)) as u8;
    }

    fn prepare(&mut self, rate_hz: u32, mut fill_native: impl FnMut(&mut [[i16; 2]])) {
        assert!(rate_hz > 0, "the output sample rate must be positive");
        if !self.primed {
            self.primed = true;
            self.rate_hz = rate_hz;
            self.phase_num = 0;
            self.write_pos = 0;
            match self.mode {
                ResampleMode::Linear => {
                    let mut init = [[0i16; 2]; 2];
                    fill_native(&mut init);
                    self.push_sample(init[0]);
                    self.push_sample(init[1]);
                }
                ResampleMode::BandLimited => {
                    // Fill first half with initial sample so steady DC starts cleanly,
                    // then prime the causal lookahead half.
                    let mut init = [[0i16; 2]; SINC_TAPS / 2 + 1];
                    fill_native(&mut init);
                    for _ in 0..(SINC_TAPS / 2) {
                        self.push_sample(init[0]);
                    }
                    for &s in &init[1..] {
                        self.push_sample(s);
                    }
                }
            }
        } else if self.rate_hz != rate_hz {
            let old_denom = u128::from(self.rate_hz);
            let new_denom = u128::from(rate_hz);
            self.phase_num = ((u128::from(self.phase_num) * new_denom) / old_denom) as u64;
            self.rate_hz = rate_hz;
        }
    }

    #[inline]
    fn exact_native_needed(&self, rate_hz: u32, out_frames: usize) -> usize {
        ((u128::from(self.phase_num) + u128::from(out_frames as u64) * u128::from(DSP_SAMPLE_RATE))
            / u128::from(rate_hz)) as usize
    }

    #[inline]
    fn sample_linear(&self, frac: f32) -> [f32; 2] {
        let newest = (usize::from(self.write_pos) + SINC_TAPS - 1) & (SINC_TAPS - 1);
        let prev = (newest + SINC_TAPS - 1) & (SINC_TAPS - 1);
        let inv = 1.0 - frac;
        [
            self.ring_l[prev] * inv + self.ring_l[newest] * frac,
            self.ring_r[prev] * inv + self.ring_r[newest] * frac,
        ]
    }

    #[inline(always)]
    fn sample_sinc_kernel(&self, kernel: &[f32; SINC_TAPS]) -> [f32; 2] {
        let start = usize::from(self.write_pos) & (SINC_TAPS - 1);
        let sl = &self.ring_l[start..start + SINC_TAPS];
        let sr = &self.ring_r[start..start + SINC_TAPS];

        // 4 independent lanes allow LLVM to emit packed SIMD multiply-add
        // without violating strict IEEE-754 non-associativity.
        let mut l = [0.0_f32; 4];
        let mut r = [0.0_f32; 4];
        let mut i = 0usize;
        while i < SINC_TAPS {
            for lane in 0..4 {
                let w = kernel[i + lane];
                l[lane] += sl[i + lane] * w;
                r[lane] += sr[i + lane] * w;
            }
            i += 4;
        }
        [(l[0] + l[1]) + (l[2] + l[3]), (r[0] + r[1]) + (r[2] + r[3])]
    }

    #[inline(always)]
    fn is_exact_48k_polyphase(&self, rate_hz: u32) -> bool {
        rate_hz == 48_000
            && (self.phase_num == 0 || self.phase_num == 16_000 || self.phase_num == 32_000)
    }

    /// Steps one 48 kHz output frame using the exact 3:2 polyphase sinc kernel
    /// (`phase_num` cycles `0 -> 32_000 -> 16_000 -> 0`).
    #[inline(always)]
    fn step_sinc_48k(&mut self, next_native: &mut impl FnMut() -> [i16; 2]) -> [f32; 2] {
        let (kernel_idx, next_phase, push) = match self.phase_num {
            0 => (0usize, 32_000u64, false),
            16_000 => (1, 0, true),
            _ => (2, 16_000, true), // 32_000
        };
        let out = self.sample_sinc_kernel(&SINC_48K[kernel_idx]);
        self.phase_num = next_phase;
        if push {
            let s = next_native();
            self.push_sample(s);
        }
        out
    }

    #[inline]
    fn sample_sinc(&self, frac: f32) -> [f32; 2] {
        let scaled = frac * (SINC_PHASES as f32);
        let idx = (scaled as usize).min(SINC_PHASES - 1);
        let sub = scaled - (idx as f32);
        let inv_sub = 1.0 - sub;
        let k0 = &SINC_TABLE[idx];
        let k1 = &SINC_TABLE[idx + 1];

        let start = usize::from(self.write_pos) & (SINC_TAPS - 1);
        let sl = &self.ring_l[start..start + SINC_TAPS];
        let sr = &self.ring_r[start..start + SINC_TAPS];

        let mut l = [0.0_f32; 4];
        let mut r = [0.0_f32; 4];
        let mut i = 0usize;
        while i < SINC_TAPS {
            for lane in 0..4 {
                let w = k0[i + lane] * inv_sub + k1[i + lane] * sub;
                l[lane] += sl[i + lane] * w;
                r[lane] += sr[i + lane] * w;
            }
            i += 4;
        }
        [(l[0] + l[1]) + (l[2] + l[3]), (r[0] + r[1]) + (r[2] + r[3])]
    }

    #[inline]
    fn advance_phase(&mut self, step: u64, denom: u64, next_native: &mut impl FnMut() -> [i16; 2]) {
        self.phase_num += step;
        while self.phase_num >= denom {
            self.phase_num -= denom;
            let s = next_native();
            self.push_sample(s);
        }
    }

    pub(crate) fn render_f32(
        &mut self,
        rate_hz: u32,
        out: &mut [[f32; 2]],
        mut fill_native: impl FnMut(&mut [[i16; 2]]),
    ) {
        if out.is_empty() {
            return;
        }
        if rate_hz == DSP_SAMPLE_RATE && !self.primed && self.mode == ResampleMode::Linear {
            // Exact 1:1 native 32 kHz pass-through with zero latency!
            let mut buf = [[0i16; 2]; DSP_BATCH_MAX];
            for chunk in out.chunks_mut(DSP_BATCH_MAX) {
                let n = chunk.len();
                fill_native(&mut buf[..n]);
                for (dst, &[l, r]) in chunk.iter_mut().zip(&buf[..n]) {
                    *dst = [f32::from(l) * INV_I16_SCALE, f32::from(r) * INV_I16_SCALE];
                }
            }
            return;
        }
        self.prepare(rate_hz, &mut fill_native);
        let needed = self.exact_native_needed(rate_hz, out.len());
        let mut batch = NativeBatcher::new(fill_native, needed);
        let mut next_native = || batch.next();
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
            ResampleMode::BandLimited if self.is_exact_48k_polyphase(rate_hz) => {
                let mut rest = out;
                while !rest.is_empty() && self.phase_num != 0 {
                    rest[0] = self.step_sinc_48k(&mut next_native);
                    rest = &mut rest[1..];
                }
                let (chunks, rem) = rest.as_chunks_mut::<3>();
                for tri in chunks {
                    tri[0] = self.sample_sinc_kernel(&SINC_48K[0]);
                    tri[1] = self.sample_sinc_kernel(&SINC_48K[2]);
                    let s0 = next_native();
                    self.push_sample(s0);
                    tri[2] = self.sample_sinc_kernel(&SINC_48K[1]);
                    let s1 = next_native();
                    self.push_sample(s1);
                }
                for frame in rem {
                    *frame = self.step_sinc_48k(&mut next_native);
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    *frame = self.sample_sinc(frac);
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
            ResampleMode::Linear => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    *frame = self.sample_linear(frac);
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
        }
    }

    pub(crate) fn mix_f32(
        &mut self,
        rate_hz: u32,
        gain: f32,
        out: &mut [[f32; 2]],
        mut fill_native: impl FnMut(&mut [[i16; 2]]),
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        if out.is_empty() {
            return;
        }
        if rate_hz == DSP_SAMPLE_RATE && !self.primed && self.mode == ResampleMode::Linear {
            let mut buf = [[0i16; 2]; DSP_BATCH_MAX];
            for chunk in out.chunks_mut(DSP_BATCH_MAX) {
                let n = chunk.len();
                fill_native(&mut buf[..n]);
                for (dst, &[l, r]) in chunk.iter_mut().zip(&buf[..n]) {
                    let [fl, fr] =
                        post([f32::from(l) * INV_I16_SCALE, f32::from(r) * INV_I16_SCALE]);
                    dst[0] += fl * gain;
                    dst[1] += fr * gain;
                }
            }
            return;
        }
        self.prepare(rate_hz, &mut fill_native);
        let needed = self.exact_native_needed(rate_hz, out.len());
        let mut batch = NativeBatcher::new(fill_native, needed);
        let mut next_native = || batch.next();
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
            ResampleMode::BandLimited if self.is_exact_48k_polyphase(rate_hz) => {
                for frame in out {
                    let [l, r] = post(self.step_sinc_48k(&mut next_native));
                    frame[0] += l * gain;
                    frame[1] += r * gain;
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    let [l, r] = post(self.sample_sinc(frac));
                    frame[0] += l * gain;
                    frame[1] += r * gain;
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
            ResampleMode::Linear => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    let [l, r] = post(self.sample_linear(frac));
                    frame[0] += l * gain;
                    frame[1] += r * gain;
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
        }
    }

    pub(crate) fn render_i16(
        &mut self,
        rate_hz: u32,
        out: &mut [[i16; 2]],
        mut fill_native: impl FnMut(&mut [[i16; 2]]),
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        if out.is_empty() {
            return;
        }
        if rate_hz == DSP_SAMPLE_RATE && !self.primed && self.mode == ResampleMode::Linear {
            let mut buf = [[0i16; 2]; DSP_BATCH_MAX];
            for chunk in out.chunks_mut(DSP_BATCH_MAX) {
                let n = chunk.len();
                fill_native(&mut buf[..n]);
                for (dst, &[l, r]) in chunk.iter_mut().zip(&buf[..n]) {
                    let [fl, fr] =
                        post([f32::from(l) * INV_I16_SCALE, f32::from(r) * INV_I16_SCALE]);
                    *dst = [f32_to_i16(fl), f32_to_i16(fr)];
                }
            }
            return;
        }
        self.prepare(rate_hz, &mut fill_native);
        let needed = self.exact_native_needed(rate_hz, out.len());
        let mut batch = NativeBatcher::new(fill_native, needed);
        let mut next_native = || batch.next();
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
            ResampleMode::BandLimited if self.is_exact_48k_polyphase(rate_hz) => {
                let mut rest = out;
                while !rest.is_empty() && self.phase_num != 0 {
                    let [l, r] = post(self.step_sinc_48k(&mut next_native));
                    rest[0] = [f32_to_i16(l), f32_to_i16(r)];
                    rest = &mut rest[1..];
                }
                let (chunks, rem) = rest.as_chunks_mut::<3>();
                for tri in chunks {
                    let [l0, r0] = post(self.sample_sinc_kernel(&SINC_48K[0]));
                    tri[0] = [f32_to_i16(l0), f32_to_i16(r0)];
                    let [l1, r1] = post(self.sample_sinc_kernel(&SINC_48K[2]));
                    tri[1] = [f32_to_i16(l1), f32_to_i16(r1)];
                    let s0 = next_native();
                    self.push_sample(s0);
                    let [l2, r2] = post(self.sample_sinc_kernel(&SINC_48K[1]));
                    tri[2] = [f32_to_i16(l2), f32_to_i16(r2)];
                    let s1 = next_native();
                    self.push_sample(s1);
                }
                for frame in rem {
                    let [l, r] = post(self.step_sinc_48k(&mut next_native));
                    *frame = [f32_to_i16(l), f32_to_i16(r)];
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    let [l, r] = post(self.sample_sinc(frac));
                    *frame = [f32_to_i16(l), f32_to_i16(r)];
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
            ResampleMode::Linear => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    let [l, r] = post(self.sample_linear(frac));
                    *frame = [f32_to_i16(l), f32_to_i16(r)];
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
        }
    }

    pub(crate) fn mix_i16(
        &mut self,
        rate_hz: u32,
        gain: f32,
        out: &mut [[i16; 2]],
        mut fill_native: impl FnMut(&mut [[i16; 2]]),
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        if out.is_empty() {
            return;
        }
        if rate_hz == DSP_SAMPLE_RATE && !self.primed && self.mode == ResampleMode::Linear {
            let mut buf = [[0i16; 2]; DSP_BATCH_MAX];
            for chunk in out.chunks_mut(DSP_BATCH_MAX) {
                let n = chunk.len();
                fill_native(&mut buf[..n]);
                for (dst, &[l, r]) in chunk.iter_mut().zip(&buf[..n]) {
                    let [fl, fr] =
                        post([f32::from(l) * INV_I16_SCALE, f32::from(r) * INV_I16_SCALE]);
                    dst[0] = dst[0].saturating_add(f32_to_i16(fl * gain));
                    dst[1] = dst[1].saturating_add(f32_to_i16(fr * gain));
                }
            }
            return;
        }
        self.prepare(rate_hz, &mut fill_native);
        let needed = self.exact_native_needed(rate_hz, out.len());
        let mut batch = NativeBatcher::new(fill_native, needed);
        let mut next_native = || batch.next();
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
            ResampleMode::BandLimited if self.is_exact_48k_polyphase(rate_hz) => {
                for frame in out {
                    let [l, r] = post(self.step_sinc_48k(&mut next_native));
                    frame[0] = frame[0].saturating_add(f32_to_i16(l * gain));
                    frame[1] = frame[1].saturating_add(f32_to_i16(r * gain));
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    let [l, r] = post(self.sample_sinc(frac));
                    frame[0] = frame[0].saturating_add(f32_to_i16(l * gain));
                    frame[1] = frame[1].saturating_add(f32_to_i16(r * gain));
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
            ResampleMode::Linear => {
                for frame in out {
                    let frac = (self.phase_num as f64 * inv_denom) as f32;
                    let [l, r] = post(self.sample_linear(frac));
                    frame[0] = frame[0].saturating_add(f32_to_i16(l * gain));
                    frame[1] = frame[1].saturating_add(f32_to_i16(r * gain));
                    self.advance_phase(step, denom, &mut next_native);
                }
            }
        }
    }
}

#[inline]
fn f32_to_i16(sample: f32) -> i16 {
    let scaled = f64::from(sample) * 32_768.0;
    let rounded = if scaled >= 0.0 {
        scaled + 0.5
    } else {
        scaled - 0.5
    };
    rounded.clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16
}

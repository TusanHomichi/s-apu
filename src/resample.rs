//! Exact-fraction stereo resampling from the S-DSP native 32 kHz rate to any
//! host output sample rate (`#![no_std]`, zero heap allocation).

use crate::dsp::DSP_SAMPLE_RATE;
use crate::resample_sinc::{SINC_PHASES, SINC_TABLE, SINC_TAPS};

const INV_I16_SCALE: f32 = 1.0 / 32_768.0;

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

    fn prepare(&mut self, rate_hz: u32, mut next_native: impl FnMut() -> [i16; 2]) {
        assert!(rate_hz > 0, "the output sample rate must be positive");
        if !self.primed {
            self.primed = true;
            self.rate_hz = rate_hz;
            self.phase_num = 0;
            self.write_pos = 0;
            match self.mode {
                ResampleMode::Linear => {
                    let s0 = next_native();
                    let s1 = next_native();
                    self.push_sample(s0);
                    self.push_sample(s1);
                }
                ResampleMode::BandLimited => {
                    // Fill first half with initial sample so steady DC starts cleanly,
                    // then prime the causal lookahead half.
                    let first = next_native();
                    for _ in 0..(SINC_TAPS / 2) {
                        self.push_sample(first);
                    }
                    for _ in 0..(SINC_TAPS / 2) {
                        let s = next_native();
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
    fn sample_linear(&self, frac: f32) -> [f32; 2] {
        let newest = (usize::from(self.write_pos) + SINC_TAPS - 1) & (SINC_TAPS - 1);
        let prev = (newest + SINC_TAPS - 1) & (SINC_TAPS - 1);
        let inv = 1.0 - frac;
        [
            self.ring_l[prev] * inv + self.ring_l[newest] * frac,
            self.ring_r[prev] * inv + self.ring_r[newest] * frac,
        ]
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

        let mut acc_l = 0.0_f32;
        let mut acc_r = 0.0_f32;
        for i in 0..SINC_TAPS {
            let w = k0[i] * inv_sub + k1[i] * sub;
            acc_l += sl[i] * w;
            acc_r += sr[i] * w;
        }
        [acc_l, acc_r]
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
        mut next_native: impl FnMut() -> [i16; 2],
    ) {
        if out.is_empty() {
            return;
        }
        if rate_hz == DSP_SAMPLE_RATE && !self.primed && self.mode == ResampleMode::Linear {
            // Exact 1:1 native 32 kHz pass-through with zero latency!
            for frame in out {
                let [l, r] = next_native();
                *frame = [f32::from(l) * INV_I16_SCALE, f32::from(r) * INV_I16_SCALE];
            }
            return;
        }
        self.prepare(rate_hz, &mut next_native);
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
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
        mut next_native: impl FnMut() -> [i16; 2],
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        if out.is_empty() {
            return;
        }
        self.prepare(rate_hz, &mut next_native);
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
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
        mut next_native: impl FnMut() -> [i16; 2],
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        if out.is_empty() {
            return;
        }
        self.prepare(rate_hz, &mut next_native);
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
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
        mut next_native: impl FnMut() -> [i16; 2],
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        if out.is_empty() {
            return;
        }
        self.prepare(rate_hz, &mut next_native);
        let step = u64::from(DSP_SAMPLE_RATE);
        let denom = u64::from(rate_hz);
        let inv_denom = 1.0 / (denom as f64);
        match self.mode {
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

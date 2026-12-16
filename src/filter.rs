//! Optional SNES analog output filters (`#![no_std]`).
//!
//! Real SNES hardware AC-couples and gently low-pass filters the 32 kHz S-DSP
//! DAC output on the SHVC-SOUND / console motherboard. Filtering is off by
//! default ([`OutputFilter::None`]) so raw digital output remains bit-exact
//! unless a host opts in.

use core::f64::consts::{FRAC_PI_2, PI};

/// Cutoff frequency of [`OutputFilter::DcBlock`] (1st-order AC-coupling high-pass).
pub const DC_BLOCK_CUTOFF_HZ: u32 = 5;

/// Cutoff frequency of [`OutputFilter::SnesAnalog`] (1st-order RC low-pass
/// modeling the SNES SHVC-SOUND DAC reconstruction stage).
pub const SNES_ANALOG_CUTOFF_HZ: u32 = 14_500;

/// Optional analog post-filter applied by [`crate::SnesApu::render_stereo_f32`],
/// [`crate::SnesApu::render_stereo_i16`], [`crate::SnesApu::mix_stereo_f32`],
/// and [`crate::SnesApu::mix_stereo_i16`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum OutputFilter {
    /// Unfiltered digital output (default).
    #[default]
    None,
    /// 1st-order AC-coupling DC blocker (~5 Hz high-pass).
    DcBlock,
    /// SNES SHVC-SOUND 1st-order RC analog reconstruction low-pass (~14.5 kHz).
    SnesAnalog,
    /// Custom 1st-order RC low-pass filter at `cutoff_hz` (0 disables filtering).
    LowPass {
        /// -3 dB cutoff frequency in hertz.
        cutoff_hz: u32,
    },
}

/// Stereo Direct Form II transposed 1st-order filter state (`#![no_std]`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FilterState {
    pub(crate) kind: OutputFilter,
    pub(crate) rate_hz: u32,
    pub(crate) z1: [f64; 2],
    b0: f64,
    b1: f64,
    a1: f64,
}

impl Default for FilterState {
    fn default() -> Self {
        Self::new(OutputFilter::None)
    }
}

impl FilterState {
    pub(crate) fn new(kind: OutputFilter) -> Self {
        Self {
            kind,
            rate_hz: 0,
            z1: [0.0; 2],
            b0: 1.0,
            b1: 0.0,
            a1: 0.0,
        }
    }

    #[inline]
    pub(crate) fn is_bypass(&self) -> bool {
        matches!(
            self.kind,
            OutputFilter::None | OutputFilter::LowPass { cutoff_hz: 0 }
        )
    }

    pub(crate) fn prepare(&mut self, rate_hz: u32) {
        if self.rate_hz == rate_hz {
            return;
        }
        self.rate_hz = rate_hz;
        self.recompute_coefficients();
    }

    pub(crate) fn recompute_coefficients(&mut self) {
        if self.rate_hz == 0 {
            self.set_bypass();
            return;
        }
        let fs = f64::from(self.rate_hz);
        match self.kind {
            OutputFilter::None | OutputFilter::LowPass { cutoff_hz: 0 } => self.set_bypass(),
            OutputFilter::DcBlock => {
                self.set_first_order_highpass(f64::from(DC_BLOCK_CUTOFF_HZ), fs)
            }
            OutputFilter::SnesAnalog => {
                self.set_first_order_lowpass(f64::from(SNES_ANALOG_CUTOFF_HZ), fs)
            }
            OutputFilter::LowPass { cutoff_hz } => {
                self.set_first_order_lowpass(f64::from(cutoff_hz), fs)
            }
        }
    }

    fn set_bypass(&mut self) {
        self.b0 = 1.0;
        self.b1 = 0.0;
        self.a1 = 0.0;
    }

    fn set_first_order_highpass(&mut self, cutoff_hz: f64, sample_rate_hz: f64) {
        let ratio = (cutoff_hz / sample_rate_hz).clamp(1e-6, 0.49);
        let k = tan_approx(PI * ratio);
        let norm = 1.0 / (1.0 + k);
        self.b0 = norm;
        self.b1 = -norm;
        self.a1 = (k - 1.0) * norm;
    }

    fn set_first_order_lowpass(&mut self, cutoff_hz: f64, sample_rate_hz: f64) {
        let ratio = (cutoff_hz / sample_rate_hz).clamp(1e-6, 0.49);
        let k = tan_approx(PI * ratio);
        let norm = 1.0 / (1.0 + k);
        self.b0 = k * norm;
        self.b1 = k * norm;
        self.a1 = (k - 1.0) * norm;
    }

    #[inline]
    pub(crate) fn process(&mut self, frame: [f32; 2]) -> [f32; 2] {
        if self.is_bypass() {
            return frame;
        }
        let mut out = [0.0_f32; 2];
        for side in 0..2 {
            let x = f64::from(frame[side]);
            let y = self.b0 * x + self.z1[side];
            self.z1[side] = self.b1 * x - self.a1 * y;
            out[side] = y as f32;
        }
        out
    }
}

fn tan_approx(x: f64) -> f64 {
    if x > PI * 0.25 {
        return 1.0 / tan_approx(FRAC_PI_2 - x);
    }
    let x2 = x * x;
    let d = 9.0 - x2 / 11.0;
    let d = 7.0 - x2 / d;
    let d = 5.0 - x2 / d;
    let d = 3.0 - x2 / d;
    x / (1.0 - x2 / d)
}

//! Compile-time 32-tap Blackman-windowed sinc polyphase coefficients (`#![no_std]`).
//!
//! Cutoff is `0.45` native cycles per sample (`14.4 kHz` at the 32 kHz native
//! S-DSP rate): flat across the SNES audio band with >73 dB rejection of 32 kHz
//! imaging mirrors, normalized to unit DC gain on every phase row.

use core::f64::consts::PI;

pub(crate) const SINC_TAPS: usize = 32;
pub(crate) const SINC_PHASES: usize = 64;

const CUTOFF: f64 = 0.45;

const fn const_sin(mut x: f64) -> f64 {
    let two_pi = 2.0 * PI;
    while x > PI {
        x -= two_pi;
    }
    while x < -PI {
        x += two_pi;
    }
    if x > PI * 0.5 {
        x = PI - x;
    } else if x < -PI * 0.5 {
        x = -PI - x;
    }
    let x2 = x * x;
    let mut term = x;
    let mut sum = x;
    let mut k = 1u32;
    while k <= 9 {
        let d = (2 * k) * (2 * k + 1);
        term = -term * x2 / (d as f64);
        sum += term;
        k += 1;
    }
    sum
}

const fn const_cos(x: f64) -> f64 {
    const_sin(x + PI * 0.5)
}

const fn build_sinc_table() -> [[f32; SINC_TAPS]; SINC_PHASES + 1] {
    let mut table = [[0.0_f32; SINC_TAPS]; SINC_PHASES + 1];
    let half = (SINC_TAPS / 2) as f64;
    let mut phase = 0usize;
    while phase <= SINC_PHASES {
        let frac = (phase as f64) / (SINC_PHASES as f64);
        let center = (SINC_TAPS / 2 - 1) as f64 + frac;
        let mut raw = [0.0_f64; SINC_TAPS];
        let mut sum = 0.0_f64;
        let mut tap = 0usize;
        while tap < SINC_TAPS {
            let u = (tap as f64) - center;
            let sinc = if u.abs() < 1e-12 {
                2.0 * CUTOFF
            } else {
                let x = 2.0 * PI * CUTOFF * u;
                const_sin(x) / (PI * u)
            };
            let w_arg = PI * u / half;
            let window = 0.42 + 0.5 * const_cos(w_arg) + 0.08 * const_cos(2.0 * w_arg);
            let val = sinc * window;
            raw[tap] = val;
            sum += val;
            tap += 1;
        }
        let inv = 1.0 / sum;
        let mut tap = 0usize;
        while tap < SINC_TAPS {
            table[phase][tap] = (raw[tap] * inv) as f32;
            tap += 1;
        }
        phase += 1;
    }
    table
}

/// Precomputed 65-row × 32-tap Blackman-windowed sinc table (~8.3 KiB ROM).
pub(crate) static SINC_TABLE: [[f32; SINC_TAPS]; SINC_PHASES + 1] = build_sinc_table();

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_phase_row_has_unit_dc_gain() {
        for (phase, row) in SINC_TABLE.iter().enumerate() {
            let sum: f64 = row.iter().map(|&w| f64::from(w)).sum();
            assert!((sum - 1.0).abs() < 1e-5, "phase {phase} sum {sum}");
        }
    }
}

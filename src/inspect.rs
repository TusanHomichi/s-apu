//! Read-only inspection snapshots for S-SMP CPU, timers, and S-DSP voices.

use crate::dsp::EnvelopeMode;

/// Read-only snapshot of one S-DSP voice (`0..8`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoiceState {
    pub active: bool,
    pub kon_delay: u8,
    pub volume_left: i8,
    pub volume_right: i8,
    pub pitch: u16,
    pub source_number: u8,
    pub envelope_level: u16,
    pub envelope_mode: EnvelopeMode,
    pub envx: u8,
    pub outx: i8,
    pub brr_addr: u16,
}

/// Read-only snapshot of one S-SMP hardware timer (`0..3`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimerState {
    pub enabled: bool,
    pub target: u8,
    pub output: u8,
}

/// Read-only snapshot of S-SMP CPU registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CpuState {
    pub pc: u16,
    pub a: u8,
    pub x: u8,
    pub y: u8,
    pub sp: u8,
    pub psw: u8,
    pub halted: bool,
}

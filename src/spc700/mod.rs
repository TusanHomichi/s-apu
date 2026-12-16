//! Clean-room Sony S-SMP (SPC700) CPU, hardware timers, 64 KiB ARAM, and
//! clean-room `$AA/$BB/$CC` IPL boot overlay (`#![no_std]`).

mod alu;
mod ops;

use crate::dsp::Dsp;
use crate::spc_file::{SPC_FILE_SIZE, SPC_HEADER_MAGIC, SpcError, SpcFile};

/// SPC700 processor status word (PSW) flag bits.
pub const FLAG_C: u8 = 0x01;
pub const FLAG_Z: u8 = 0x02;
pub const FLAG_I: u8 = 0x04;
pub const FLAG_H: u8 = 0x08;
pub const FLAG_B: u8 = 0x10;
pub const FLAG_P: u8 = 0x20;
pub const FLAG_V: u8 = 0x40;
pub const FLAG_N: u8 = 0x80;

/// Nominal S-SMP CPU clock frequency in hertz (1.024 MHz).
pub const SPC_CLOCK_HZ: u32 = 1_024_000;

/// S-SMP CPU cycles per 32 kHz S-DSP sample (`1,024,000 / 32,000`).
pub const SPC_CYCLES_PER_DSP_SAMPLE: u32 = 32;

/// Size of SNES Audio RAM in bytes (64 KiB).
pub const ARAM_SIZE: usize = 65_536;

pub(crate) const TIMER_PERIOD_SLOW: u32 = 128; // 8 kHz (Timers 0 and 1)
pub(crate) const TIMER_PERIOD_FAST: u32 = 16; // 64 kHz (Timer 2)

/// Clean-room 64-byte SPC700 boot ROM overlay (`$FFC0..=$FFFF`) implementing
/// the documented `$AA/$BB/$CC` CPUIO handshake, block upload, execute jump,
/// and `$FFC0` reset vector at `$FFFE..=$FFFF` without proprietary ROM bytes.
#[rustfmt::skip]
pub const CLEAN_ROOM_IPL_ROM: [u8; 64] = [
    // $FFC0: MOV X, #$EF ; MOV SP, X ; MOV A, #$AA ; MOV $F4, A ; MOV $F5, #$BB
    0xCD, 0xEF, 0xBD, 0xE8, 0xAA, 0xC4, 0xF4, 0x8F, 0xBB, 0xF5,
    // $FFCA (wait_cc): MOV A, $F4 ; CMP A, #$CC ; BNE wait_cc
    0xE4, 0xF4, 0x68, 0xCC, 0xD0, 0xFA,
    // $FFD0 (block_hdr): MOVW YA, $F6 ; MOVW $00, YA ; MOV A, $F4 ; MOV $F4, A
    0xBA, 0xF6, 0xDA, 0x00, 0xE4, 0xF4, 0xC4, 0xF4,
    // $FFD8: MOV A, $F5 ; BEQ do_jump ; MOV Y, #$00
    0xE4, 0xF5, 0xF0, 0x1D, 0x8D, 0x00,
    // $FFDE (xfer_wait): MOV A, Y ; CBNE $F4, check
    0xDD, 0x2E, 0xF4, 0x0D,
    // $FFE2: MOV A, $F5 ; MOV [$00]+Y, A ; MOV $F4, Y ; INC Y ; BNE xfer_wait
    0xE4, 0xF5, 0xD7, 0x00, 0xCB, 0xF4, 0xFC, 0xD0, 0xF3,
    // $FFEB: INC $01 ; BRA xfer_wait
    0xAB, 0x01, 0x2F, 0xEF,
    // $FFEF (check): MOV $02, Y ; MOV A, $F4 ; CMP A, $02 ; BMI xfer_wait ; BRA block_hdr
    0xCB, 0x02, 0xE4, 0xF4, 0x64, 0x02, 0x30, 0xE7, 0x2F, 0xD7,
    // $FFF9 (do_jump): MOV X, #$00 ; JMP [!$0000+X]
    0xCD, 0x00, 0x1F, 0x00, 0x00,
    // $FFFE (reset vector): $FFC0
    0xC0, 0xFF,
];

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Timer {
    pub(crate) enabled: bool,
    pub(crate) target: u8,
    pub(crate) stage1_accum: u32,
    pub(crate) stage2: u8,
    pub(crate) output: u8,
}

impl Timer {
    #[inline]
    fn tick(&mut self, cycles: u32, period: u32) {
        self.stage1_accum += cycles;
        while self.stage1_accum >= period {
            self.stage1_accum -= period;
            if self.enabled {
                self.stage2 = self.stage2.wrapping_add(1);
                if self.stage2 == self.target {
                    self.stage2 = 0;
                    self.output = self.output.wrapping_add(1) & 0x0F;
                }
            }
        }
    }

    fn set_enabled(&mut self, enabled: bool) {
        if enabled && !self.enabled {
            self.stage2 = 0;
            self.output = 0;
        }
        self.enabled = enabled;
    }
}

/// Clean-room Sony S-SMP (SPC700) CPU coupled to 64 KiB ARAM, three hardware
/// timers, four bidirectional host CPUIO ports, and [`Dsp`].
#[derive(Debug, Clone)]
pub struct Spc700 {
    pub a: u8,
    pub x: u8,
    pub y: u8,
    pub sp: u8,
    pub pc: u16,
    pub psw: u8,
    pub aram: [u8; ARAM_SIZE],
    pub dsp: Dsp,
    pub(crate) test_reg: u8,
    pub(crate) dsp_addr: u8,
    pub(crate) control: u8,
    pub(crate) cpu_in: [u8; 4],
    pub(crate) cpu_out: [u8; 4],
    pub(crate) timers: [Timer; 3],
    pub(crate) cycle_accum: u32,
    pub(crate) stopped: bool,
}

impl Default for Spc700 {
    fn default() -> Self {
        Self::new()
    }
}

impl Spc700 {
    /// Creates an S-SMP in its power-on state (IPL ROM enabled at `$FFC0`,
    /// `PC = 0xFFC0`, `SP = 0xEF`, `$F0 = 0x0A`, S-DSP in soft reset).
    pub fn new() -> Self {
        Self {
            a: 0,
            x: 0,
            y: 0,
            sp: 0xEF,
            pc: 0xFFC0,
            psw: 0x02,
            aram: [0u8; ARAM_SIZE],
            dsp: Dsp::new(),
            test_reg: 0x0A,
            dsp_addr: 0,
            control: 0x80,
            cpu_in: [0; 4],
            cpu_out: [0; 4],
            timers: [Timer::default(); 3],
            cycle_accum: 0,
            stopped: false,
        }
    }

    /// Resets the S-SMP and S-DSP in place without allocating a new 64 KiB
    /// stack temporary. Preserves the S-DSP host voice mute mask.
    pub fn reset(&mut self) {
        self.a = 0;
        self.x = 0;
        self.y = 0;
        self.sp = 0xEF;
        self.pc = 0xFFC0;
        self.psw = 0x02;
        self.aram.fill(0);
        self.dsp.reset();
        self.test_reg = 0x0A;
        self.dsp_addr = 0;
        self.control = 0x80;
        self.cpu_in = [0; 4];
        self.cpu_out = [0; 4];
        self.timers = [Timer::default(); 3];
        self.cycle_accum = 0;
        self.stopped = false;
    }

    /// Loads a parsed [`SpcFile`] snapshot into this S-SMP and S-DSP.
    pub fn load_spc_file(&mut self, file: &SpcFile) {
        self.reset();
        self.pc = file.pc;
        self.a = file.a;
        self.x = file.x;
        self.y = file.y;
        self.psw = file.psw;
        self.sp = file.sp;
        self.aram.copy_from_slice(&file.aram);
        if (file.aram[0x00F1] & 0x80) != 0 && file.extra_ram.iter().any(|&b| b != 0) {
            self.aram[0xFFC0..=0xFFFF].copy_from_slice(&file.extra_ram);
        }
        self.restore_io_from_aram(&file.dsp_regs);
    }

    /// Parses and loads an `.spc` v0.30 snapshot directly from `bytes` without
    /// allocating an intermediate 64 KiB [`SpcFile`].
    pub fn load_spc_bytes(&mut self, bytes: &[u8]) -> Result<(), SpcError> {
        if bytes.len() < SPC_FILE_SIZE {
            return Err(SpcError::InvalidLength {
                actual: bytes.len(),
            });
        }
        if &bytes[..SPC_HEADER_MAGIC.len()] != SPC_HEADER_MAGIC {
            return Err(SpcError::InvalidMagic);
        }
        self.reset();
        self.pc = u16::from_le_bytes([bytes[0x25], bytes[0x26]]);
        self.a = bytes[0x27];
        self.x = bytes[0x28];
        self.y = bytes[0x29];
        self.psw = bytes[0x2A];
        self.sp = bytes[0x2B];
        self.aram.copy_from_slice(&bytes[0x0100..0x1_0100]);
        let extra = &bytes[0x1_01C0..0x1_0200];
        if (self.aram[0x00F1] & 0x80) != 0 && extra.iter().any(|&b| b != 0) {
            self.aram[0xFFC0..=0xFFFF].copy_from_slice(extra);
        }
        let mut dsp_regs = [0u8; 128];
        dsp_regs.copy_from_slice(&bytes[0x1_0100..0x1_0180]);
        self.restore_io_from_aram(&dsp_regs);
        Ok(())
    }

    fn restore_io_from_aram(&mut self, dsp_regs: &[u8; 128]) {
        // .spc v0.30 snapshots do not serialize the write-only $F0 TEST
        // register (ARAM[$00F0] often holds 0xFF or 0x00 RAM fill), so always
        // initialize $F0 to its hardware power-on value 0x0A.
        self.test_reg = 0x0A;
        let ctrl = self.aram[0x00F1] & 0x87;
        self.control = ctrl;
        for (i, timer) in self.timers.iter_mut().enumerate() {
            timer.enabled = (ctrl & (1 << i)) != 0;
            timer.target = self.aram[0x00FA + i];
        }
        self.dsp_addr = self.aram[0x00F2];
        self.cpu_in.copy_from_slice(&self.aram[0x00F4..0x00F8]);
        self.dsp.load_regs(dsp_regs);
    }

    /// Writes a byte from the SNES main CPU into APU I/O port `0..4` (`$2140..$2143`).
    pub fn write_cpu_port(&mut self, port: usize, val: u8) {
        if port < 4 {
            self.cpu_in[port] = val;
        }
    }

    /// Reads a byte written by the SPC700 to APU I/O port `0..4` (`$2140..$2143`).
    pub fn read_cpu_port(&self, port: usize) -> u8 {
        self.cpu_out.get(port).copied().unwrap_or(0)
    }

    /// Whether the CPU has halted via `SLEEP` (`$EF`) or `STOP` (`$FF`).
    pub fn is_halted(&self) -> bool {
        self.stopped
    }

    /// Reads one byte from the S-SMP 16-bit address space (including I/O ports
    /// `$00F0..=$00FF` and the `$FFC0..=$FFFF` IPL ROM overlay when enabled).
    pub fn read(&mut self, addr: u16) -> u8 {
        match addr {
            0x00F0 | 0x00F1 | 0x00FA..=0x00FC => 0,
            0x00F2 => self.dsp_addr,
            0x00F3 => self.dsp.read_reg(self.dsp_addr),
            0x00F4..=0x00F7 => self.cpu_in[usize::from(addr - 0x00F4)],
            0x00F8 | 0x00F9 => self.aram[usize::from(addr)],
            0x00FD..=0x00FF => {
                let idx = usize::from(addr - 0x00FD);
                let val = self.timers[idx].output & 0x0F;
                self.timers[idx].output = 0;
                val
            }
            0xFFC0..=0xFFFF if (self.control & 0x80) != 0 => {
                CLEAN_ROOM_IPL_ROM[usize::from(addr - 0xFFC0)]
            }
            _ => self.aram[usize::from(addr)],
        }
    }

    /// Writes one byte to the S-SMP 16-bit address space (updating I/O latches
    /// and writing through to underlying ARAM per hardware behavior).
    pub fn write(&mut self, addr: u16, val: u8) {
        self.aram[usize::from(addr)] = val;
        match addr {
            0x00F0 => self.test_reg = val,
            0x00F1 => self.write_control(val),
            0x00F2 => self.dsp_addr = val,
            0x00F3 => {
                if self.dsp_addr < 0x80 {
                    self.dsp.write_reg(self.dsp_addr, val);
                }
            }
            0x00F4..=0x00F7 => {
                self.cpu_out[usize::from(addr - 0x00F4)] = val;
            }
            0x00FA..=0x00FC => {
                let idx = usize::from(addr - 0x00FA);
                self.timers[idx].target = val;
            }
            _ => {}
        }
    }

    fn write_control(&mut self, val: u8) {
        self.control = val & 0x87;
        for (i, timer) in self.timers.iter_mut().enumerate() {
            timer.set_enabled((val & (1 << i)) != 0);
        }
        if (val & 0x10) != 0 {
            self.cpu_in[0] = 0;
            self.cpu_in[1] = 0;
        }
        if (val & 0x20) != 0 {
            self.cpu_in[2] = 0;
            self.cpu_in[3] = 0;
        }
    }

    #[inline]
    fn timers_running(&self) -> bool {
        // $F0 TEST: bit 3 enables timers globally; bit 0 freezes timers when set.
        (self.test_reg & 0x08) != 0 && (self.test_reg & 0x01) == 0
    }

    /// Executes one SPC700 instruction and advances the three hardware timers
    /// by its cycle cost, returning the number of CPU cycles elapsed.
    #[inline]
    pub fn step_instruction(&mut self) -> u32 {
        let cycles = if self.stopped { 4 } else { self.execute_next() };
        if self.timers_running() {
            self.timers[0].tick(cycles, TIMER_PERIOD_SLOW);
            self.timers[1].tick(cycles, TIMER_PERIOD_SLOW);
            self.timers[2].tick(cycles, TIMER_PERIOD_FAST);
        }
        cycles
    }

    /// Generates one 32 kHz stereo `[left, right]` PCM sample pair while
    /// stepping the SPC700 at 1.024 MHz (32 cycles per DSP sample).
    #[inline]
    pub fn step_dsp_frame(&mut self) -> [i16; 2] {
        while self.cycle_accum < SPC_CYCLES_PER_DSP_SAMPLE {
            self.cycle_accum += self.step_instruction();
        }
        self.cycle_accum -= SPC_CYCLES_PER_DSP_SAMPLE;
        self.dsp.step_sample(&mut self.aram)
    }

    /// Generates one 32 kHz sample and returns `(per_voice_stereo, mixed_stereo)`.
    pub fn step_dsp_frame_voices(&mut self) -> ([[i16; 2]; 8], [i16; 2]) {
        while self.cycle_accum < SPC_CYCLES_PER_DSP_SAMPLE {
            self.cycle_accum += self.step_instruction();
        }
        self.cycle_accum -= SPC_CYCLES_PER_DSP_SAMPLE;
        self.dsp.step_sample_voices(&mut self.aram)
    }

    #[inline]
    pub(crate) fn dp(&self, offset: u8) -> u16 {
        let page = if (self.psw & FLAG_P) != 0 { 0x0100 } else { 0 };
        page | u16::from(offset)
    }

    #[inline]
    pub(crate) fn fetch_u8(&mut self) -> u8 {
        let v = self.read(self.pc);
        self.pc = self.pc.wrapping_add(1);
        v
    }

    #[inline]
    pub(crate) fn fetch_u16(&mut self) -> u16 {
        let lo = self.fetch_u8();
        let hi = self.fetch_u8();
        u16::from_le_bytes([lo, hi])
    }

    #[inline]
    pub(crate) fn read_u16_dp(&mut self, offset: u8) -> u16 {
        let lo = self.read(self.dp(offset));
        let hi = self.read(self.dp(offset.wrapping_add(1)));
        u16::from_le_bytes([lo, hi])
    }

    #[inline]
    pub(crate) fn write_u16_dp(&mut self, offset: u8, val: u16) {
        let [lo, hi] = val.to_le_bytes();
        self.write(self.dp(offset), lo);
        self.write(self.dp(offset.wrapping_add(1)), hi);
    }

    #[inline]
    pub(crate) fn read_u16_abs(&mut self, addr: u16) -> u16 {
        let lo = self.read(addr);
        let hi = self.read(addr.wrapping_add(1));
        u16::from_le_bytes([lo, hi])
    }

    #[inline]
    pub(crate) fn push_u8(&mut self, val: u8) {
        self.write(0x0100 | u16::from(self.sp), val);
        self.sp = self.sp.wrapping_sub(1);
    }

    #[inline]
    pub(crate) fn pop_u8(&mut self) -> u8 {
        self.sp = self.sp.wrapping_add(1);
        self.read(0x0100 | u16::from(self.sp))
    }

    #[inline]
    pub(crate) fn push_u16(&mut self, val: u16) {
        let [lo, hi] = val.to_le_bytes();
        self.push_u8(hi);
        self.push_u8(lo);
    }

    #[inline]
    pub(crate) fn pop_u16(&mut self) -> u16 {
        let lo = self.pop_u8();
        let hi = self.pop_u8();
        u16::from_le_bytes([lo, hi])
    }

    #[inline]
    pub(crate) fn flag(&self, mask: u8) -> bool {
        (self.psw & mask) != 0
    }

    #[inline]
    pub(crate) fn set_flag(&mut self, mask: u8, on: bool) {
        if on {
            self.psw |= mask;
        } else {
            self.psw &= !mask;
        }
    }

    #[inline]
    pub(crate) fn set_nz(&mut self, val: u8) {
        self.set_flag(FLAG_N, (val & 0x80) != 0);
        self.set_flag(FLAG_Z, val == 0);
    }

    #[inline]
    pub(crate) fn set_nz16(&mut self, val: u16) {
        self.set_flag(FLAG_N, (val & 0x8000) != 0);
        self.set_flag(FLAG_Z, val == 0);
    }

    #[inline]
    pub(crate) fn branch(&mut self, cond: bool, rel: i8) -> u32 {
        if cond {
            self.pc = self.pc.wrapping_add(rel as i16 as u16);
            4
        } else {
            2
        }
    }
}

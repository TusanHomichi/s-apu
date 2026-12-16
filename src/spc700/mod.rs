//! Clean-room Sony S-SMP (SPC700) CPU, hardware timers, 64 KiB ARAM, and
//! clean-room `$AA/$BB/$CC` IPL boot overlay (`#![no_std]`).

mod alu;
mod ops;

use crate::dsp::{DSP_BATCH_MAX, Dsp};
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
    #[inline(always)]
    fn tick_pow2(&mut self, cycles: u32, shift: u32) {
        let total = self.stage1_accum + cycles;
        let ticks = total >> shift;
        self.stage1_accum = total & ((1u32 << shift) - 1);
        if ticks != 0 && self.enabled {
            self.advance_stage2(ticks);
        }
    }

    #[inline]
    fn advance_stage2(&mut self, mut ticks: u32) {
        while ticks > 0 {
            self.stage2 = self.stage2.wrapping_add(1);
            if self.stage2 == self.target {
                self.stage2 = 0;
                self.output = (self.output + 1) & 0x0F;
            }
            ticks -= 1;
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
    pub(crate) timer_pending: u32,
    pub(crate) cycle_accum: u32,
    pub(crate) stopped: bool,
    /// Transient scratch buffer used exclusively during `clock_native_samples`
    /// for lazy S-DSP batch catch-up (always empty outside that call; not
    /// part of the serialized state format).
    dsp_batch_buf: [[i16; 2]; DSP_BATCH_MAX],
    dsp_batch_pos: u8,
    dsp_batch_produced: u8,
    pub(crate) idle_hint: bool,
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
            timer_pending: 0,
            cycle_accum: 0,
            stopped: false,
            dsp_batch_buf: [[0; 2]; DSP_BATCH_MAX],
            dsp_batch_pos: 0,
            dsp_batch_produced: 0,
            idle_hint: false,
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
        self.timer_pending = 0;
        self.cycle_accum = 0;
        self.stopped = false;
        self.dsp_batch_pos = 0;
        self.dsp_batch_produced = 0;
        self.idle_hint = false;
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

    /// Catches up any deferred S-DSP samples inside `clock_native_samples`
    /// before an observable DSP register or ARAM interaction.
    #[inline(always)]
    fn flush_dsp_batch(&mut self) {
        let produced = usize::from(self.dsp_batch_produced);
        let pos = usize::from(self.dsp_batch_pos);
        if pos > produced {
            self.dsp
                .step_samples(&mut self.aram, &mut self.dsp_batch_buf[produced..pos]);
            self.dsp_batch_produced = self.dsp_batch_pos;
        }
    }

    /// Reads one byte from the S-SMP 16-bit address space (including I/O ports
    /// `$00F0..=$00FF` and the `$FFC0..=$FFFF` IPL ROM overlay when enabled).
    #[inline(always)]
    pub fn read(&mut self, addr: u16) -> u8 {
        if (addr & 0xFFF0) != 0x00F0 && addr < 0xFFC0 {
            return self.aram[usize::from(addr)];
        }
        self.read_slow(addr)
    }

    #[inline]
    fn read_slow(&mut self, addr: u16) -> u8 {
        match addr {
            0x00F0 | 0x00F1 | 0x00FA..=0x00FC => 0,
            0x00F2 => self.dsp_addr,
            0x00F3 => {
                self.flush_dsp_batch();
                let slot = (self.cycle_accum as u8).min(31);
                if slot > 0 {
                    self.dsp.step_tdm_to(&mut self.aram, slot);
                }
                self.dsp.read_reg(self.dsp_addr)
            }
            0x00F4..=0x00F7 => self.cpu_in[usize::from(addr - 0x00F4)],
            0x00F8 | 0x00F9 => self.aram[usize::from(addr)],
            0x00FD..=0x00FF => {
                let idx = usize::from(addr - 0x00FD);
                let period = if idx == 2 {
                    TIMER_PERIOD_FAST
                } else {
                    TIMER_PERIOD_SLOW
                };
                if self.timers[idx].stage1_accum + self.timer_pending >= period {
                    self.sync_timers();
                }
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

    /// Writes one byte to the S-SMP 16-bit address space (updating I/O latches,
    /// performing hardware destination dummy-read on `$FD..$FF` timer outputs,
    /// and writing through to underlying ARAM when `$F0` bit 1 is set).
    #[inline(always)]
    pub fn write(&mut self, addr: u16, val: u8) {
        self.write_inner::<true>(addr, val);
    }

    /// Writes one byte without performing a destination dummy-read (`MOV (X)+, A`
    /// and `MOV dp, dp` on real SPC700 hardware).
    #[inline(always)]
    pub(crate) fn write_no_dummy_read(&mut self, addr: u16, val: u8) {
        self.write_inner::<false>(addr, val);
    }

    #[inline(always)]
    fn write_inner<const DUMMY_READ: bool>(&mut self, addr: u16, val: u8) {
        if self.dsp_batch_pos > self.dsp_batch_produced && self.dsp.aram_write_conflicts(addr) {
            self.flush_dsp_batch();
        }
        if (self.test_reg & 0x02) != 0 {
            self.aram[usize::from(addr)] = val;
        }
        if (addr & 0xFFF0) == 0x00F0 {
            self.write_io::<DUMMY_READ>(addr, val);
        }
    }

    #[cold]
    #[inline(never)]
    fn write_io<const DUMMY_READ: bool>(&mut self, addr: u16, val: u8) {
        match addr {
            0x00F0 => {
                self.sync_timers();
                self.test_reg = val;
            }
            0x00F1 => {
                self.sync_timers();
                self.write_control(val);
            }
            0x00F2 => self.dsp_addr = val,
            0x00F3 => {
                self.flush_dsp_batch();
                let slot = (self.cycle_accum as u8).min(31);
                if slot > 0 {
                    self.dsp.step_tdm_to(&mut self.aram, slot);
                }
                if self.dsp_addr < 0x80 {
                    self.dsp.write_reg(self.dsp_addr, val);
                }
            }
            0x00F4..=0x00F7 => {
                self.cpu_out[usize::from(addr - 0x00F4)] = val;
            }
            0x00FA..=0x00FC => {
                self.sync_timers();
                let idx = usize::from(addr - 0x00FA);
                self.timers[idx].target = val;
            }
            0x00FD..=0x00FF if DUMMY_READ => {
                self.sync_timers();
                let idx = usize::from(addr - 0x00FD);
                self.timers[idx].output = 0;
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

    #[inline(always)]
    fn timers_running(&self) -> bool {
        // $F0 TEST: bit 3 enables timers globally; bit 0 freezes timers when set.
        (self.test_reg & 0x09) == 0x08
    }

    #[inline(always)]
    fn cpu_cycle_shift(&self) -> u32 {
        // $F0 TEST bits 6..=7 divide S-SMP CPU clock by 1, 2, 4, or 8.
        u32::from((self.test_reg >> 6) & 0x03)
    }

    #[inline(always)]
    fn timer_cycle_shift(&self) -> u32 {
        // $F0 TEST bits 4..=5 divide timer stage-1 clocks by 1, 2, 4, or 8.
        u32::from((self.test_reg >> 4) & 0x03)
    }

    /// Flushes any accumulated timer cycles in one shot (power-of-two shifts).
    #[inline(always)]
    pub(crate) fn sync_timers(&mut self) {
        let pending = self.timer_pending;
        if pending != 0 {
            self.timer_pending = 0;
            let extra = self.timer_cycle_shift();
            self.timers[0].tick_pow2(pending, 7 + extra); // 128 << extra cycles (8 kHz)
            self.timers[1].tick_pow2(pending, 7 + extra); // 128 << extra cycles (8 kHz)
            self.timers[2].tick_pow2(pending, 4 + extra); // 16 << extra cycles (64 kHz)
        }
    }

    /// Executes one SPC700 instruction and advances the three hardware timers
    /// by its cycle cost, returning the number of CPU cycles elapsed.
    #[inline]
    pub fn step_instruction(&mut self) -> u32 {
        let base_cycles = if self.stopped { 4 } else { self.execute_next() };
        let cycles = base_cycles << self.cpu_cycle_shift();
        if self.timers_running() {
            self.timer_pending += cycles;
            self.sync_timers();
        }
        cycles
    }

    /// Exact cycle-safe fast-forward for tight side-effect-free timer-poll loops:
    /// - 4-byte direct-page (`P == 0`, 7 cycles/iter): `MOV A/X/Y, $FD..$FF ; BEQ -4`
    /// - 5-byte absolute (any `P`, 8 cycles/iter):     `MOV A/X/Y, !$00FD..$00FF ; BEQ -5`
    /// - 7-byte direct-page (`P == 0`, 25/27 cycles):  `CALL host_check ; MOV A/X/Y, $FD..$FF ; BEQ -7`
    ///   where `host_check` only reads a zeroed `$F4..$F7` CPUIO port and immediately returns.
    ///
    /// Advances exact multiples of the loop body up to `budget_cycles` only
    /// while the polled timer's output is guaranteed to remain zero, producing
    /// bit-identical CPU, timer, ARAM, and cycle state to single-instruction stepping.
    #[inline]
    fn try_skip_idle_timer_poll(&mut self, budget_cycles: u32) -> bool {
        if self.stopped || self.test_reg != 0x0A || self.pc > 0xFFB8 || budget_cycles == 0 {
            return false;
        }
        let pc = usize::from(self.pc);
        let b = &self.aram[pc..pc + 7];
        let (reg, extra_reg, timer_idx, loop_cycles, poll_offset) = if (self.psw & FLAG_P) == 0
            && b[2] == 0xF0
            && b[3] == 0xFC
            && (0xFD..=0xFF).contains(&b[1])
        {
            let reg = match b[0] {
                0xE4 => 0u8, // A
                0xEB => 1,   // Y
                0xF8 => 2,   // X
                _ => return false,
            };
            (reg, 3u8, usize::from(b[1] - 0xFD), 7u32, 0u32)
        } else if b[2] == 0x00 && b[3] == 0xF0 && b[4] == 0xFB && (0xFD..=0xFF).contains(&b[1]) {
            let reg = match b[0] {
                0xE5 => 0u8, // A
                0xEC => 1,   // Y
                0xE9 => 2,   // X
                _ => return false,
            };
            (reg, 3u8, usize::from(b[1] - 0xFD), 8u32, 0u32)
        } else if (self.psw & FLAG_P) == 0
            && b[0] == 0x3F
            && b[5] == 0xF0
            && b[6] == 0xF9
            && (0xFD..=0xFF).contains(&b[4])
        {
            // CALL sub ; MOV reg, $FD..$FF ; BEQ -7
            let reg = match b[3] {
                0xE4 => 0u8,
                0xEB => 1,
                0xF8 => 2,
                _ => return false,
            };
            let sub = u16::from_le_bytes([b[1], b[2]]);
            if sub > 0xFFB8 {
                return false;
            }
            let s = &self.aram[usize::from(sub)..usize::from(sub) + 5];
            let extra_reg = match s[0] {
                0xE4 => 0u8,
                0xEB => 1,
                0xF8 => 2,
                _ => return false,
            };
            if !(0xF4..=0xF7).contains(&s[1]) || self.cpu_in[usize::from(s[1] - 0xF4)] != 0 {
                return false;
            }
            let (sub_cycles, sub_offset) = if s[2] == 0xD0 && s[4] == 0x6F {
                // CALL (8) + MOV r,$F4..$F7 (3) + BNE not-taken (2) + RET (5) = 18 before MOV r,$FD
                (25u32, 18u32)
            } else if s[2] == 0xF0 {
                let target = sub.wrapping_add(4).wrapping_add(s[3] as i8 as i16 as u16);
                if target >= 0xFFC0 || self.aram[usize::from(target)] != 0x6F {
                    return false;
                }
                // CALL (8) + MOV r,$F4..$F7 (3) + BEQ taken (4) + RET (5) = 20 before MOV r,$FD
                (27u32, 20u32)
            } else {
                return false;
            };
            // Ensure the stack already contains the return address (true after
            // 1 real iteration so stack ARAM stays 100% bit-identical).
            let ret_pc = self.pc.wrapping_add(3);
            let [rlo, rhi] = ret_pc.to_le_bytes();
            let sp_hi = 0x0100 | usize::from(self.sp);
            let sp_lo = 0x0100 | usize::from(self.sp.wrapping_sub(1));
            if self.aram[sp_hi] != rhi || self.aram[sp_lo] != rlo {
                return false;
            }
            (
                reg,
                extra_reg,
                usize::from(b[4] - 0xFD),
                sub_cycles,
                sub_offset,
            )
        } else {
            return false;
        };

        let need = budget_cycles / loop_cycles;
        if need == 0 {
            return false;
        }

        self.sync_timers();
        let timer = self.timers[timer_idx];
        if timer.output != 0 {
            return false;
        }

        let iters = if !timer.enabled {
            need
        } else {
            let period = if timer_idx == 2 {
                TIMER_PERIOD_FAST
            } else {
                TIMER_PERIOD_SLOW
            };
            let stage1_rem = period - timer.stage1_accum;
            let diff = timer.target.wrapping_sub(timer.stage2);
            let ticks_needed = if diff == 0 { 256u32 } else { u32::from(diff) };
            let cycles_until_output = stage1_rem + (ticks_needed - 1) * period;
            if cycles_until_output <= poll_offset {
                return false;
            }
            let safe = 1 + (cycles_until_output - 1 - poll_offset) / loop_cycles;
            need.min(safe)
        };

        match extra_reg {
            0 => self.a = 0,
            1 => self.y = 0,
            2 => self.x = 0,
            _ => {}
        }
        match reg {
            0 => self.a = 0,
            1 => self.y = 0,
            _ => self.x = 0,
        }
        self.set_nz(0);
        let elapsed = iters * loop_cycles;
        self.cycle_accum += elapsed;
        self.timer_pending += elapsed;
        true
    }

    /// Generates one 32 kHz stereo `[left, right]` PCM sample pair while
    /// stepping the SPC700 at 1.024 MHz (32 cycles per DSP sample).
    #[inline]
    pub fn step_dsp_frame(&mut self) -> [i16; 2] {
        if self.idle_hint
            && self.cycle_accum < SPC_CYCLES_PER_DSP_SAMPLE
            && !self.try_skip_idle_timer_poll(SPC_CYCLES_PER_DSP_SAMPLE - self.cycle_accum)
        {
            self.idle_hint = false;
        }
        while self.cycle_accum < SPC_CYCLES_PER_DSP_SAMPLE {
            let base = if self.stopped { 4 } else { self.execute_next() };
            let cycles = base << self.cpu_cycle_shift();
            self.cycle_accum += cycles;
            if self.timers_running() {
                self.timer_pending += cycles;
            }
        }
        self.sync_timers();
        self.cycle_accum -= SPC_CYCLES_PER_DSP_SAMPLE;
        self.dsp.step_sample(&mut self.aram)
    }

    /// Register-cached SPC700 fast loop for `clock_native_samples` when `$F0`
    /// is at its standard `0x0A` setting (`!stopped`, 1× CPU/timer clocks,
    /// RAM writes enabled). Keeps `pc/a/x/y/sp/psw/cycle_accum/timer_pending`
    /// in local registers across hot instructions and flushes back to `self`
    /// only on cold opcodes, I/O accesses, or chunk completion.
    fn run_cpu_chunk_fast(&mut self, target: u8) {
        let mut pc = self.pc;
        let mut a = self.a;
        let mut x = self.x;
        let mut y = self.y;
        let mut sp = self.sp;
        let mut psw = self.psw;
        let mut cycle_accum = self.cycle_accum;
        let mut timer_pending = self.timer_pending;
        let mut batch_pos = self.dsp_batch_pos;

        macro_rules! flush_locals {
            () => {
                self.pc = pc;
                self.a = a;
                self.x = x;
                self.y = y;
                self.sp = sp;
                self.psw = psw;
                self.cycle_accum = cycle_accum;
                self.timer_pending = timer_pending;
                self.dsp_batch_pos = batch_pos;
            };
        }
        macro_rules! reload_locals {
            () => {
                pc = self.pc;
                a = self.a;
                x = self.x;
                y = self.y;
                sp = self.sp;
                psw = self.psw;
                cycle_accum = self.cycle_accum;
                timer_pending = self.timer_pending;
                batch_pos = self.dsp_batch_pos;
            };
        }
        macro_rules! set_nz {
            ($v:expr) => {{
                let v: u8 = $v;
                psw = (psw & !(FLAG_N | FLAG_Z)) | (v & FLAG_N) | if v == 0 { FLAG_Z } else { 0 };
            }};
        }

        while batch_pos < target {
            if self.idle_hint {
                flush_locals!();
                let rem_frames = u32::from(target - batch_pos);
                let budget = rem_frames * SPC_CYCLES_PER_DSP_SAMPLE;
                if cycle_accum < budget && self.try_skip_idle_timer_poll(budget - cycle_accum) {
                    let adv = (self.cycle_accum >> 5).min(rem_frames);
                    self.cycle_accum -= adv << 5;
                    self.dsp_batch_pos += adv as u8;
                    reload_locals!();
                    continue;
                }
                reload_locals!();
                self.idle_hint = false;
            }

            if cycle_accum >= SPC_CYCLES_PER_DSP_SAMPLE {
                cycle_accum -= SPC_CYCLES_PER_DSP_SAMPLE;
                batch_pos += 1;
                continue;
            }

            // Guard PC against IPL overlay ($FFC0..=$FFFF) or I/O page ($00F0..=$00FF)
            // and ensure 3-byte fetch stays in pure ARAM.
            if pc >= 0xFFBD || (pc & 0xFFF0) == 0x00F0 {
                flush_locals!();
                let cycles = self.execute_next();
                self.cycle_accum += cycles;
                if self.timers_running() {
                    self.timer_pending += cycles;
                }
                reload_locals!();
                if self.stopped || self.test_reg != 0x0A {
                    break;
                }
                continue;
            }

            let op = self.aram[usize::from(pc)];
            pc = pc.wrapping_add(1);

            let cycles: u32 = match op {
                // MOV A/Y/X, dp
                0xE4 | 0xEB | 0xF8 => {
                    let off = self.aram[usize::from(pc)];
                    pc = pc.wrapping_add(1);
                    let addr = (u16::from(psw & FLAG_P) << 3) | u16::from(off);
                    let val = if (addr & 0xFFF0) != 0x00F0 {
                        self.aram[usize::from(addr)]
                    } else if (0x00F4..=0x00F7).contains(&addr) {
                        self.cpu_in[usize::from(addr - 0x00F4)]
                    } else if (0x00FD..=0x00FF).contains(&addr) {
                        let idx = usize::from(addr - 0x00FD);
                        let period = if idx == 2 {
                            TIMER_PERIOD_FAST
                        } else {
                            TIMER_PERIOD_SLOW
                        };
                        if self.timers[idx].stage1_accum + timer_pending < period {
                            let v = self.timers[idx].output & 0x0F;
                            self.timers[idx].output = 0;
                            v
                        } else {
                            flush_locals!();
                            let v = self.read_slow(addr);
                            reload_locals!();
                            v
                        }
                    } else {
                        flush_locals!();
                        let v = self.read_slow(addr);
                        reload_locals!();
                        v
                    };
                    match op {
                        0xE4 => a = val,
                        0xEB => y = val,
                        _ => x = val,
                    }
                    set_nz!(val);
                    3
                }
                // MOV dp, A/Y/X
                0xC4 | 0xCB | 0xD8 => {
                    let off = self.aram[usize::from(pc)];
                    pc = pc.wrapping_add(1);
                    let addr = (u16::from(psw & FLAG_P) << 3) | u16::from(off);
                    let val = match op {
                        0xC4 => a,
                        0xCB => y,
                        _ => x,
                    };
                    if (addr & 0xFFF0) != 0x00F0
                        && (batch_pos == self.dsp_batch_produced
                            || !self.dsp.aram_write_conflicts(addr))
                    {
                        self.aram[usize::from(addr)] = val;
                    } else {
                        flush_locals!();
                        self.write(addr, val);
                        reload_locals!();
                        if self.test_reg != 0x0A {
                            cycle_accum += 4;
                            if self.timers_running() {
                                timer_pending += 4;
                            }
                            break;
                        }
                    }
                    4
                }
                // MOV A/Y/X, #imm
                0xE8 => {
                    a = self.aram[usize::from(pc)];
                    pc = pc.wrapping_add(1);
                    set_nz!(a);
                    2
                }
                0x8D => {
                    y = self.aram[usize::from(pc)];
                    pc = pc.wrapping_add(1);
                    set_nz!(y);
                    2
                }
                0xCD => {
                    x = self.aram[usize::from(pc)];
                    pc = pc.wrapping_add(1);
                    set_nz!(x);
                    2
                }
                // MOV dp, #imm
                0x8F => {
                    let imm = self.aram[usize::from(pc)];
                    let off = self.aram[usize::from(pc.wrapping_add(1))];
                    pc = pc.wrapping_add(2);
                    let addr = (u16::from(psw & FLAG_P) << 3) | u16::from(off);
                    if (addr & 0xFFF0) != 0x00F0
                        && (batch_pos == self.dsp_batch_produced
                            || !self.dsp.aram_write_conflicts(addr))
                    {
                        self.aram[usize::from(addr)] = imm;
                    } else {
                        flush_locals!();
                        self.write(addr, imm);
                        reload_locals!();
                        if self.test_reg != 0x0A {
                            cycle_accum += 5;
                            if self.timers_running() {
                                timer_pending += 5;
                            }
                            break;
                        }
                    }
                    5
                }
                // Branches
                0xF0 => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1);
                    if (psw & FLAG_Z) != 0 {
                        pc = pc.wrapping_add(rel as i16 as u16);
                        if matches!(rel, -4 | -5 | -7) {
                            self.idle_hint = true;
                        }
                        4
                    } else {
                        2
                    }
                }
                0xD0 => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1);
                    if (psw & FLAG_Z) == 0 {
                        pc = pc.wrapping_add(rel as i16 as u16);
                        4
                    } else {
                        2
                    }
                }
                0x90 => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1);
                    if (psw & FLAG_C) == 0 {
                        pc = pc.wrapping_add(rel as i16 as u16);
                        4
                    } else {
                        2
                    }
                }
                0xB0 => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1);
                    if (psw & FLAG_C) != 0 {
                        pc = pc.wrapping_add(rel as i16 as u16);
                        4
                    } else {
                        2
                    }
                }
                0x10 => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1);
                    if (psw & FLAG_N) == 0 {
                        pc = pc.wrapping_add(rel as i16 as u16);
                        4
                    } else {
                        2
                    }
                }
                0x30 => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1);
                    if (psw & FLAG_N) != 0 {
                        pc = pc.wrapping_add(rel as i16 as u16);
                        4
                    } else {
                        2
                    }
                }
                0x2F => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1).wrapping_add(rel as i16 as u16);
                    4
                }
                // CALL !abs / RET / JMP !abs
                0x3F => {
                    let lo = self.aram[usize::from(pc)];
                    let hi = self.aram[usize::from(pc.wrapping_add(1))];
                    let ret = pc.wrapping_add(2);
                    let [rlo, rhi] = ret.to_le_bytes();
                    self.aram[0x0100 | usize::from(sp)] = rhi;
                    sp = sp.wrapping_sub(1);
                    self.aram[0x0100 | usize::from(sp)] = rlo;
                    sp = sp.wrapping_sub(1);
                    pc = u16::from_le_bytes([lo, hi]);
                    8
                }
                0x6F => {
                    sp = sp.wrapping_add(1);
                    let lo = self.aram[0x0100 | usize::from(sp)];
                    sp = sp.wrapping_add(1);
                    let hi = self.aram[0x0100 | usize::from(sp)];
                    pc = u16::from_le_bytes([lo, hi]);
                    5
                }
                0x5F => {
                    let lo = self.aram[usize::from(pc)];
                    let hi = self.aram[usize::from(pc.wrapping_add(1))];
                    pc = u16::from_le_bytes([lo, hi]);
                    3
                }
                // Register moves & INC/DEC/CLRC/SETC
                0x5D => {
                    x = a;
                    set_nz!(x);
                    2
                }
                0x7D => {
                    a = x;
                    set_nz!(a);
                    2
                }
                0xDD => {
                    a = y;
                    set_nz!(a);
                    2
                }
                0xFD => {
                    y = a;
                    set_nz!(y);
                    2
                }
                0xBC => {
                    a = a.wrapping_add(1);
                    set_nz!(a);
                    2
                }
                0x9C => {
                    a = a.wrapping_sub(1);
                    set_nz!(a);
                    2
                }
                0x3D => {
                    x = x.wrapping_add(1);
                    set_nz!(x);
                    2
                }
                0x1D => {
                    x = x.wrapping_sub(1);
                    set_nz!(x);
                    2
                }
                0xFC => {
                    y = y.wrapping_add(1);
                    set_nz!(y);
                    2
                }
                0xDC => {
                    y = y.wrapping_sub(1);
                    set_nz!(y);
                    2
                }
                0x60 => {
                    psw &= !FLAG_C;
                    2
                }
                0x80 => {
                    psw |= FLAG_C;
                    2
                }
                // CMP A, #imm / CMP A, dp
                0x68 => {
                    let imm = self.aram[usize::from(pc)];
                    pc = pc.wrapping_add(1);
                    if a >= imm {
                        psw |= FLAG_C;
                    } else {
                        psw &= !FLAG_C;
                    }
                    set_nz!(a.wrapping_sub(imm));
                    2
                }
                0x64 => {
                    let off = self.aram[usize::from(pc)];
                    pc = pc.wrapping_add(1);
                    let addr = (u16::from(psw & FLAG_P) << 3) | u16::from(off);
                    let val = if (addr & 0xFFF0) != 0x00F0 {
                        self.aram[usize::from(addr)]
                    } else {
                        flush_locals!();
                        let v = self.read_slow(addr);
                        reload_locals!();
                        v
                    };
                    if a >= val {
                        psw |= FLAG_C;
                    } else {
                        psw &= !FLAG_C;
                    }
                    set_nz!(a.wrapping_sub(val));
                    3
                }
                // DBNZ Y, rel
                0xFE => {
                    let rel = self.aram[usize::from(pc)] as i8;
                    pc = pc.wrapping_add(1);
                    y = y.wrapping_sub(1);
                    if y != 0 {
                        pc = pc.wrapping_add(rel as i16 as u16);
                        6
                    } else {
                        4
                    }
                }
                // PUSH / POP A, X, Y
                0x2D => {
                    self.aram[0x0100 | usize::from(sp)] = a;
                    sp = sp.wrapping_sub(1);
                    4
                }
                0x4D => {
                    self.aram[0x0100 | usize::from(sp)] = x;
                    sp = sp.wrapping_sub(1);
                    4
                }
                0x6D => {
                    self.aram[0x0100 | usize::from(sp)] = y;
                    sp = sp.wrapping_sub(1);
                    4
                }
                0xAE => {
                    sp = sp.wrapping_add(1);
                    a = self.aram[0x0100 | usize::from(sp)];
                    4
                }
                0xCE => {
                    sp = sp.wrapping_add(1);
                    x = self.aram[0x0100 | usize::from(sp)];
                    4
                }
                0xEE => {
                    sp = sp.wrapping_add(1);
                    y = self.aram[0x0100 | usize::from(sp)];
                    4
                }
                // Cold opcode fallback
                _ => {
                    flush_locals!();
                    let cyc = self.execute_opcode(op);
                    reload_locals!();
                    if self.stopped || self.test_reg != 0x0A {
                        let scaled = cyc << self.cpu_cycle_shift();
                        cycle_accum += scaled;
                        if self.timers_running() {
                            timer_pending += scaled;
                        }
                        break;
                    }
                    cyc
                }
            };

            cycle_accum += cycles;
            timer_pending += cycles;
        }

        flush_locals!();
    }

    /// Generates `out.len()` native 32 kHz stereo samples using lazy S-DSP
    /// batching (catching up the S-DSP in voice-major chunks of up to 64
    /// samples on `$00F3` register accesses, sensitive ARAM writes, and chunk
    /// boundaries — bit-identical to calling [`Spc700::step_dsp_frame`] in a
    /// loop).
    pub fn clock_native_samples(&mut self, out: &mut [[i16; 2]]) {
        for chunk in out.chunks_mut(DSP_BATCH_MAX) {
            let target = chunk.len() as u8;
            self.dsp_batch_pos = 0;
            self.dsp_batch_produced = 0;

            while self.dsp_batch_pos < target {
                if !self.stopped && self.test_reg == 0x0A {
                    self.run_cpu_chunk_fast(target);
                    continue;
                }
                while self.cycle_accum < SPC_CYCLES_PER_DSP_SAMPLE {
                    let base = if self.stopped { 4 } else { self.execute_next() };
                    let cycles = base << self.cpu_cycle_shift();
                    self.cycle_accum += cycles;
                    if self.timers_running() {
                        self.timer_pending += cycles;
                    }
                }
                self.cycle_accum -= SPC_CYCLES_PER_DSP_SAMPLE;
                self.dsp_batch_pos += 1;
            }

            self.sync_timers();
            self.flush_dsp_batch();
            chunk.copy_from_slice(&self.dsp_batch_buf[..chunk.len()]);
            self.dsp_batch_pos = 0;
            self.dsp_batch_produced = 0;
        }
    }

    /// Generates one 32 kHz sample and returns `(per_voice_stereo, mixed_stereo)`.
    pub fn step_dsp_frame_voices(&mut self) -> ([[i16; 2]; 8], [i16; 2]) {
        if self.idle_hint
            && self.cycle_accum < SPC_CYCLES_PER_DSP_SAMPLE
            && !self.try_skip_idle_timer_poll(SPC_CYCLES_PER_DSP_SAMPLE - self.cycle_accum)
        {
            self.idle_hint = false;
        }
        while self.cycle_accum < SPC_CYCLES_PER_DSP_SAMPLE {
            let base = if self.stopped { 4 } else { self.execute_next() };
            let cycles = base << self.cpu_cycle_shift();
            self.cycle_accum += cycles;
            if self.timers_running() {
                self.timer_pending += cycles;
            }
        }
        self.sync_timers();
        self.cycle_accum -= SPC_CYCLES_PER_DSP_SAMPLE;
        self.dsp.step_sample_voices(&mut self.aram)
    }

    #[inline(always)]
    pub(crate) fn dp(&self, offset: u8) -> u16 {
        (u16::from(self.psw & FLAG_P) << 3) | u16::from(offset)
    }

    #[inline(always)]
    pub(crate) fn fetch_u8(&mut self) -> u8 {
        let pc = self.pc;
        self.pc = pc.wrapping_add(1);
        if pc < 0xFFC0 && (pc & 0xFFF0) != 0x00F0 {
            self.aram[usize::from(pc)]
        } else {
            self.read_slow(pc)
        }
    }

    #[inline(always)]
    pub(crate) fn fetch_u16(&mut self) -> u16 {
        let lo = self.fetch_u8();
        let hi = self.fetch_u8();
        u16::from_le_bytes([lo, hi])
    }

    #[inline(always)]
    pub(crate) fn read_u16_dp(&mut self, offset: u8) -> u16 {
        let lo = self.read(self.dp(offset));
        let hi = self.read(self.dp(offset.wrapping_add(1)));
        u16::from_le_bytes([lo, hi])
    }

    #[inline(always)]
    pub(crate) fn write_u16_dp(&mut self, offset: u8, val: u16) {
        let [lo, hi] = val.to_le_bytes();
        self.write(self.dp(offset), lo);
        self.write(self.dp(offset.wrapping_add(1)), hi);
    }

    #[inline(always)]
    pub(crate) fn read_u16_abs(&mut self, addr: u16) -> u16 {
        let lo = self.read(addr);
        let hi = self.read(addr.wrapping_add(1));
        u16::from_le_bytes([lo, hi])
    }

    #[inline(always)]
    pub(crate) fn push_u8(&mut self, val: u8) {
        if (self.test_reg & 0x02) != 0 {
            self.aram[0x0100 | usize::from(self.sp)] = val;
        }
        self.sp = self.sp.wrapping_sub(1);
    }

    #[inline(always)]
    pub(crate) fn pop_u8(&mut self) -> u8 {
        self.sp = self.sp.wrapping_add(1);
        self.aram[0x0100 | usize::from(self.sp)]
    }

    #[inline(always)]
    pub(crate) fn push_u16(&mut self, val: u16) {
        let [lo, hi] = val.to_le_bytes();
        self.push_u8(hi);
        self.push_u8(lo);
    }

    #[inline(always)]
    pub(crate) fn pop_u16(&mut self) -> u16 {
        let lo = self.pop_u8();
        let hi = self.pop_u8();
        u16::from_le_bytes([lo, hi])
    }

    #[inline(always)]
    pub(crate) fn flag(&self, mask: u8) -> bool {
        (self.psw & mask) != 0
    }

    #[inline(always)]
    pub(crate) fn set_flag(&mut self, mask: u8, on: bool) {
        if on {
            self.psw |= mask;
        } else {
            self.psw &= !mask;
        }
    }

    #[inline(always)]
    pub(crate) fn set_nz(&mut self, val: u8) {
        self.psw =
            (self.psw & !(FLAG_N | FLAG_Z)) | (val & FLAG_N) | if val == 0 { FLAG_Z } else { 0 };
    }

    #[inline(always)]
    pub(crate) fn set_nz16(&mut self, val: u16) {
        self.psw = (self.psw & !(FLAG_N | FLAG_Z))
            | if (val & 0x8000) != 0 { FLAG_N } else { 0 }
            | if val == 0 { FLAG_Z } else { 0 };
    }

    #[inline(always)]
    pub(crate) fn branch(&mut self, cond: bool, rel: i8) -> u32 {
        if cond {
            self.pc = self.pc.wrapping_add(rel as i16 as u16);
            4
        } else {
            2
        }
    }
}

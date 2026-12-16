//! Clean-room Sony S-DSP 8-voice 32 kHz stereo synthesizer (`#![no_std]`).
//!
//! Models the SNES S-DSP architecture from public hardware documentation
//! (Anomie's S-DSP register/implementation reference and fullsnes):
//! - 8 voices with 9-byte BRR ADPCM decoding (filters 0–3, shift >12 clamp,
//!   signed 15-bit wrap) and 512-entry 11-bit Gaussian interpolation (including
//!   the hardware 15-bit wrap after tap 3).
//! - Global `0x7800`-modulo rate counter, ADSR and all 5 GAIN envelope modes,
//!   every-other-sample `KON`/`KOF` polling with 5-sample `KON` muted startup,
//!   and continuous pitch/BRR advancement in `Release` for accurate `ENDX`.
//! - 15-bit LFSR noise (`NON`), hardware `>> 5` pitch modulation (`PMON`,
//!   14-bit clamp, disabled on voice 0), per-voice accumulator clamping, and
//!   the 8-tap FIR echo filter (16-bit wrapping on taps 0–6, clamping on tap 7)
//!   backed by ARAM.

/// Native SNES S-DSP output sample rate in hertz (`1,024,000 / 32`).
pub const DSP_SAMPLE_RATE: u32 = 32_000;

/// Number of S-DSP hardware voices.
pub const VOICE_COUNT: usize = 8;

/// 512-entry 11-bit S-DSP Gaussian interpolation table.
const GAUSS_TABLE: [i16; 512] = [
    0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000,
    0x000, 0x000, 0x000, 0x001, 0x001, 0x001, 0x001, 0x001, 0x001, 0x001, 0x001, 0x001, 0x001,
    0x001, 0x002, 0x002, 0x002, 0x002, 0x002, 0x002, 0x002, 0x003, 0x003, 0x003, 0x003, 0x003,
    0x004, 0x004, 0x004, 0x004, 0x004, 0x005, 0x005, 0x005, 0x005, 0x006, 0x006, 0x006, 0x006,
    0x007, 0x007, 0x007, 0x008, 0x008, 0x008, 0x009, 0x009, 0x009, 0x00A, 0x00A, 0x00A, 0x00B,
    0x00B, 0x00B, 0x00C, 0x00C, 0x00D, 0x00D, 0x00E, 0x00E, 0x00F, 0x00F, 0x00F, 0x010, 0x010,
    0x011, 0x011, 0x012, 0x013, 0x013, 0x014, 0x014, 0x015, 0x015, 0x016, 0x017, 0x017, 0x018,
    0x018, 0x019, 0x01A, 0x01B, 0x01B, 0x01C, 0x01D, 0x01D, 0x01E, 0x01F, 0x020, 0x020, 0x021,
    0x022, 0x023, 0x024, 0x024, 0x025, 0x026, 0x027, 0x028, 0x029, 0x02A, 0x02B, 0x02C, 0x02D,
    0x02E, 0x02F, 0x030, 0x031, 0x032, 0x033, 0x034, 0x035, 0x036, 0x037, 0x038, 0x03A, 0x03B,
    0x03C, 0x03D, 0x03E, 0x040, 0x041, 0x042, 0x043, 0x045, 0x046, 0x047, 0x049, 0x04A, 0x04C,
    0x04D, 0x04E, 0x050, 0x051, 0x053, 0x054, 0x056, 0x057, 0x059, 0x05A, 0x05C, 0x05E, 0x05F,
    0x061, 0x063, 0x064, 0x066, 0x068, 0x06A, 0x06B, 0x06D, 0x06F, 0x071, 0x073, 0x075, 0x076,
    0x078, 0x07A, 0x07C, 0x07E, 0x080, 0x082, 0x084, 0x086, 0x089, 0x08B, 0x08D, 0x08F, 0x091,
    0x093, 0x096, 0x098, 0x09A, 0x09C, 0x09F, 0x0A1, 0x0A3, 0x0A6, 0x0A8, 0x0AB, 0x0AD, 0x0AF,
    0x0B2, 0x0B4, 0x0B7, 0x0BA, 0x0BC, 0x0BF, 0x0C1, 0x0C4, 0x0C7, 0x0C9, 0x0CC, 0x0CF, 0x0D2,
    0x0D4, 0x0D7, 0x0DA, 0x0DD, 0x0E0, 0x0E3, 0x0E6, 0x0E9, 0x0EC, 0x0EF, 0x0F2, 0x0F5, 0x0F8,
    0x0FB, 0x0FE, 0x101, 0x104, 0x107, 0x10B, 0x10E, 0x111, 0x114, 0x118, 0x11B, 0x11E, 0x122,
    0x125, 0x129, 0x12C, 0x130, 0x133, 0x137, 0x13A, 0x13E, 0x141, 0x145, 0x148, 0x14C, 0x150,
    0x153, 0x157, 0x15B, 0x15F, 0x162, 0x166, 0x16A, 0x16E, 0x172, 0x176, 0x17A, 0x17D, 0x181,
    0x185, 0x189, 0x18D, 0x191, 0x195, 0x19A, 0x19E, 0x1A2, 0x1A6, 0x1AA, 0x1AE, 0x1B2, 0x1B7,
    0x1BB, 0x1BF, 0x1C3, 0x1C8, 0x1CC, 0x1D0, 0x1D5, 0x1D9, 0x1DD, 0x1E2, 0x1E6, 0x1EB, 0x1EF,
    0x1F3, 0x1F8, 0x1FC, 0x201, 0x205, 0x20A, 0x20F, 0x213, 0x218, 0x21C, 0x221, 0x226, 0x22A,
    0x22F, 0x233, 0x238, 0x23D, 0x241, 0x246, 0x24B, 0x250, 0x254, 0x259, 0x25E, 0x263, 0x267,
    0x26C, 0x271, 0x276, 0x27B, 0x280, 0x284, 0x289, 0x28E, 0x293, 0x298, 0x29D, 0x2A2, 0x2A6,
    0x2AB, 0x2B0, 0x2B5, 0x2BA, 0x2BF, 0x2C4, 0x2C9, 0x2CE, 0x2D3, 0x2D8, 0x2DC, 0x2E1, 0x2E6,
    0x2EB, 0x2F0, 0x2F5, 0x2FA, 0x2FF, 0x304, 0x309, 0x30E, 0x313, 0x318, 0x31D, 0x322, 0x326,
    0x32B, 0x330, 0x335, 0x33A, 0x33F, 0x344, 0x349, 0x34E, 0x353, 0x357, 0x35C, 0x361, 0x366,
    0x36B, 0x370, 0x374, 0x379, 0x37E, 0x383, 0x388, 0x38C, 0x391, 0x396, 0x39B, 0x39F, 0x3A4,
    0x3A9, 0x3AD, 0x3B2, 0x3B7, 0x3BB, 0x3C0, 0x3C5, 0x3C9, 0x3CE, 0x3D2, 0x3D7, 0x3DC, 0x3E0,
    0x3E5, 0x3E9, 0x3ED, 0x3F2, 0x3F6, 0x3FB, 0x3FF, 0x403, 0x408, 0x40C, 0x410, 0x415, 0x419,
    0x41D, 0x421, 0x425, 0x42A, 0x42E, 0x432, 0x436, 0x43A, 0x43E, 0x442, 0x446, 0x44A, 0x44E,
    0x452, 0x455, 0x459, 0x45D, 0x461, 0x465, 0x468, 0x46C, 0x470, 0x473, 0x477, 0x47A, 0x47E,
    0x481, 0x485, 0x488, 0x48C, 0x48F, 0x492, 0x496, 0x499, 0x49C, 0x49F, 0x4A2, 0x4A6, 0x4A9,
    0x4AC, 0x4AF, 0x4B2, 0x4B5, 0x4B7, 0x4BA, 0x4BD, 0x4C0, 0x4C3, 0x4C5, 0x4C8, 0x4CB, 0x4CD,
    0x4D0, 0x4D2, 0x4D5, 0x4D7, 0x4D9, 0x4DC, 0x4DE, 0x4E0, 0x4E3, 0x4E5, 0x4E7, 0x4E9, 0x4EB,
    0x4ED, 0x4EF, 0x4F1, 0x4F3, 0x4F5, 0x4F6, 0x4F8, 0x4FA, 0x4FB, 0x4FD, 0x4FF, 0x500, 0x502,
    0x503, 0x504, 0x506, 0x507, 0x508, 0x50A, 0x50B, 0x50C, 0x50D, 0x50E, 0x50F, 0x510, 0x511,
    0x511, 0x512, 0x513, 0x514, 0x514, 0x515, 0x516, 0x516, 0x517, 0x517, 0x517, 0x518, 0x518,
    0x518, 0x518, 0x518, 0x519, 0x519,
];

pub(crate) const COUNTER_MODULO: u32 = 0x7800;

const COUNTER_RATE: [u16; 32] = [
    0, 2048, 1536, 1280, 1024, 768, 640, 512, 384, 320, 256, 192, 160, 128, 96, 80, 64, 48, 40, 32,
    24, 20, 16, 12, 10, 8, 6, 5, 4, 3, 2, 1,
];

const COUNTER_OFFSET: [u16; 32] = [
    0, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040,
    536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 0, 0,
];

/// ADSR / Release envelope stage of an S-DSP voice.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EnvelopeMode {
    Attack,
    Decay,
    Sustain,
    Release,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Voice {
    pub(crate) active: bool,
    pub(crate) kon_delay: u8,
    pub(crate) brr_addr: u16,
    pub(crate) block_buf: [i16; 19],
    pub(crate) sample_pos: u32,
    pub(crate) prev1: i32,
    pub(crate) prev2: i32,
    pub(crate) last_loop: bool,
    pub(crate) last_end: bool,
    pub(crate) env: i32,
    pub(crate) env_mode: EnvelopeMode,
}

impl Default for Voice {
    fn default() -> Self {
        Self {
            active: false,
            kon_delay: 0,
            brr_addr: 0,
            block_buf: [0; 19],
            sample_pos: 0,
            prev1: 0,
            prev2: 0,
            last_loop: false,
            last_end: false,
            env: 0,
            env_mode: EnvelopeMode::Release,
        }
    }
}

/// Decodes one 9-byte SNES BRR block into 16 signed 15-bit-precision PCM
/// samples, returning `(loop_flag, end_flag)`.
pub fn decode_brr_block(
    block: &[u8; 9],
    prev1: &mut i32,
    prev2: &mut i32,
    out: &mut [i16; 16],
) -> (bool, bool) {
    let header = block[0];
    let shift = header >> 4;
    let filter = (header >> 2) & 3;
    let loop_flag = (header & 0x02) != 0;
    let end_flag = (header & 0x01) != 0;

    for (byte_idx, &packed) in block[1..9].iter().enumerate() {
        let hi = (packed as i8) >> 4;
        let lo = ((packed << 4) as i8) >> 4;
        for (sub_idx, nibble) in [hi, lo].into_iter().enumerate() {
            let shifted = if shift <= 12 {
                (i32::from(nibble) << shift) >> 1
            } else if nibble < 0 {
                -2048
            } else {
                0
            };

            let p1 = *prev1;
            let p2 = *prev2;
            let filtered = match filter {
                0 => shifted,
                1 => shifted + p1 + ((-p1) >> 4),
                2 => shifted + (p1 << 1) + ((-(p1 * 3)) >> 5) - p2 + (p2 >> 4),
                3 => shifted + (p1 << 1) + ((-(p1 * 13)) >> 6) - p2 + ((p2 * 3) >> 4),
                _ => unreachable!(),
            };

            let clamped = filtered.clamp(-32_768, 32_767) as i16;
            // S-DSP wraps 16-bit BRR decoder output to signed 15-bit precision.
            let sample15 = (clamped << 1) >> 1;
            *prev2 = p1;
            *prev1 = i32::from(sample15);
            out[byte_idx * 2 + sub_idx] = sample15;
        }
    }

    (loop_flag, end_flag)
}

/// Decodes a sequence of 9-byte BRR blocks into `out` until an `end` block or
/// `out` fills, returning the number of samples written (`#![no_std]`).
pub fn decode_brr_into(brr_bytes: &[u8], out: &mut [i16]) -> usize {
    let mut prev1 = 0i32;
    let mut prev2 = 0i32;
    let mut block_out = [0i16; 16];
    let mut written = 0usize;

    for block in brr_bytes.as_chunks::<9>().0 {
        if written + 16 > out.len() {
            break;
        }
        let (_, end_flag) = decode_brr_block(block, &mut prev1, &mut prev2, &mut block_out);
        out[written..written + 16].copy_from_slice(&block_out);
        written += 16;
        if end_flag {
            break;
        }
    }
    written
}

/// Clean-room Sony S-DSP 8-voice 32 kHz stereo synthesizer.
#[derive(Debug, Clone)]
pub struct Dsp {
    pub(crate) regs: [u8; 128],
    pub(crate) voices: [Voice; VOICE_COUNT],
    pub(crate) kon_pending: u8,
    pub(crate) every_other_sample: bool,
    pub(crate) counter: u32,
    pub(crate) noise: i32,
    pub(crate) echo_pos: u16,
    pub(crate) echo_len: u16,
    pub(crate) fir_l: [i32; 8],
    pub(crate) fir_r: [i32; 8],
    pub(crate) fir_pos: u8,
    pub(crate) voice_mute_mask: u8,
}

impl Default for Dsp {
    fn default() -> Self {
        Self::new()
    }
}

impl Dsp {
    /// Creates an S-DSP in its power-on state (`FLG = 0xE0`: soft reset,
    /// muted, echo writes disabled; noise LFSR `0x4000`).
    pub fn new() -> Self {
        let mut regs = [0u8; 128];
        regs[0x6C] = 0xE0;
        Self {
            regs,
            voices: [Voice::default(); VOICE_COUNT],
            kon_pending: 0,
            every_other_sample: true,
            counter: 0,
            noise: 0x4000,
            echo_pos: 0,
            echo_len: 4,
            fir_l: [0; 8],
            fir_r: [0; 8],
            fir_pos: 0,
            voice_mute_mask: 0,
        }
    }

    /// Resets the S-DSP to its power-on state, preserving the host voice mute mask.
    pub fn reset(&mut self) {
        let mute = self.voice_mute_mask;
        *self = Self::new();
        self.voice_mute_mask = mute;
    }

    /// Loads a 128-byte S-DSP register snapshot (e.g. from an `.spc` file).
    pub fn load_regs(&mut self, regs: &[u8; 128]) {
        self.reset();
        self.regs = *regs;
        self.echo_len = ((u16::from(self.regs[0x7D] & 0x0F)) << 11).max(4);
        if (self.regs[0x6C] & 0x80) == 0 && self.regs[0x4C] != 0 {
            self.kon_pending = self.regs[0x4C];
        }
    }

    /// Read-only view of all 128 S-DSP registers.
    pub fn regs(&self) -> &[u8; 128] {
        &self.regs
    }

    /// Reads an S-DSP register (mirrors `$80..=$FF` to `$00..=$7F`).
    #[inline]
    pub fn read_reg(&self, addr: u8) -> u8 {
        self.regs[usize::from(addr & 0x7F)]
    }

    /// Writes an S-DSP register (`$00..=$7F`; addresses `>= $80` are ignored
    /// on hardware when accessed through the S-SMP DSP bus).
    #[inline]
    pub fn write_reg(&mut self, addr: u8, val: u8) {
        let reg = addr & 0x7F;
        match reg {
            0x4C => {
                self.regs[0x4C] = val;
                self.kon_pending |= val;
            }
            0x7C => {
                // Any write to ENDX clears all 8 voice end flags.
                self.regs[0x7C] = 0;
            }
            _ => {
                self.regs[usize::from(reg)] = val;
            }
        }
    }

    /// Sets the host voice mute bitmask (bits 0..=7 mute voices 0..=7 in the
    /// output mix while keeping envelopes, BRR decoding, `PMON`, and `ENDX`
    /// running normally). Persists across [`Dsp::reset`].
    pub fn set_voice_mute_mask(&mut self, mask: u8) {
        self.voice_mute_mask = mask;
    }

    /// Current host voice mute bitmask.
    pub fn voice_mute_mask(&self) -> u8 {
        self.voice_mute_mask
    }

    /// Mutes or unmutes one voice (`0..8`).
    ///
    /// # Panics
    ///
    /// Panics when `voice >= VOICE_COUNT`.
    pub fn set_voice_muted(&mut self, voice: usize, muted: bool) {
        assert!(voice < VOICE_COUNT, "voice index {voice} out of range");
        let bit = 1u8 << voice;
        if muted {
            self.voice_mute_mask |= bit;
        } else {
            self.voice_mute_mask &= !bit;
        }
    }

    /// Whether `voice` (`0..8`) is muted in the host mix.
    ///
    /// # Panics
    ///
    /// Panics when `voice >= VOICE_COUNT`.
    pub fn is_voice_muted(&self, voice: usize) -> bool {
        assert!(voice < VOICE_COUNT, "voice index {voice} out of range");
        (self.voice_mute_mask & (1u8 << voice)) != 0
    }

    /// Whether voice `idx` (`0..8`) is active.
    pub fn voice_active(&self, idx: usize) -> bool {
        self.voices.get(idx).is_some_and(|v| v.active)
    }

    /// Current 11-bit envelope level (`0..=0x7FF`) of voice `idx`.
    pub fn voice_env(&self, idx: usize) -> i32 {
        self.voices.get(idx).map_or(0, |v| v.env)
    }

    /// Current envelope mode of voice `idx`.
    pub fn voice_env_mode(&self, idx: usize) -> EnvelopeMode {
        self.voices
            .get(idx)
            .map_or(EnvelopeMode::Release, |v| v.env_mode)
    }

    /// Current 15-bit noise LFSR state.
    pub fn noise_level(&self) -> i16 {
        (self.noise as i16) << 1
    }

    #[inline]
    fn counter_poll(&self, rate: u8) -> bool {
        let period = COUNTER_RATE[usize::from(rate & 0x1F)];
        if period == 0 {
            return false;
        }
        let offset = u32::from(COUNTER_OFFSET[usize::from(rate & 0x1F)]);
        (self.counter + offset).is_multiple_of(u32::from(period))
    }

    /// Generates one 32 kHz stereo `[left, right]` PCM sample pair while
    /// updating ARAM echo state.
    #[inline]
    pub fn step_sample(&mut self, aram: &mut [u8; 65_536]) -> [i16; 2] {
        self.step_sample_inner::<false>(aram).1
    }

    /// Generates one 32 kHz sample and returns `(per_voice_stereo, mixed_stereo)`
    /// where `per_voice_stereo[v]` is voice `v`'s dry stereo contribution
    /// before master volume and echo mixing.
    pub fn step_sample_voices(&mut self, aram: &mut [u8; 65_536]) -> ([[i16; 2]; 8], [i16; 2]) {
        self.step_sample_inner::<true>(aram)
    }

    #[inline]
    fn step_sample_inner<const CAPTURE_VOICES: bool>(
        &mut self,
        aram: &mut [u8; 65_536],
    ) -> ([[i16; 2]; 8], [i16; 2]) {
        self.counter = if self.counter == 0 {
            COUNTER_MODULO - 1
        } else {
            self.counter - 1
        };

        let flg = self.regs[0x6C];
        let soft_reset = (flg & 0x80) != 0;
        let muted = (flg & 0x40) != 0;
        let echo_write_disabled = soft_reset || (flg & 0x20) != 0;

        if self.counter_poll(flg & 0x1F) {
            let feedback = ((self.noise << 14) ^ (self.noise << 13)) & 0x4000;
            self.noise = feedback | (self.noise >> 1);
        }

        if soft_reset {
            self.kon_pending = 0;
            for v in 0..VOICE_COUNT {
                self.voices[v].active = false;
                self.voices[v].kon_delay = 0;
                self.voices[v].env = 0;
                self.voices[v].env_mode = EnvelopeMode::Release;
                self.regs[v * 0x10 + 8] = 0;
                self.regs[v * 0x10 + 9] = 0;
            }
        }

        // Hardware polls KON and KOF every second sample (64 SPC cycles).
        let poll_keys = self.every_other_sample;
        self.every_other_sample = !self.every_other_sample;

        let dir_page = u16::from(self.regs[0x5D]) << 8;
        let kof = if poll_keys { self.regs[0x5C] } else { 0 };
        let kon = if poll_keys {
            let k = self.kon_pending;
            self.kon_pending = 0;
            k
        } else {
            0
        };
        let pmon = self.regs[0x2D] & !1;
        let non = self.regs[0x3D];
        let eon = self.regs[0x4D];
        let mute_mask = self.voice_mute_mask;

        let mut main_l = 0i32;
        let mut main_r = 0i32;
        let mut echo_in_l = 0i32;
        let mut echo_in_r = 0i32;
        let mut prev_voice_out = 0i32;
        let mut voice_outputs = [[0i16; 2]; VOICE_COUNT];

        for v in 0..VOICE_COUNT {
            let base = v * 0x10;
            let mask = 1u8 << v;

            if !soft_reset && (kon & mask) != 0 {
                let srcn = u16::from(self.regs[base + 4]);
                let entry = dir_page.wrapping_add(srcn * 4);
                let start_addr = read_aram_u16(aram, entry);
                let voice = &mut self.voices[v];
                voice.active = true;
                voice.kon_delay = 5;
                voice.brr_addr = start_addr;
                voice.block_buf = [0; 19];
                voice.sample_pos = 0;
                voice.prev1 = 0;
                voice.prev2 = 0;
                voice.env = 0;
                voice.env_mode = EnvelopeMode::Attack;
                self.regs[0x7C] &= !mask;
                decode_into_voice(aram, voice);
            } else if (kof & mask) != 0 && self.voices[v].active {
                self.voices[v].env_mode = EnvelopeMode::Release;
            }

            let voice_out = self.step_voice(v, non, pmon, dir_page, prev_voice_out, aram);
            prev_voice_out = voice_out;

            if (mute_mask & mask) == 0 {
                let vol_l = i32::from(self.regs[base] as i8);
                let vol_r = i32::from(self.regs[base + 1] as i8);
                let ch_l = (voice_out * vol_l) >> 7;
                let ch_r = (voice_out * vol_r) >> 7;
                if CAPTURE_VOICES {
                    voice_outputs[v] = [
                        ch_l.clamp(-32_768, 32_767) as i16,
                        ch_r.clamp(-32_768, 32_767) as i16,
                    ];
                }
                main_l = (main_l + ch_l).clamp(-32_768, 32_767);
                main_r = (main_r + ch_r).clamp(-32_768, 32_767);
                if (eon & mask) != 0 {
                    echo_in_l = (echo_in_l + ch_l).clamp(-32_768, 32_767);
                    echo_in_r = (echo_in_r + ch_r).clamp(-32_768, 32_767);
                }
            }
        }

        // Echo buffer read and 8-tap FIR filter.
        // Hardware wraps 16-bit signed across taps 0..=6 and clamps only on tap 7.
        let esa = u16::from(self.regs[0x6D]) << 8;
        let echo_addr = esa.wrapping_add(self.echo_pos);
        let ram_l = i32::from(read_aram_u16(aram, echo_addr) as i16) >> 1;
        let ram_r = i32::from(read_aram_u16(aram, echo_addr.wrapping_add(2)) as i16) >> 1;
        let fir_pos = usize::from(self.fir_pos);
        self.fir_l[fir_pos] = ram_l;
        self.fir_r[fir_pos] = ram_r;

        let mut fir_sum_l = 0i32;
        let mut fir_sum_r = 0i32;
        for tap in 0..7 {
            let idx = (fir_pos + 1 + tap) & 7;
            let coeff = i32::from(self.regs[tap * 0x10 + 0x0F] as i8);
            fir_sum_l = (fir_sum_l + ((self.fir_l[idx] * coeff) >> 6)) as i16 as i32;
            fir_sum_r = (fir_sum_r + ((self.fir_r[idx] * coeff) >> 6)) as i16 as i32;
        }
        let last_coeff = i32::from(self.regs[7 * 0x10 + 0x0F] as i8);
        let fir_out_l =
            (fir_sum_l + ((self.fir_l[fir_pos] * last_coeff) >> 6)).clamp(-32_768, 32_767) & !1;
        let fir_out_r =
            (fir_sum_r + ((self.fir_r[fir_pos] * last_coeff) >> 6)).clamp(-32_768, 32_767) & !1;
        self.fir_pos = ((fir_pos + 1) & 7) as u8;

        let mvol_l = i32::from(self.regs[0x0C] as i8);
        let mvol_r = i32::from(self.regs[0x1C] as i8);
        let evol_l = i32::from(self.regs[0x2C] as i8);
        let evol_r = i32::from(self.regs[0x3C] as i8);

        let mixed_l =
            (((main_l * mvol_l) >> 7) + ((fir_out_l * evol_l) >> 7)).clamp(-32_768, 32_767);
        let mixed_r =
            (((main_r * mvol_r) >> 7) + ((fir_out_r * evol_r) >> 7)).clamp(-32_768, 32_767);

        if !echo_write_disabled {
            let efb = i32::from(self.regs[0x0D] as i8);
            let write_l =
                ((echo_in_l + ((fir_out_l * efb) >> 7)).clamp(-32_768, 32_767) as i16) & !1i16;
            let write_r =
                ((echo_in_r + ((fir_out_r * efb) >> 7)).clamp(-32_768, 32_767) as i16) & !1i16;
            write_aram_u16(aram, echo_addr, write_l as u16);
            write_aram_u16(aram, echo_addr.wrapping_add(2), write_r as u16);
        }

        self.echo_pos = self.echo_pos.wrapping_add(4);
        if self.echo_pos >= self.echo_len {
            self.echo_pos = 0;
            self.echo_len = ((u16::from(self.regs[0x7D] & 0x0F)) << 11).max(4);
        }

        let mixed = if muted || soft_reset {
            [0, 0]
        } else {
            [mixed_l as i16, mixed_r as i16]
        };
        (voice_outputs, mixed)
    }

    #[inline]
    fn step_voice(
        &mut self,
        v: usize,
        non: u8,
        pmon: u8,
        dir_page: u16,
        prev_voice_out: i32,
        aram: &[u8; 65_536],
    ) -> i32 {
        let base = v * 0x10;
        let mask = 1u8 << v;

        if !self.voices[v].active {
            self.regs[base + 8] = 0;
            self.regs[base + 9] = 0;
            return 0;
        }

        // Hardware 5-sample KON startup mute/prefetch delay.
        if self.voices[v].kon_delay > 0 {
            self.voices[v].kon_delay -= 1;
            self.voices[v].env = 0;
            self.regs[base + 8] = 0;
            self.regs[base + 9] = 0;
            return 0;
        }

        let adsr1 = self.regs[base + 5];
        let adsr2 = self.regs[base + 6];
        let gain = self.regs[base + 7];
        self.advance_voice_envelope(v, adsr1, adsr2, gain);

        let voice = &mut self.voices[v];
        let sample_val = if (non & mask) != 0 {
            i32::from((self.noise as i16) << 1)
        } else {
            gaussian_interpolate(&voice.block_buf, voice.sample_pos)
        };

        let voice_out = ((sample_val * voice.env) >> 11) & !1;
        self.regs[base + 8] = (voice.env >> 4) as u8;
        self.regs[base + 9] = (voice_out >> 8) as u8;

        let base_pitch = i32::from(u16::from_le_bytes([
            self.regs[base + 2],
            self.regs[base + 3] & 0x3F,
        ]));
        let modulated_pitch = if (pmon & mask) != 0 {
            (base_pitch + (((prev_voice_out >> 5) * base_pitch) >> 10)).clamp(0, 0x3FFF)
        } else {
            base_pitch
        };
        voice.sample_pos = voice.sample_pos.saturating_add(modulated_pitch as u32);

        while voice.sample_pos >= 0x1_0000 {
            voice.sample_pos -= 0x1_0000;
            voice.block_buf.copy_within(16..19, 0);

            if voice.last_end {
                self.regs[0x7C] |= mask;
                if voice.last_loop {
                    let srcn = u16::from(self.regs[base + 4]);
                    let loop_entry = dir_page.wrapping_add(srcn * 4 + 2);
                    voice.brr_addr = read_aram_u16(aram, loop_entry);
                    decode_into_voice(aram, voice);
                } else {
                    voice.env = 0;
                    voice.env_mode = EnvelopeMode::Release;
                    voice.active = false;
                    self.regs[base + 8] = 0;
                    break;
                }
            } else {
                voice.brr_addr = voice.brr_addr.wrapping_add(9);
                decode_into_voice(aram, voice);
            }
        }

        voice_out
    }

    #[inline]
    fn advance_voice_envelope(&mut self, v: usize, adsr1: u8, adsr2: u8, gain: u8) {
        if self.voices[v].env_mode == EnvelopeMode::Release {
            // Hardware decrements Release by 8 every sample; pitch and BRR continue
            // running so ENDX remains accurate even after env reaches 0.
            self.voices[v].env = (self.voices[v].env - 8).max(0);
            return;
        }

        let mut env = self.voices[v].env;
        if (adsr1 & 0x80) != 0 {
            match self.voices[v].env_mode {
                EnvelopeMode::Attack => {
                    let ar = adsr1 & 0x0F;
                    let rate = ar * 2 + 1;
                    if self.counter_poll(rate) {
                        env += if ar == 0x0F { 1024 } else { 32 };
                        if env > 0x7FF {
                            env = 0x7FF;
                            self.voices[v].env_mode = EnvelopeMode::Decay;
                        }
                    }
                }
                EnvelopeMode::Decay => {
                    let dr = (adsr1 >> 4) & 0x07;
                    let sl = i32::from((adsr2 >> 5) & 0x07);
                    if (env >> 8) <= sl {
                        self.voices[v].env_mode = EnvelopeMode::Sustain;
                    } else {
                        let rate = dr * 2 + 16;
                        if self.counter_poll(rate) {
                            env -= ((env - 1) >> 8) + 1;
                            if (env >> 8) <= sl {
                                self.voices[v].env_mode = EnvelopeMode::Sustain;
                            }
                        }
                    }
                }
                EnvelopeMode::Sustain => {
                    let sr = adsr2 & 0x1F;
                    if self.counter_poll(sr) {
                        env -= ((env - 1) >> 8) + 1;
                    }
                }
                EnvelopeMode::Release => unreachable!(),
            }
        } else if (gain & 0x80) == 0 {
            env = i32::from(gain & 0x7F) << 4;
        } else {
            let rate = gain & 0x1F;
            if self.counter_poll(rate) {
                match (gain >> 5) & 0x03 {
                    0 => env -= 32,
                    1 => env -= ((env - 1) >> 8) + 1,
                    2 => env += 32,
                    3 => env += if env < 0x600 { 32 } else { 8 },
                    _ => unreachable!(),
                }
            }
        }

        self.voices[v].env = env.clamp(0, 0x7FF);
    }
}

#[inline]
fn gaussian_interpolate(buf: &[i16; 19], sample_pos: u32) -> i32 {
    let idx = ((sample_pos >> 12) as usize).min(15);
    let g = ((sample_pos >> 4) & 0xFF) as usize;

    let mut sum = ((i32::from(GAUSS_TABLE[255 - g]) * i32::from(buf[idx])) >> 11)
        + ((i32::from(GAUSS_TABLE[511 - g]) * i32::from(buf[idx + 1])) >> 11)
        + ((i32::from(GAUSS_TABLE[256 + g]) * i32::from(buf[idx + 2])) >> 11);
    // Hardware wraps the 3-tap intermediate sum to signed 15-bit precision.
    sum = ((sum & 0x7FFF) ^ 0x4000) - 0x4000;
    sum += (i32::from(GAUSS_TABLE[g]) * i32::from(buf[idx + 3])) >> 11;
    sum.clamp(-16_384, 16_383) << 1
}

fn decode_into_voice(aram: &[u8; 65_536], voice: &mut Voice) {
    let mut block = [0u8; 9];
    for (i, slot) in block.iter_mut().enumerate() {
        *slot = aram[usize::from(voice.brr_addr.wrapping_add(i as u16))];
    }
    let mut decoded = [0i16; 16];
    let (loop_flag, end_flag) =
        decode_brr_block(&block, &mut voice.prev1, &mut voice.prev2, &mut decoded);
    voice.block_buf[3..19].copy_from_slice(&decoded);
    voice.last_loop = loop_flag;
    voice.last_end = end_flag;
}

#[inline]
fn read_aram_u16(aram: &[u8; 65_536], addr: u16) -> u16 {
    let lo = aram[usize::from(addr)];
    let hi = aram[usize::from(addr.wrapping_add(1))];
    u16::from_le_bytes([lo, hi])
}

#[inline]
fn write_aram_u16(aram: &mut [u8; 65_536], addr: u16, val: u16) {
    let [lo, hi] = val.to_le_bytes();
    aram[usize::from(addr)] = lo;
    aram[usize::from(addr.wrapping_add(1))] = hi;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gaussian_table_sums_to_unit_gain_across_all_phases() {
        for idx in 0..256 {
            let sum = GAUSS_TABLE[255 - idx]
                + GAUSS_TABLE[511 - idx]
                + GAUSS_TABLE[256 + idx]
                + GAUSS_TABLE[idx];
            assert!(
                (2047..=2049).contains(&sum),
                "phase {idx} Gaussian sum {sum} out of 2047..=2049"
            );
        }
    }
}

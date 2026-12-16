//! Clean-room Sony S-DSP 8-voice 32 kHz stereo synthesizer (`#![no_std]`).
//!
//! Models the SNES S-DSP architecture from public hardware documentation
//! (Anomie's S-DSP register/implementation reference and fullsnes):
//! - 8 voices with 4-sample BRR ADPCM group decoding into a 12-sample circular
//!   ring buffer (filters 0–3, shift >12 clamp, signed 15-bit wrap) and
//!   512-entry 11-bit Gaussian interpolation (including the hardware 15-bit
//!   wrap after tap 3).
//! - Global `0x7800`-modulo rate counter, ADSR and all 5 GAIN envelope modes,
//!   every-other-sample `KON`/`KOF` polling with 5-sample `KON` muted startup
//!   (prefetching 3 × 4-sample BRR groups with zero leading-zero smear), and
//!   continuous pitch/BRR advancement in `Release` for accurate `ENDX`.
//! - 15-bit LFSR noise (`NON`), hardware `>> 5` pitch modulation (`PMON`,
//!   14-bit clamp, disabled on voice 0), per-voice accumulator clamping, and
//!   the 8-tap FIR echo filter (16-bit wrapping on taps 0–6, clamping on tap 7)
//!   backed by ARAM.

/// Native SNES S-DSP output sample rate in hertz (`1,024,000 / 32`).
pub const DSP_SAMPLE_RATE: u32 = 32_000;

/// Number of S-DSP hardware voices.
pub const VOICE_COUNT: usize = 8;

/// Length of each voice's hardware BRR sample ring buffer (3 × 4-sample groups).
pub(crate) const BRR_RING_LEN: usize = 12;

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

/// Pre-packed 256×4 Gaussian interpolation table: `GAUSS_PACKED[g]` holds the
/// 4 contiguous tap weights `[GAUSS[255-g], GAUSS[511-g], GAUSS[256+g], GAUSS[g]]`
/// so every voice interpolation fetches all 4 weights in a single 8-byte load.
const fn build_gauss_packed() -> [[i16; 4]; 256] {
    let mut table = [[0i16; 4]; 256];
    let mut g = 0usize;
    while g < 256 {
        table[g] = [
            GAUSS_TABLE[255 - g],
            GAUSS_TABLE[511 - g],
            GAUSS_TABLE[256 + g],
            GAUSS_TABLE[g],
        ];
        g += 1;
    }
    table
}

const GAUSS_PACKED: [[i16; 4]; 256] = build_gauss_packed();

pub(crate) const COUNTER_MODULO: u32 = 0x7800;

const COUNTER_RATE: [u16; 32] = [
    0, 2048, 1536, 1280, 1024, 768, 640, 512, 384, 320, 256, 192, 160, 128, 96, 80, 64, 48, 40, 32,
    24, 20, 16, 12, 10, 8, 6, 5, 4, 3, 2, 1,
];

const COUNTER_OFFSET: [u16; 32] = [
    0, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 536, 0, 1040,
    536, 0, 1040, 536, 0, 1040, 536, 0, 1040, 0, 0,
];

/// Precomputed 32-bit rate-event masks indexed by `trailing_zeros` for the
/// three hardware rate families (`2^k`, `3 * 2^k` with offset 1040, `5 * 2^k`
/// with offset 536), eliminating runtime integer division in `counter_poll`.
const fn build_counter_mask(offset: u16, divisor: u16, len: usize) -> [u32; 12] {
    let mut table = [0u32; 12];
    let mut tz = 0usize;
    while tz < len {
        let mut mask = 0u32;
        let mut r = 1usize;
        while r < 32 {
            let p = COUNTER_RATE[r];
            if COUNTER_OFFSET[r] == offset && p.is_multiple_of(divisor) {
                let q = p / divisor;
                if q.is_power_of_two() && (q.trailing_zeros() as usize) <= tz {
                    mask |= 1u32 << r;
                }
            }
            r += 1;
        }
        table[tz] = mask;
        tz += 1;
    }
    table
}

const MASK_POW2: [u32; 12] = build_counter_mask(0, 1, 12);
const MASK_3X: [u32; 12] = build_counter_mask(1040, 3, 10);
const MASK_5X: [u32; 12] = build_counter_mask(536, 5, 9);

#[inline(always)]
fn compute_counter_events(counter: u32) -> u32 {
    let mut events = MASK_POW2[(counter.trailing_zeros() as usize).min(11)];
    let c3 = counter + 1040;
    if c3.is_multiple_of(3) {
        events |= MASK_3X[(c3.trailing_zeros() as usize).min(9)];
    }
    let c5 = counter + 536;
    if c5.is_multiple_of(5) {
        events |= MASK_5X[(c5.trailing_zeros() as usize).min(8)];
    }
    events
}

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
    /// Byte offset inside the current 9-byte BRR block (`1, 3, 5, 7`).
    pub(crate) brr_offset: u8,
    /// Next 4-sample write position in `brr_buf` (`0, 4, or 8`), which is also
    /// the oldest 4-sample group read by Gaussian interpolation.
    pub(crate) brr_pos: u8,
    /// Doubled 12-sample circular BRR buffer (`brr_buf[i + 12] == brr_buf[i]`)
    /// enabling wrap-free 4-tap Gaussian reads with zero modulo.
    pub(crate) brr_buf: [i16; BRR_RING_LEN * 2],
    /// Fractional interpolation position within the active 4-sample group (`0..0x4000`).
    pub(crate) interp_pos: u16,
    pub(crate) prev1: i32,
    pub(crate) prev2: i32,
    pub(crate) env: i32,
    pub(crate) env_mode: EnvelopeMode,
}

impl Default for Voice {
    fn default() -> Self {
        Self {
            active: false,
            kon_delay: 0,
            brr_addr: 0,
            brr_offset: 1,
            brr_pos: 0,
            brr_buf: [0; BRR_RING_LEN * 2],
            interp_pos: 0,
            prev1: 0,
            prev2: 0,
            env: 0,
            env_mode: EnvelopeMode::Release,
        }
    }
}

impl Voice {
    /// Mirrors `brr_buf[0..12]` into `brr_buf[12..24]` (used after snapshot load).
    pub(crate) fn mirror_brr_ring(&mut self) {
        for i in 0..BRR_RING_LEN {
            self.brr_buf[i + BRR_RING_LEN] = self.brr_buf[i];
        }
    }
}

/// Decodes one BRR nibble with hardware shift (>12 clamp), filter 0..=3, and
/// signed 15-bit wrapping.
#[inline(always)]
fn decode_brr_nibble(nibble: i8, shift: u8, filter: u8, prev1: &mut i32, prev2: &mut i32) -> i16 {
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
    let sample15 = (clamped << 1) >> 1;
    *prev2 = p1;
    *prev1 = i32::from(sample15);
    sample15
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
        out[byte_idx * 2] = decode_brr_nibble(hi, shift, filter, prev1, prev2);
        out[byte_idx * 2 + 1] = decode_brr_nibble(lo, shift, filter, prev1, prev2);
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

/// Maximum number of 32 kHz S-DSP samples processed in a single voice-major batch.
pub(crate) const DSP_BATCH_MAX: usize = 128;

/// Returns `true` if `rate` can fire at any point during `n` consecutive
/// decrements starting from `start_counter` (`c_0 = dec(start_counter)` .. `c_{n-1}`).
#[inline(always)]
fn rate_may_fire_in_batch(start_counter: u32, n: u32, rate: u8) -> bool {
    let r = usize::from(rate & 0x1F);
    let p = u32::from(COUNTER_RATE[r]);
    if p == 0 {
        return false;
    }
    if p <= n {
        return true;
    }
    // Wrap-around inside the batch (1 <= start_counter < n): conservatively true.
    if start_counter > 0 && start_counter < n {
        return true;
    }
    let c0 = if start_counter == 0 {
        COUNTER_MODULO - 1
    } else {
        start_counter - 1
    };
    let off = u32::from(COUNTER_OFFSET[r]);
    ((c0 + off) % p) < n
}

/// Transient in-progress state for lazy 32-slot (`T0..T31`) S-DSP TDM
/// catch-up when the S-SMP reads or writes `$00F3` mid-sample. Always idle
/// (`slot == 0`) at sample boundaries, so it does not affect `STATE_SIZE`.
#[derive(Debug, Clone, Copy, Default)]
struct TdmFrame {
    slot: u8,
    counter_events: u32,
    main_l: i32,
    main_r: i32,
    echo_in_l: i32,
    echo_in_r: i32,
    prev_voice_out: i32,
    mixed_l: i32,
    mixed_r: i32,
    fir_out_l: i32,
    fir_out_r: i32,
    echo_ea: usize,
    voice_outputs: [[i16; 2]; VOICE_COUNT],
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
    /// Doubled 8-tap FIR history rings (`fir[i + 8] == fir[i]`) for wrap-free FIR reads.
    pub(crate) fir_l: [i32; 16],
    pub(crate) fir_r: [i32; 16],
    pub(crate) fir_pos: u8,
    pub(crate) voice_mute_mask: u8,
    /// Derived cache of signed FIR coefficients `C0..C7` (`regs[tap * 0x10 + 0x0F] as i8`).
    fir_coeff: [i32; 8],
    /// Derived bitmask of non-zero FIR taps (`bit k == (fir_coeff[k] != 0)`).
    fir_nonzero_mask: u8,
    /// Derived bitmask of currently active voices (`bit v == voices[v].active`).
    active_mask: u8,
    /// In-progress sub-sample TDM slot state (`tdm.slot == 0` between samples).
    tdm: TdmFrame,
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
            every_other_sample: false,
            counter: 0,
            noise: 0x4000,
            echo_pos: 0,
            echo_len: 4,
            fir_l: [0; 16],
            fir_r: [0; 16],
            fir_pos: 0,
            voice_mute_mask: 0,
            fir_coeff: [0; 8],
            fir_nonzero_mask: 0,
            active_mask: 0,
            tdm: TdmFrame::default(),
        }
    }

    /// Rebuilds derived FIR mirrors, FIR coefficient cache, and `active_mask`
    /// after restoring a save-state snapshot.
    pub(crate) fn rebuild_caches(&mut self) {
        let mut fir_mask = 0u8;
        for i in 0..8 {
            self.fir_l[i + 8] = self.fir_l[i];
            self.fir_r[i + 8] = self.fir_r[i];
            let coeff = i32::from(self.regs[i * 0x10 + 0x0F] as i8);
            self.fir_coeff[i] = coeff;
            if coeff != 0 {
                fir_mask |= 1u8 << i;
            }
        }
        self.fir_nonzero_mask = fir_mask;
        let mut mask = 0u8;
        for (v, voice) in self.voices.iter().enumerate() {
            if voice.active {
                mask |= 1u8 << v;
            }
        }
        self.active_mask = mask;
        self.tdm.slot = 0;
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
        self.rebuild_caches();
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
                if (reg & 0x0F) == 0x0F {
                    let tap = usize::from(reg >> 4);
                    let coeff = i32::from(val as i8);
                    self.fir_coeff[tap] = coeff;
                    if coeff != 0 {
                        self.fir_nonzero_mask |= 1u8 << tap;
                    } else {
                        self.fir_nonzero_mask &= !(1u8 << tap);
                    }
                }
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

    #[inline(always)]
    fn counter_poll_mask(events: u32, rate: u8) -> bool {
        ((events >> (rate & 0x1F)) & 1) != 0
    }

    /// Clears the active ARAM echo buffer region `[ESA .. ESA + echo_len)`
    /// and zeroes the 8-tap FIR history ring. Useful for `.spc` players that
    /// prefer silent echo startup on snapshots with stale ARAM data.
    pub fn clear_echo_buffer(&mut self, aram: &mut [u8; 65_536]) {
        let esa = u16::from(self.regs[0x6D]) << 8;
        let len = usize::from(self.echo_len);
        for i in 0..len {
            aram[usize::from(esa.wrapping_add(i as u16))] = 0;
        }
        self.fir_l = [0; 16];
        self.fir_r = [0; 16];
    }

    /// Lazily advances the current 32-cycle S-DSP sample through hardware TDM
    /// micro-slots up to `target_slot` (`1..=32`) before a mid-sample `$00F3`
    /// register read or write.
    ///
    /// Hardware micro-slot schedule:
    /// - `T0`: global `0x7800` counter tick, LFSR noise step, soft-reset check.
    /// - `T3, T7, T11, T15, T19, T23, T27, T28`: voices `0..=7` BRR/Gaussian/envelope
    ///   evaluation, `ENVX`/`OUTX` update, and main/echo accumulation.
    /// - `T26`: echo RAM read, 8-tap FIR filter, and `MVOL`/`EVOL` master mix.
    /// - `T29`: `FLG.5` (`ECEN`) echo writeback, `echo_pos`/`EDL` advance, and
    ///   every-other-sample `KON`/`KOF` polling.
    pub(crate) fn step_tdm_to(&mut self, aram: &mut [u8; 65_536], target_slot: u8) {
        let target = target_slot.min(32);
        if target <= self.tdm.slot {
            return;
        }
        let mut s = self.tdm.slot;
        while s < target {
            match s {
                0 => {
                    self.counter = if self.counter == 0 {
                        COUNTER_MODULO - 1
                    } else {
                        self.counter - 1
                    };
                    let ev = compute_counter_events(self.counter);
                    let flg = self.regs[0x6C];
                    let soft_reset = (flg & 0x80) != 0;
                    if Self::counter_poll_mask(ev, flg) {
                        let feedback = ((self.noise << 14) ^ (self.noise << 13)) & 0x4000;
                        self.noise = feedback | (self.noise >> 1);
                    }
                    if soft_reset {
                        self.kon_pending = 0;
                        self.active_mask = 0;
                        for v in 0..VOICE_COUNT {
                            self.voices[v].active = false;
                            self.voices[v].kon_delay = 0;
                            self.voices[v].env = 0;
                            self.voices[v].env_mode = EnvelopeMode::Release;
                            self.regs[v * 0x10 + 8] = 0;
                            self.regs[v * 0x10 + 9] = 0;
                        }
                    }
                    self.tdm.counter_events = ev;
                    self.tdm.main_l = 0;
                    self.tdm.main_r = 0;
                    self.tdm.echo_in_l = 0;
                    self.tdm.echo_in_r = 0;
                    self.tdm.prev_voice_out = 0;
                    self.tdm.voice_outputs = [[0; 2]; VOICE_COUNT];
                }
                3 | 7 | 11 | 15 | 19 | 23 | 27 | 28 => {
                    let v = match s {
                        3 => 0usize,
                        7 => 1,
                        11 => 2,
                        15 => 3,
                        19 => 4,
                        23 => 5,
                        27 => 6,
                        _ => 7,
                    };
                    self.step_tdm_voice(v, aram);
                }
                29 => {
                    // Echo FIR read + master mix + echo writeback + T29 KON/KOF poll.
                    let flg = self.regs[0x6C];
                    let soft_reset = (flg & 0x80) != 0;
                    let echo_write_disabled = soft_reset || (flg & 0x20) != 0;
                    let esa = u16::from(self.regs[0x6D]) << 8;
                    let ea = usize::from(esa.wrapping_add(self.echo_pos) & !3);
                    self.tdm.echo_ea = ea;
                    let eb = &aram[ea..ea + 4];
                    let ram_l = i32::from(i16::from_le_bytes([eb[0], eb[1]])) >> 1;
                    let ram_r = i32::from(i16::from_le_bytes([eb[2], eb[3]])) >> 1;
                    let fir_pos = usize::from(self.fir_pos & 7);
                    self.fir_l[fir_pos] = ram_l;
                    self.fir_l[fir_pos + 8] = ram_l;
                    self.fir_r[fir_pos] = ram_r;
                    self.fir_r[fir_pos + 8] = ram_r;

                    let mvol_l = i32::from(self.regs[0x0C] as i8);
                    let mvol_r = i32::from(self.regs[0x1C] as i8);
                    let evol_l = i32::from(self.regs[0x2C] as i8);
                    let evol_r = i32::from(self.regs[0x3C] as i8);

                    let (fir_out_l, fir_out_r) = if self.fir_nonzero_mask == 0
                        || (echo_write_disabled && evol_l == 0 && evol_r == 0)
                    {
                        (0, 0)
                    } else {
                        let fl = &self.fir_l[fir_pos + 1..fir_pos + 9];
                        let fr = &self.fir_r[fir_pos + 1..fir_pos + 9];
                        let c = &self.fir_coeff;
                        let mut sum_l = ((fl[0] * c[0]) >> 6) as i16 as i32;
                        sum_l = (sum_l + ((fl[1] * c[1]) >> 6)) as i16 as i32;
                        sum_l = (sum_l + ((fl[2] * c[2]) >> 6)) as i16 as i32;
                        sum_l = (sum_l + ((fl[3] * c[3]) >> 6)) as i16 as i32;
                        sum_l = (sum_l + ((fl[4] * c[4]) >> 6)) as i16 as i32;
                        sum_l = (sum_l + ((fl[5] * c[5]) >> 6)) as i16 as i32;
                        sum_l = (sum_l + ((fl[6] * c[6]) >> 6)) as i16 as i32;
                        let out_l = (sum_l + ((fl[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;

                        let mut sum_r = ((fr[0] * c[0]) >> 6) as i16 as i32;
                        sum_r = (sum_r + ((fr[1] * c[1]) >> 6)) as i16 as i32;
                        sum_r = (sum_r + ((fr[2] * c[2]) >> 6)) as i16 as i32;
                        sum_r = (sum_r + ((fr[3] * c[3]) >> 6)) as i16 as i32;
                        sum_r = (sum_r + ((fr[4] * c[4]) >> 6)) as i16 as i32;
                        sum_r = (sum_r + ((fr[5] * c[5]) >> 6)) as i16 as i32;
                        sum_r = (sum_r + ((fr[6] * c[6]) >> 6)) as i16 as i32;
                        let out_r = (sum_r + ((fr[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;
                        (out_l, out_r)
                    };
                    self.fir_pos = ((fir_pos + 1) & 7) as u8;
                    self.tdm.fir_out_l = fir_out_l;
                    self.tdm.fir_out_r = fir_out_r;
                    self.tdm.mixed_l = (((self.tdm.main_l * mvol_l) >> 7)
                        + ((fir_out_l * evol_l) >> 7))
                        .clamp(-32_768, 32_767);
                    self.tdm.mixed_r = (((self.tdm.main_r * mvol_r) >> 7)
                        + ((fir_out_r * evol_r) >> 7))
                        .clamp(-32_768, 32_767);

                    if !echo_write_disabled {
                        let efb = i32::from(self.regs[0x0D] as i8);
                        let write_l = ((self.tdm.echo_in_l + ((fir_out_l * efb) >> 7))
                            .clamp(-32_768, 32_767) as i16)
                            & !1i16;
                        let write_r = ((self.tdm.echo_in_r + ((fir_out_r * efb) >> 7))
                            .clamp(-32_768, 32_767) as i16)
                            & !1i16;
                        let [l0, l1] = write_l.to_le_bytes();
                        let [r0, r1] = write_r.to_le_bytes();
                        let dst = &mut aram[ea..ea + 4];
                        dst[0] = l0;
                        dst[1] = l1;
                        dst[2] = r0;
                        dst[3] = r1;
                    }

                    self.echo_pos = self.echo_pos.wrapping_add(4);
                    if self.echo_pos >= self.echo_len {
                        self.echo_pos = 0;
                        self.echo_len = ((u16::from(self.regs[0x7D] & 0x0F)) << 11).max(4);
                    }

                    let dir_page = u16::from(self.regs[0x5D]) << 8;
                    let poll_keys = self.every_other_sample;
                    self.every_other_sample = !self.every_other_sample;
                    if poll_keys && !soft_reset {
                        let kof = self.regs[0x5C];
                        let kon = self.kon_pending;
                        self.kon_pending = 0;
                        if (kon | kof) != 0 {
                            for v in 0..VOICE_COUNT {
                                let mask = 1u8 << v;
                                if (kon & mask) != 0 {
                                    let base = v * 0x10;
                                    let srcn = u16::from(self.regs[base + 4]);
                                    let entry = dir_page.wrapping_add(srcn * 4);
                                    let start_addr = read_aram_u16(aram, entry);
                                    let voice = &mut self.voices[v];
                                    voice.active = true;
                                    voice.kon_delay = 5;
                                    voice.brr_addr = start_addr;
                                    voice.brr_offset = 1;
                                    voice.brr_pos = 0;
                                    voice.brr_buf = [0; BRR_RING_LEN * 2];
                                    voice.interp_pos = 0;
                                    voice.prev1 = 0;
                                    voice.prev2 = 0;
                                    voice.env = 0;
                                    voice.env_mode = EnvelopeMode::Attack;
                                    self.active_mask |= mask;
                                    self.regs[0x7C] &= !mask;
                                } else if (kof & mask) != 0 && self.voices[v].active {
                                    self.voices[v].env_mode = EnvelopeMode::Release;
                                }
                            }
                        }
                    }
                }
                _ => {}
            }
            s += 1;
        }
        self.tdm.slot = target;
    }

    fn step_tdm_voice(&mut self, v: usize, aram: &[u8; 65_536]) {
        let mask = 1u8 << v;
        if (self.active_mask & mask) == 0 {
            self.tdm.prev_voice_out = 0;
            return;
        }
        let base = v * 0x10;
        let dir_page = u16::from(self.regs[0x5D]) << 8;
        let pmon = self.regs[0x2D] & !1;
        let non = self.regs[0x3D];
        let eon = self.regs[0x4D];
        let voice_out = Self::step_voice_split(
            &mut self.voices[v],
            &mut self.regs,
            v,
            non,
            pmon,
            dir_page,
            self.tdm.prev_voice_out,
            self.noise,
            self.tdm.counter_events,
            aram,
        );
        if !self.voices[v].active {
            self.active_mask &= !mask;
        }
        self.tdm.prev_voice_out = voice_out;
        if voice_out != 0 && (self.voice_mute_mask & mask) == 0 {
            let vol_l = i32::from(self.regs[base] as i8);
            let vol_r = i32::from(self.regs[base + 1] as i8);
            let ch_l = (voice_out * vol_l) >> 7;
            let ch_r = (voice_out * vol_r) >> 7;
            self.tdm.voice_outputs[v] = [
                ch_l.clamp(-32_768, 32_767) as i16,
                ch_r.clamp(-32_768, 32_767) as i16,
            ];
            self.tdm.main_l = (self.tdm.main_l + ch_l).clamp(-32_768, 32_767);
            self.tdm.main_r = (self.tdm.main_r + ch_r).clamp(-32_768, 32_767);
            if (eon & mask) != 0 {
                self.tdm.echo_in_l = (self.tdm.echo_in_l + ch_l).clamp(-32_768, 32_767);
                self.tdm.echo_in_r = (self.tdm.echo_in_r + ch_r).clamp(-32_768, 32_767);
            }
        }
    }

    /// Finishes an in-progress sub-sample TDM frame (`tdm.slot > 0`) and
    /// resets `tdm.slot = 0`.
    fn finish_tdm_frame(&mut self, aram: &mut [u8; 65_536]) -> ([[i16; 2]; 8], [i16; 2]) {
        self.step_tdm_to(aram, 32);
        self.tdm.slot = 0;
        let flg = self.regs[0x6C];
        let muted = (flg & 0x40) != 0;
        let soft_reset = (flg & 0x80) != 0;
        let mixed = if muted || soft_reset {
            [0, 0]
        } else {
            [self.tdm.mixed_l as i16, self.tdm.mixed_r as i16]
        };
        (self.tdm.voice_outputs, mixed)
    }

    /// Generates one 32 kHz stereo `[left, right]` PCM sample pair while
    /// updating ARAM echo state.
    #[inline]
    pub fn step_sample(&mut self, aram: &mut [u8; 65_536]) -> [i16; 2] {
        if self.tdm.slot != 0 {
            return self.finish_tdm_frame(aram).1;
        }
        self.step_sample_inner::<false>(aram).1
    }

    /// Generates `out.len()` native 32 kHz stereo PCM samples in voice-major
    /// batches (bit-identical to calling [`Dsp::step_sample`] in a loop, while
    /// keeping per-voice state and register loads in registers across chunks).
    pub fn step_samples(&mut self, aram: &mut [u8; 65_536], out: &mut [[i16; 2]]) {
        if out.is_empty() {
            return;
        }
        let mut offset = 0usize;
        if self.tdm.slot != 0 {
            out[0] = self.finish_tdm_frame(aram).1;
            offset = 1;
        }
        while offset < out.len() {
            let flg = self.regs[0x6C];
            let soft_reset = (flg & 0x80) != 0;
            let pmon = self.regs[0x2D] & !1;
            let kof = self.regs[0x5C];
            let remaining = out.len() - offset;

            // Fall back to scalar sample-by-sample only when soft-reset, PMON,
            // pending KON, an active voice not yet in Release targeted by KOF,
            // or a tiny remainder is present.
            let kof_pending = if kof != 0 {
                let mut m = kof & self.active_mask;
                let mut needs_release = false;
                while m != 0 {
                    let v = m.trailing_zeros() as usize;
                    m &= m - 1;
                    if self.voices[v].env_mode != EnvelopeMode::Release {
                        needs_release = true;
                        break;
                    }
                }
                needs_release
            } else {
                false
            };

            if soft_reset || pmon != 0 || self.kon_pending != 0 || kof_pending || remaining < 4 {
                out[offset] = self.step_sample_inner::<false>(aram).1;
                offset += 1;
                continue;
            }

            let n = remaining.min(DSP_BATCH_MAX);
            self.step_samples_voice_major(aram, &mut out[offset..offset + n]);
            offset += n;
        }
    }

    /// Returns whether writing `val` to S-DSP register `addr` is a guaranteed
    /// hardware no-op (leaves every observable S-DSP register, voice, echo, and
    /// key-on state completely unchanged), allowing `Spc700` to skip flushing
    /// deferred DSP batches and 32-slot TDM catch-up on redundant register
    /// refreshes (common in N-SPC/AKAO bulk upload loops).
    #[inline(always)]
    pub(crate) fn is_noop_write(&self, addr: u8, val: u8) -> bool {
        if addr >= 0x80 {
            return true;
        }
        let idx = usize::from(addr);
        if idx == 0x7C {
            // Any write to ENDX clears all voice-end flags.
            return false;
        }
        if idx == 0x4C {
            // Writing 0 to KON when KON is already 0 triggers no key-ons.
            return val == 0 && self.regs[0x4C] == 0;
        }
        // ENVX (x8) and OUTX (x9) are updated by the DSP during deferred samples.
        if (idx & 0x0F) == 0x08 || (idx & 0x0F) == 0x09 {
            return false;
        }
        self.regs[idx] == val
    }

    /// Returns whether an S-SMP write to `addr` could be observed by the S-DSP
    /// during deferred samples (overlaps active echo RAM, any active voice's
    /// DIR table entry, or any active voice's BRR data region).
    #[inline(always)]
    pub(crate) fn aram_write_conflicts(&self, addr: u16) -> bool {
        let flg = self.regs[0x6C];
        if (flg & 0x80) == 0 {
            let esa = u16::from(self.regs[0x6D]) << 8;
            let edl_len = ((u16::from(self.regs[0x7D] & 0x0F)) << 11).max(4);
            if addr.wrapping_sub(esa) < self.echo_len.max(edl_len) {
                return true;
            }
        }
        let dir_page = u16::from(self.regs[0x5D]) << 8;
        // Fast check: only inspect active voices' DIR entries and BRR ranges.
        // Avoid wrapping DIR=$FF00+0x400 into zero-page ($0000..$02FF)!
        let mut m = self.active_mask | self.kon_pending;
        while m != 0 {
            let v = m.trailing_zeros() as usize;
            m &= m - 1;
            let srcn = u16::from(self.regs[v * 0x10 + 4]);
            let entry = dir_page.wrapping_add(srcn * 4);
            if addr.wrapping_sub(entry) < 4 {
                return true;
            }
            if addr.wrapping_sub(self.voices[v].brr_addr) < 0x0400 {
                return true;
            }
        }
        false
    }

    /// Returns whether ANY address in `$0000..=$01FF` (direct page + hardware
    /// stack) overlaps the S-DSP's active echo buffer, DIR entries, or BRR data.
    /// Computed once per deferred CPU chunk so direct-page and stack writes
    /// need only a single branch instead of scanning all active voices.
    #[inline]
    pub(crate) fn low_pages_conflict(&self) -> bool {
        #[inline(always)]
        fn range_hits_low(start: u16, len: u16) -> bool {
            // Range [start, start + len) wraps mod 65536; it intersects
            // [0x0000, 0x0200) iff start < 0x0200 or start + len wraps past 0xFFFF.
            start < 0x0200 || u32::from(start) + u32::from(len) > 0x1_0000
        }

        let flg = self.regs[0x6C];
        if (flg & 0x80) == 0 {
            let esa = u16::from(self.regs[0x6D]) << 8;
            let edl_len = ((u16::from(self.regs[0x7D] & 0x0F)) << 11).max(4);
            if range_hits_low(esa, self.echo_len.max(edl_len)) {
                return true;
            }
        }
        let dir_page = u16::from(self.regs[0x5D]) << 8;
        let mut m = self.active_mask | self.kon_pending;
        while m != 0 {
            let v = m.trailing_zeros() as usize;
            m &= m - 1;
            let srcn = u16::from(self.regs[v * 0x10 + 4]);
            let entry = dir_page.wrapping_add(srcn * 4);
            if range_hits_low(entry, 4) || range_hits_low(self.voices[v].brr_addr, 0x0400) {
                return true;
            }
        }
        false
    }

    /// Voice-major batch synthesizer for `n <= DSP_BATCH_MAX` samples where no
    /// DSP registers change and `soft_reset == false && pmon == 0 && kon_pending == 0`
    /// and no active voice needs a fresh `KOF` transition.
    fn step_samples_voice_major(&mut self, aram: &mut [u8; 65_536], out: &mut [[i16; 2]]) {
        let n = out.len();
        let n_u32 = n as u32;
        debug_assert!(n <= DSP_BATCH_MAX);

        let flg = self.regs[0x6C];
        let muted = (flg & 0x40) != 0;
        let echo_write_disabled = (flg & 0x20) != 0;
        let dir_page = u16::from(self.regs[0x5D]) << 8;
        let non = self.regs[0x3D];
        let eon = if echo_write_disabled {
            0
        } else {
            self.regs[0x4D]
        };
        let mute_mask = self.voice_mute_mask;
        let start_counter = self.counter;
        let noise_rate = flg & 0x1F;

        // Lazily compute per-sample `events[0..n]` ONLY if a voice actually
        // needs per-sample envelope ticking or `noise_rate` fires in this batch.
        let mut events = [0u32; DSP_BATCH_MAX];
        let mut events_ready = false;
        let mut noise_seq = [0i16; DSP_BATCH_MAX];

        if non != 0 || rate_may_fire_in_batch(start_counter, n_u32, noise_rate) {
            let mut counter = start_counter;
            let mut noise = self.noise;
            if non == 0 {
                for slot in &mut events[..n] {
                    counter = if counter == 0 {
                        COUNTER_MODULO - 1
                    } else {
                        counter - 1
                    };
                    let ev = compute_counter_events(counter);
                    *slot = ev;
                    if Self::counter_poll_mask(ev, noise_rate) {
                        let feedback = ((noise << 14) ^ (noise << 13)) & 0x4000;
                        noise = feedback | (noise >> 1);
                    }
                }
            } else {
                for i in 0..n {
                    counter = if counter == 0 {
                        COUNTER_MODULO - 1
                    } else {
                        counter - 1
                    };
                    let ev = compute_counter_events(counter);
                    events[i] = ev;
                    if Self::counter_poll_mask(ev, noise_rate) {
                        let feedback = ((noise << 14) ^ (noise << 13)) & 0x4000;
                        noise = feedback | (noise >> 1);
                    }
                    noise_seq[i] = (noise as i16) << 1;
                }
            }
            self.counter = counter;
            self.noise = noise;
            events_ready = true;
        } else {
            // Fast O(1) counter advance with zero per-sample counter work.
            self.counter = if start_counter >= n_u32 {
                start_counter - n_u32
            } else {
                COUNTER_MODULO + start_counter - n_u32
            };
        }
        if (n & 1) != 0 {
            self.every_other_sample = !self.every_other_sample;
        }

        let mut main_l = [0i32; DSP_BATCH_MAX];
        let mut main_r = [0i32; DSP_BATCH_MAX];
        let mut echo_in_l = [0i32; DSP_BATCH_MAX];
        let mut echo_in_r = [0i32; DSP_BATCH_MAX];
        let mut has_main = false;
        let mut has_echo = false;

        let mut active = self.active_mask;
        let mut m = active;
        while m != 0 {
            let v = m.trailing_zeros() as usize;
            m &= m - 1;
            let mask = 1u8 << v;
            let base = v * 0x10;

            let vol_l = i32::from(self.regs[base] as i8);
            let vol_r = i32::from(self.regs[base + 1] as i8);
            let pitch = u32::from(u16::from_le_bytes([
                self.regs[base + 2],
                self.regs[base + 3] & 0x3F,
            ]));
            let srcn = self.regs[base + 4];
            let adsr1 = self.regs[base + 5];
            let adsr2 = self.regs[base + 6];
            let gain = self.regs[base + 7];
            let use_noise = (non & mask) != 0;
            let use_echo = (eon & mask) != 0;
            let unmuted = (mute_mask & mask) == 0;

            let mut voice = self.voices[v];
            let mut endx_reg = self.regs[0x7C];
            let mut last_envx = self.regs[base + 8];
            let mut last_outx = self.regs[base + 9];

            if voice.kon_delay == 0 && !use_noise && voice.active {
                // O(1) constant-envelope check using `rate_may_fire_in_batch`.
                let const_env: Option<i32> = if voice.env_mode == EnvelopeMode::Release {
                    if voice.env == 0 { Some(0) } else { None }
                } else if (adsr1 & 0x80) == 0 {
                    if (gain & 0x80) == 0 {
                        Some(i32::from(gain & 0x7F) << 4)
                    } else if !rate_may_fire_in_batch(start_counter, n_u32, gain & 0x1F) {
                        Some(voice.env)
                    } else {
                        None
                    }
                } else {
                    match voice.env_mode {
                        EnvelopeMode::Attack => {
                            let rate = (adsr1 & 0x0F) * 2 + 1;
                            if !rate_may_fire_in_batch(start_counter, n_u32, rate) {
                                Some(voice.env)
                            } else {
                                None
                            }
                        }
                        EnvelopeMode::Decay => {
                            let sl = i32::from((adsr2 >> 5) & 0x07);
                            let rate = ((adsr1 >> 4) & 0x07) * 2 + 16;
                            if (voice.env >> 8) > sl
                                && !rate_may_fire_in_batch(start_counter, n_u32, rate)
                            {
                                Some(voice.env)
                            } else {
                                None
                            }
                        }
                        EnvelopeMode::Sustain => {
                            let sr = adsr2 & 0x1F;
                            if !rate_may_fire_in_batch(start_counter, n_u32, sr) {
                                Some(voice.env)
                            } else {
                                None
                            }
                        }
                        EnvelopeMode::Release => unreachable!(),
                    }
                };

                if let Some(env) = const_env {
                    voice.env = env;
                    if env == 0 {
                        // Silent constant-envelope voice: advance pitch/BRR only for ENDX.
                        let mut interp_pos = u32::from(voice.interp_pos);
                        for _ in 0..n {
                            interp_pos += pitch;
                            if interp_pos >= 0x4000 {
                                let mut groups = interp_pos >> 14;
                                interp_pos &= 0x3FFF;
                                while groups > 0 && voice.active {
                                    Self::decode_brr_group(
                                        &mut voice,
                                        aram,
                                        dir_page,
                                        srcn,
                                        &mut endx_reg,
                                        mask,
                                    );
                                    groups -= 1;
                                }
                                if !voice.active {
                                    break;
                                }
                            }
                        }
                        voice.interp_pos = interp_pos as u16;
                        last_envx = 0;
                        last_outx = 0;
                    } else if !unmuted {
                        // Host-muted constant-envelope voice: advance BRR and compute final OUTX.
                        let mut final_out = 0i32;
                        let mut interp_pos = u32::from(voice.interp_pos);
                        for i in 0..n {
                            if i + 1 == n {
                                let sample_val = gaussian_interpolate(
                                    &voice.brr_buf,
                                    usize::from(voice.brr_pos),
                                    interp_pos as u16,
                                );
                                final_out = ((sample_val * env) >> 11) & !1;
                            }
                            interp_pos += pitch;
                            if interp_pos >= 0x4000 {
                                let mut groups = interp_pos >> 14;
                                interp_pos &= 0x3FFF;
                                while groups > 0 && voice.active {
                                    Self::decode_brr_group(
                                        &mut voice,
                                        aram,
                                        dir_page,
                                        srcn,
                                        &mut endx_reg,
                                        mask,
                                    );
                                    groups -= 1;
                                }
                                if !voice.active {
                                    last_envx = 0;
                                    last_outx = 0;
                                    break;
                                }
                            }
                        }
                        voice.interp_pos = interp_pos as u16;
                        if voice.active {
                            last_envx = (env >> 4) as u8;
                            last_outx = (final_out >> 8) as u8;
                        }
                    } else if !use_echo {
                        // Branch-free constant-envelope dry voice loop.
                        let mut final_out = 0i32;
                        let mut interp_pos = u32::from(voice.interp_pos);
                        let mut brr_pos = usize::from(voice.brr_pos) & 0x0F;
                        if !has_main {
                            for i in 0..n {
                                let sample_val = gaussian_interpolate(
                                    &voice.brr_buf,
                                    brr_pos,
                                    interp_pos as u16,
                                );
                                let voice_out = ((sample_val * env) >> 11) & !1;
                                final_out = voice_out;
                                main_l[i] = (voice_out * vol_l) >> 7;
                                main_r[i] = (voice_out * vol_r) >> 7;

                                interp_pos += pitch;
                                if interp_pos >= 0x4000 {
                                    let mut groups = interp_pos >> 14;
                                    interp_pos &= 0x3FFF;
                                    while groups > 0 && voice.active {
                                        Self::decode_brr_group(
                                            &mut voice,
                                            aram,
                                            dir_page,
                                            srcn,
                                            &mut endx_reg,
                                            mask,
                                        );
                                        groups -= 1;
                                    }
                                    brr_pos = usize::from(voice.brr_pos) & 0x0F;
                                    if !voice.active {
                                        last_envx = 0;
                                        last_outx = 0;
                                        break;
                                    }
                                }
                            }
                            has_main = true;
                        } else {
                            for i in 0..n {
                                let sample_val = gaussian_interpolate(
                                    &voice.brr_buf,
                                    brr_pos,
                                    interp_pos as u16,
                                );
                                let voice_out = ((sample_val * env) >> 11) & !1;
                                final_out = voice_out;
                                let ch_l = (voice_out * vol_l) >> 7;
                                let ch_r = (voice_out * vol_r) >> 7;
                                main_l[i] = (main_l[i] + ch_l).clamp(-32_768, 32_767);
                                main_r[i] = (main_r[i] + ch_r).clamp(-32_768, 32_767);

                                interp_pos += pitch;
                                if interp_pos >= 0x4000 {
                                    let mut groups = interp_pos >> 14;
                                    interp_pos &= 0x3FFF;
                                    while groups > 0 && voice.active {
                                        Self::decode_brr_group(
                                            &mut voice,
                                            aram,
                                            dir_page,
                                            srcn,
                                            &mut endx_reg,
                                            mask,
                                        );
                                        groups -= 1;
                                    }
                                    brr_pos = usize::from(voice.brr_pos) & 0x0F;
                                    if !voice.active {
                                        last_envx = 0;
                                        last_outx = 0;
                                        break;
                                    }
                                }
                            }
                        }
                        voice.interp_pos = interp_pos as u16;
                        if voice.active {
                            last_envx = (env >> 4) as u8;
                            last_outx = (final_out >> 8) as u8;
                        }
                    } else {
                        // Branch-free constant-envelope dry + echo voice loop.
                        let mut final_out = 0i32;
                        let mut interp_pos = u32::from(voice.interp_pos);
                        let mut brr_pos = usize::from(voice.brr_pos) & 0x0F;
                        if !has_main && !has_echo {
                            for i in 0..n {
                                let sample_val = gaussian_interpolate(
                                    &voice.brr_buf,
                                    brr_pos,
                                    interp_pos as u16,
                                );
                                let voice_out = ((sample_val * env) >> 11) & !1;
                                final_out = voice_out;
                                let ch_l = (voice_out * vol_l) >> 7;
                                let ch_r = (voice_out * vol_r) >> 7;
                                main_l[i] = ch_l;
                                main_r[i] = ch_r;
                                echo_in_l[i] = ch_l;
                                echo_in_r[i] = ch_r;

                                interp_pos += pitch;
                                if interp_pos >= 0x4000 {
                                    let mut groups = interp_pos >> 14;
                                    interp_pos &= 0x3FFF;
                                    while groups > 0 && voice.active {
                                        Self::decode_brr_group(
                                            &mut voice,
                                            aram,
                                            dir_page,
                                            srcn,
                                            &mut endx_reg,
                                            mask,
                                        );
                                        groups -= 1;
                                    }
                                    brr_pos = usize::from(voice.brr_pos) & 0x0F;
                                    if !voice.active {
                                        last_envx = 0;
                                        last_outx = 0;
                                        break;
                                    }
                                }
                            }
                            has_main = true;
                            has_echo = true;
                        } else {
                            for i in 0..n {
                                let sample_val = gaussian_interpolate(
                                    &voice.brr_buf,
                                    brr_pos,
                                    interp_pos as u16,
                                );
                                let voice_out = ((sample_val * env) >> 11) & !1;
                                final_out = voice_out;
                                let ch_l = (voice_out * vol_l) >> 7;
                                let ch_r = (voice_out * vol_r) >> 7;
                                main_l[i] = (main_l[i] + ch_l).clamp(-32_768, 32_767);
                                main_r[i] = (main_r[i] + ch_r).clamp(-32_768, 32_767);
                                echo_in_l[i] = (echo_in_l[i] + ch_l).clamp(-32_768, 32_767);
                                echo_in_r[i] = (echo_in_r[i] + ch_r).clamp(-32_768, 32_767);

                                interp_pos += pitch;
                                if interp_pos >= 0x4000 {
                                    let mut groups = interp_pos >> 14;
                                    interp_pos &= 0x3FFF;
                                    while groups > 0 && voice.active {
                                        Self::decode_brr_group(
                                            &mut voice,
                                            aram,
                                            dir_page,
                                            srcn,
                                            &mut endx_reg,
                                            mask,
                                        );
                                        groups -= 1;
                                    }
                                    brr_pos = usize::from(voice.brr_pos) & 0x0F;
                                    if !voice.active {
                                        last_envx = 0;
                                        last_outx = 0;
                                        break;
                                    }
                                }
                            }
                            has_main = true;
                            has_echo = true;
                        }
                        voice.interp_pos = interp_pos as u16;
                        if voice.active {
                            last_envx = (env >> 4) as u8;
                            last_outx = (final_out >> 8) as u8;
                        }
                    }
                } else {
                    if !events_ready {
                        let mut c = start_counter;
                        for slot in &mut events[..n] {
                            c = if c == 0 { COUNTER_MODULO - 1 } else { c - 1 };
                            *slot = compute_counter_events(c);
                        }
                        events_ready = true;
                    }
                    has_main = true;
                    if use_echo {
                        has_echo = true;
                    }
                    for i in 0..n {
                        Self::advance_voice_envelope(&mut voice, adsr1, adsr2, gain, events[i]);
                        let env = voice.env;
                        let voice_out = if env == 0 {
                            0
                        } else {
                            let sample_val = gaussian_interpolate(
                                &voice.brr_buf,
                                usize::from(voice.brr_pos),
                                voice.interp_pos,
                            );
                            ((sample_val * env) >> 11) & !1
                        };
                        last_envx = (env >> 4) as u8;
                        last_outx = (voice_out >> 8) as u8;

                        let next_pos = u32::from(voice.interp_pos) + pitch;
                        voice.interp_pos = (next_pos & 0x3FFF) as u16;
                        if next_pos >= 0x4000 {
                            let mut groups = next_pos >> 14;
                            while groups > 0 && voice.active {
                                Self::decode_brr_group(
                                    &mut voice,
                                    aram,
                                    dir_page,
                                    srcn,
                                    &mut endx_reg,
                                    mask,
                                );
                                groups -= 1;
                            }
                            if !voice.active {
                                last_envx = 0;
                                last_outx = 0;
                                if voice_out != 0 && unmuted {
                                    let ch_l = (voice_out * vol_l) >> 7;
                                    let ch_r = (voice_out * vol_r) >> 7;
                                    main_l[i] = (main_l[i] + ch_l).clamp(-32_768, 32_767);
                                    main_r[i] = (main_r[i] + ch_r).clamp(-32_768, 32_767);
                                    if use_echo {
                                        echo_in_l[i] = (echo_in_l[i] + ch_l).clamp(-32_768, 32_767);
                                        echo_in_r[i] = (echo_in_r[i] + ch_r).clamp(-32_768, 32_767);
                                    }
                                }
                                break;
                            }
                        }

                        if voice_out != 0 && unmuted {
                            let ch_l = (voice_out * vol_l) >> 7;
                            let ch_r = (voice_out * vol_r) >> 7;
                            main_l[i] = (main_l[i] + ch_l).clamp(-32_768, 32_767);
                            main_r[i] = (main_r[i] + ch_r).clamp(-32_768, 32_767);
                            if use_echo {
                                echo_in_l[i] = (echo_in_l[i] + ch_l).clamp(-32_768, 32_767);
                                echo_in_r[i] = (echo_in_r[i] + ch_r).clamp(-32_768, 32_767);
                            }
                        }
                    }
                }
            } else {
                if !events_ready {
                    let mut c = start_counter;
                    for slot in &mut events[..n] {
                        c = if c == 0 { COUNTER_MODULO - 1 } else { c - 1 };
                        *slot = compute_counter_events(c);
                    }
                    events_ready = true;
                }
                has_main = true;
                if use_echo {
                    has_echo = true;
                }
                for i in 0..n {
                    if !voice.active {
                        last_envx = 0;
                        last_outx = 0;
                        break;
                    }
                    let delay = voice.kon_delay;
                    if delay > 0 {
                        voice.kon_delay = delay - 1;
                        if delay >= 3 {
                            let header = aram[usize::from(voice.brr_addr)];
                            Self::decode_brr_group(
                                &mut voice,
                                aram,
                                dir_page,
                                srcn,
                                &mut endx_reg,
                                mask,
                            );
                            if delay == 3 && (header & 0x03) == 0x01 {
                                endx_reg |= mask;
                                voice.env = 0;
                                voice.env_mode = EnvelopeMode::Release;
                                voice.active = false;
                            }
                        }
                        voice.env = 0;
                        last_envx = 0;
                        last_outx = 0;
                        continue;
                    }

                    Self::advance_voice_envelope(&mut voice, adsr1, adsr2, gain, events[i]);
                    let env = voice.env;
                    let voice_out = if env == 0 {
                        0
                    } else {
                        let sample_val = if use_noise {
                            i32::from(noise_seq[i])
                        } else {
                            gaussian_interpolate(
                                &voice.brr_buf,
                                usize::from(voice.brr_pos),
                                voice.interp_pos,
                            )
                        };
                        ((sample_val * env) >> 11) & !1
                    };
                    last_envx = (env >> 4) as u8;
                    last_outx = (voice_out >> 8) as u8;

                    let next_pos = u32::from(voice.interp_pos) + pitch;
                    voice.interp_pos = (next_pos & 0x3FFF) as u16;
                    if next_pos >= 0x4000 {
                        let mut groups = next_pos >> 14;
                        while groups > 0 && voice.active {
                            Self::decode_brr_group(
                                &mut voice,
                                aram,
                                dir_page,
                                srcn,
                                &mut endx_reg,
                                mask,
                            );
                            groups -= 1;
                        }
                        if !voice.active {
                            last_envx = 0;
                            last_outx = 0;
                        }
                    }

                    if voice_out != 0 && unmuted {
                        let ch_l = (voice_out * vol_l) >> 7;
                        let ch_r = (voice_out * vol_r) >> 7;
                        main_l[i] = (main_l[i] + ch_l).clamp(-32_768, 32_767);
                        main_r[i] = (main_r[i] + ch_r).clamp(-32_768, 32_767);
                        if use_echo {
                            echo_in_l[i] = (echo_in_l[i] + ch_l).clamp(-32_768, 32_767);
                            echo_in_r[i] = (echo_in_r[i] + ch_r).clamp(-32_768, 32_767);
                        }
                    }
                }
            }

            self.voices[v] = voice;
            self.regs[0x7C] = endx_reg;
            self.regs[base + 8] = last_envx;
            self.regs[base + 9] = last_outx;
            if !voice.active {
                active &= !mask;
            }
        }
        self.active_mask = active;
        let _ = (has_main, has_echo);

        // Echo FIR + ARAM ring + master output mix across the chunk (hoisted fast paths).
        let esa = u16::from(self.regs[0x6D]) << 8;
        let mvol_l = i32::from(self.regs[0x0C] as i8);
        let mvol_r = i32::from(self.regs[0x1C] as i8);
        let evol_l = i32::from(self.regs[0x2C] as i8);
        let evol_r = i32::from(self.regs[0x3C] as i8);
        let efb = i32::from(self.regs[0x0D] as i8);
        let edl_len = ((u16::from(self.regs[0x7D] & 0x0F)) << 11).max(4);
        let fir_mask = self.fir_nonzero_mask;
        let skip_fir = fir_mask == 0 || (echo_write_disabled && evol_l == 0 && evol_r == 0);
        let c = self.fir_coeff;
        let mut fir_l = self.fir_l;
        let mut fir_r = self.fir_r;
        let mut fir_pos = usize::from(self.fir_pos & 7);
        let mut echo_pos = self.echo_pos;
        let mut echo_len = self.echo_len;

        if !muted && !echo_write_disabled && fir_mask == 0x01 {
            // Specialized branch-free single-tap C0 echo path (used by SM, CT Frog, SO, etc.).
            let c0 = c[0];
            for i in 0..n {
                let ea = usize::from(esa.wrapping_add(echo_pos) & !3);
                let eb = &aram[ea..ea + 4];
                let ram_l = i32::from(i16::from_le_bytes([eb[0], eb[1]])) >> 1;
                let ram_r = i32::from(i16::from_le_bytes([eb[2], eb[3]])) >> 1;
                fir_l[fir_pos] = ram_l;
                fir_l[fir_pos + 8] = ram_l;
                fir_r[fir_pos] = ram_r;
                fir_r[fir_pos + 8] = ram_r;

                let fir_out_l = (((fir_l[fir_pos + 1] * c0) >> 6) as i16 as i32) & !1;
                let fir_out_r = (((fir_r[fir_pos + 1] * c0) >> 6) as i16 as i32) & !1;
                fir_pos = (fir_pos + 1) & 7;

                let write_l = ((echo_in_l[i] + ((fir_out_l * efb) >> 7)).clamp(-32_768, 32_767)
                    as i16)
                    & !1i16;
                let write_r = ((echo_in_r[i] + ((fir_out_r * efb) >> 7)).clamp(-32_768, 32_767)
                    as i16)
                    & !1i16;
                let [l0, l1] = write_l.to_le_bytes();
                let [r0, r1] = write_r.to_le_bytes();
                let dst = &mut aram[ea..ea + 4];
                dst[0] = l0;
                dst[1] = l1;
                dst[2] = r0;
                dst[3] = r1;

                echo_pos = echo_pos.wrapping_add(4);
                if echo_pos >= echo_len {
                    echo_pos = 0;
                    echo_len = edl_len;
                }

                let ml = (((main_l[i] * mvol_l) >> 7) + ((fir_out_l * evol_l) >> 7))
                    .clamp(-32_768, 32_767) as i16;
                let mr = (((main_r[i] * mvol_r) >> 7) + ((fir_out_r * evol_r) >> 7))
                    .clamp(-32_768, 32_767) as i16;
                out[i] = [ml, mr];
            }
        } else if !muted && !echo_write_disabled && !skip_fir {
            // Specialized branch-free full 8-tap FIR echo path.
            for i in 0..n {
                let ea = usize::from(esa.wrapping_add(echo_pos) & !3);
                let eb = &aram[ea..ea + 4];
                let ram_l = i32::from(i16::from_le_bytes([eb[0], eb[1]])) >> 1;
                let ram_r = i32::from(i16::from_le_bytes([eb[2], eb[3]])) >> 1;
                fir_l[fir_pos] = ram_l;
                fir_l[fir_pos + 8] = ram_l;
                fir_r[fir_pos] = ram_r;
                fir_r[fir_pos + 8] = ram_r;

                let fl = &fir_l[fir_pos + 1..fir_pos + 9];
                let fr = &fir_r[fir_pos + 1..fir_pos + 9];
                let mut sum_l = ((fl[0] * c[0]) >> 6) as i16 as i32;
                sum_l = (sum_l + ((fl[1] * c[1]) >> 6)) as i16 as i32;
                sum_l = (sum_l + ((fl[2] * c[2]) >> 6)) as i16 as i32;
                sum_l = (sum_l + ((fl[3] * c[3]) >> 6)) as i16 as i32;
                sum_l = (sum_l + ((fl[4] * c[4]) >> 6)) as i16 as i32;
                sum_l = (sum_l + ((fl[5] * c[5]) >> 6)) as i16 as i32;
                sum_l = (sum_l + ((fl[6] * c[6]) >> 6)) as i16 as i32;
                let fir_out_l = (sum_l + ((fl[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;

                let mut sum_r = ((fr[0] * c[0]) >> 6) as i16 as i32;
                sum_r = (sum_r + ((fr[1] * c[1]) >> 6)) as i16 as i32;
                sum_r = (sum_r + ((fr[2] * c[2]) >> 6)) as i16 as i32;
                sum_r = (sum_r + ((fr[3] * c[3]) >> 6)) as i16 as i32;
                sum_r = (sum_r + ((fr[4] * c[4]) >> 6)) as i16 as i32;
                sum_r = (sum_r + ((fr[5] * c[5]) >> 6)) as i16 as i32;
                sum_r = (sum_r + ((fr[6] * c[6]) >> 6)) as i16 as i32;
                let fir_out_r = (sum_r + ((fr[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;
                fir_pos = (fir_pos + 1) & 7;

                let write_l = ((echo_in_l[i] + ((fir_out_l * efb) >> 7)).clamp(-32_768, 32_767)
                    as i16)
                    & !1i16;
                let write_r = ((echo_in_r[i] + ((fir_out_r * efb) >> 7)).clamp(-32_768, 32_767)
                    as i16)
                    & !1i16;
                let [l0, l1] = write_l.to_le_bytes();
                let [r0, r1] = write_r.to_le_bytes();
                let dst = &mut aram[ea..ea + 4];
                dst[0] = l0;
                dst[1] = l1;
                dst[2] = r0;
                dst[3] = r1;

                echo_pos = echo_pos.wrapping_add(4);
                if echo_pos >= echo_len {
                    echo_pos = 0;
                    echo_len = edl_len;
                }

                let ml = (((main_l[i] * mvol_l) >> 7) + ((fir_out_l * evol_l) >> 7))
                    .clamp(-32_768, 32_767) as i16;
                let mr = (((main_r[i] * mvol_r) >> 7) + ((fir_out_r * evol_r) >> 7))
                    .clamp(-32_768, 32_767) as i16;
                out[i] = [ml, mr];
            }
        } else {
            for i in 0..n {
                let ea = usize::from(esa.wrapping_add(echo_pos) & !3);
                let eb = &aram[ea..ea + 4];
                let ram_l = i32::from(i16::from_le_bytes([eb[0], eb[1]])) >> 1;
                let ram_r = i32::from(i16::from_le_bytes([eb[2], eb[3]])) >> 1;
                fir_l[fir_pos] = ram_l;
                fir_l[fir_pos + 8] = ram_l;
                fir_r[fir_pos] = ram_r;
                fir_r[fir_pos + 8] = ram_r;

                let (fir_out_l, fir_out_r) = if skip_fir {
                    (0, 0)
                } else if fir_mask == 0x01 {
                    let out_l = (((fir_l[fir_pos + 1] * c[0]) >> 6) as i16 as i32) & !1;
                    let out_r = (((fir_r[fir_pos + 1] * c[0]) >> 6) as i16 as i32) & !1;
                    (out_l, out_r)
                } else if fir_mask == 0x80 {
                    let out_l = ((fir_l[fir_pos + 8] * c[7]) >> 6).clamp(-32_768, 32_767) & !1;
                    let out_r = ((fir_r[fir_pos + 8] * c[7]) >> 6).clamp(-32_768, 32_767) & !1;
                    (out_l, out_r)
                } else {
                    let fl = &fir_l[fir_pos + 1..fir_pos + 9];
                    let fr = &fir_r[fir_pos + 1..fir_pos + 9];
                    let mut sum_l = ((fl[0] * c[0]) >> 6) as i16 as i32;
                    sum_l = (sum_l + ((fl[1] * c[1]) >> 6)) as i16 as i32;
                    sum_l = (sum_l + ((fl[2] * c[2]) >> 6)) as i16 as i32;
                    sum_l = (sum_l + ((fl[3] * c[3]) >> 6)) as i16 as i32;
                    sum_l = (sum_l + ((fl[4] * c[4]) >> 6)) as i16 as i32;
                    sum_l = (sum_l + ((fl[5] * c[5]) >> 6)) as i16 as i32;
                    sum_l = (sum_l + ((fl[6] * c[6]) >> 6)) as i16 as i32;
                    let out_l = (sum_l + ((fl[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;

                    let mut sum_r = ((fr[0] * c[0]) >> 6) as i16 as i32;
                    sum_r = (sum_r + ((fr[1] * c[1]) >> 6)) as i16 as i32;
                    sum_r = (sum_r + ((fr[2] * c[2]) >> 6)) as i16 as i32;
                    sum_r = (sum_r + ((fr[3] * c[3]) >> 6)) as i16 as i32;
                    sum_r = (sum_r + ((fr[4] * c[4]) >> 6)) as i16 as i32;
                    sum_r = (sum_r + ((fr[5] * c[5]) >> 6)) as i16 as i32;
                    sum_r = (sum_r + ((fr[6] * c[6]) >> 6)) as i16 as i32;
                    let out_r = (sum_r + ((fr[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;
                    (out_l, out_r)
                };
                fir_pos = (fir_pos + 1) & 7;

                if !echo_write_disabled {
                    let write_l = ((echo_in_l[i] + ((fir_out_l * efb) >> 7)).clamp(-32_768, 32_767)
                        as i16)
                        & !1i16;
                    let write_r = ((echo_in_r[i] + ((fir_out_r * efb) >> 7)).clamp(-32_768, 32_767)
                        as i16)
                        & !1i16;
                    let [l0, l1] = write_l.to_le_bytes();
                    let [r0, r1] = write_r.to_le_bytes();
                    let dst = &mut aram[ea..ea + 4];
                    dst[0] = l0;
                    dst[1] = l1;
                    dst[2] = r0;
                    dst[3] = r1;
                }

                echo_pos = echo_pos.wrapping_add(4);
                if echo_pos >= echo_len {
                    echo_pos = 0;
                    echo_len = edl_len;
                }

                out[i] = if muted {
                    [0, 0]
                } else {
                    let ml = (((main_l[i] * mvol_l) >> 7) + ((fir_out_l * evol_l) >> 7))
                        .clamp(-32_768, 32_767) as i16;
                    let mr = (((main_r[i] * mvol_r) >> 7) + ((fir_out_r * evol_r) >> 7))
                        .clamp(-32_768, 32_767) as i16;
                    [ml, mr]
                };
            }
        }

        self.fir_l = fir_l;
        self.fir_r = fir_r;
        self.fir_pos = fir_pos as u8;
        self.echo_pos = echo_pos;
        self.echo_len = echo_len;
    }

    /// Generates one 32 kHz sample and returns `(per_voice_stereo, mixed_stereo)`
    /// where `per_voice_stereo[v]` is voice `v`'s dry stereo contribution
    /// before master volume and echo mixing.
    pub fn step_sample_voices(&mut self, aram: &mut [u8; 65_536]) -> ([[i16; 2]; 8], [i16; 2]) {
        if self.tdm.slot != 0 {
            return self.finish_tdm_frame(aram);
        }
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
        let counter_events = compute_counter_events(self.counter);

        let flg = self.regs[0x6C];
        let soft_reset = (flg & 0x80) != 0;
        let muted = (flg & 0x40) != 0;
        let echo_write_disabled = soft_reset || (flg & 0x20) != 0;

        if Self::counter_poll_mask(counter_events, flg) {
            let feedback = ((self.noise << 14) ^ (self.noise << 13)) & 0x4000;
            self.noise = feedback | (self.noise >> 1);
        }

        if soft_reset {
            self.kon_pending = 0;
            self.active_mask = 0;
            for v in 0..VOICE_COUNT {
                self.voices[v].active = false;
                self.voices[v].kon_delay = 0;
                self.voices[v].env = 0;
                self.voices[v].env_mode = EnvelopeMode::Release;
                self.regs[v * 0x10 + 8] = 0;
                self.regs[v * 0x10 + 9] = 0;
            }
        }

        let dir_page = u16::from(self.regs[0x5D]) << 8;
        let pmon = self.regs[0x2D] & !1;
        let non = self.regs[0x3D];
        let eon = self.regs[0x4D];
        let mute_mask = self.voice_mute_mask;

        let mut main_l = 0i32;
        let mut main_r = 0i32;
        let mut echo_in_l = 0i32;
        let mut echo_in_r = 0i32;
        let mut voice_outputs = [[0i16; 2]; VOICE_COUNT];

        let mut active = self.active_mask;
        if active != 0 {
            if pmon == 0 {
                // Fast bit-iteration over only the active voices when PMON is off.
                let mut m = active;
                while m != 0 {
                    let v = m.trailing_zeros() as usize;
                    m &= m - 1;
                    let mask = 1u8 << v;
                    let base = v * 0x10;
                    let voice_out = Self::step_voice_split(
                        &mut self.voices[v],
                        &mut self.regs,
                        v,
                        non,
                        0,
                        dir_page,
                        0,
                        self.noise,
                        counter_events,
                        aram,
                    );
                    if !self.voices[v].active {
                        active &= !mask;
                    }
                    if voice_out != 0 && (mute_mask & mask) == 0 {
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
            } else {
                let mut prev_voice_out = 0i32;
                for v in 0..VOICE_COUNT {
                    let mask = 1u8 << v;
                    if (active & mask) == 0 {
                        prev_voice_out = 0;
                        continue;
                    }
                    let base = v * 0x10;
                    let voice_out = Self::step_voice_split(
                        &mut self.voices[v],
                        &mut self.regs,
                        v,
                        non,
                        pmon,
                        dir_page,
                        prev_voice_out,
                        self.noise,
                        counter_events,
                        aram,
                    );
                    if !self.voices[v].active {
                        active &= !mask;
                    }
                    prev_voice_out = voice_out;
                    if voice_out != 0 && (mute_mask & mask) == 0 {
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
            }
            self.active_mask = active;
        }

        // Echo buffer read and unrolled 8-tap FIR filter.
        // Hardware wraps 16-bit signed across taps 0..=6 and clamps only on tap 7.
        // `echo_addr` is always 4-byte aligned (`ESA << 8` + multiple of 4), so `ea..ea+4` never wraps.
        let esa = u16::from(self.regs[0x6D]) << 8;
        let ea = usize::from(esa.wrapping_add(self.echo_pos) & !3);
        let eb = &aram[ea..ea + 4];
        let ram_l = i32::from(i16::from_le_bytes([eb[0], eb[1]])) >> 1;
        let ram_r = i32::from(i16::from_le_bytes([eb[2], eb[3]])) >> 1;
        let fir_pos = usize::from(self.fir_pos & 7);
        self.fir_l[fir_pos] = ram_l;
        self.fir_l[fir_pos + 8] = ram_l;
        self.fir_r[fir_pos] = ram_r;
        self.fir_r[fir_pos + 8] = ram_r;

        let mvol_l = i32::from(self.regs[0x0C] as i8);
        let mvol_r = i32::from(self.regs[0x1C] as i8);
        let evol_l = i32::from(self.regs[0x2C] as i8);
        let evol_r = i32::from(self.regs[0x3C] as i8);

        let (fir_out_l, fir_out_r) = if echo_write_disabled && evol_l == 0 && evol_r == 0 {
            (0, 0)
        } else {
            let fl = &self.fir_l[fir_pos + 1..fir_pos + 9];
            let fr = &self.fir_r[fir_pos + 1..fir_pos + 9];
            let c = &self.fir_coeff;
            let mut sum_l = ((fl[0] * c[0]) >> 6) as i16 as i32;
            sum_l = (sum_l + ((fl[1] * c[1]) >> 6)) as i16 as i32;
            sum_l = (sum_l + ((fl[2] * c[2]) >> 6)) as i16 as i32;
            sum_l = (sum_l + ((fl[3] * c[3]) >> 6)) as i16 as i32;
            sum_l = (sum_l + ((fl[4] * c[4]) >> 6)) as i16 as i32;
            sum_l = (sum_l + ((fl[5] * c[5]) >> 6)) as i16 as i32;
            sum_l = (sum_l + ((fl[6] * c[6]) >> 6)) as i16 as i32;
            let out_l = (sum_l + ((fl[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;

            let mut sum_r = ((fr[0] * c[0]) >> 6) as i16 as i32;
            sum_r = (sum_r + ((fr[1] * c[1]) >> 6)) as i16 as i32;
            sum_r = (sum_r + ((fr[2] * c[2]) >> 6)) as i16 as i32;
            sum_r = (sum_r + ((fr[3] * c[3]) >> 6)) as i16 as i32;
            sum_r = (sum_r + ((fr[4] * c[4]) >> 6)) as i16 as i32;
            sum_r = (sum_r + ((fr[5] * c[5]) >> 6)) as i16 as i32;
            sum_r = (sum_r + ((fr[6] * c[6]) >> 6)) as i16 as i32;
            let out_r = (sum_r + ((fr[7] * c[7]) >> 6)).clamp(-32_768, 32_767) & !1;
            (out_l, out_r)
        };
        self.fir_pos = ((fir_pos + 1) & 7) as u8;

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
            let [l0, l1] = write_l.to_le_bytes();
            let [r0, r1] = write_r.to_le_bytes();
            let dst = &mut aram[ea..ea + 4];
            dst[0] = l0;
            dst[1] = l1;
            dst[2] = r0;
            dst[3] = r1;
        }

        self.echo_pos = self.echo_pos.wrapping_add(4);
        if self.echo_pos >= self.echo_len {
            self.echo_pos = 0;
            self.echo_len = ((u16::from(self.regs[0x7D] & 0x0F)) << 11).max(4);
        }

        // Hardware T29: poll KON and KOF at the end of every second sample
        // (after voices 0..7 have run for the current sample).
        let poll_keys = self.every_other_sample;
        self.every_other_sample = !self.every_other_sample;
        if poll_keys && !soft_reset {
            let kof = self.regs[0x5C];
            let kon = self.kon_pending;
            self.kon_pending = 0;
            if (kon | kof) != 0 {
                for v in 0..VOICE_COUNT {
                    let mask = 1u8 << v;
                    if (kon & mask) != 0 {
                        let base = v * 0x10;
                        let srcn = u16::from(self.regs[base + 4]);
                        let entry = dir_page.wrapping_add(srcn * 4);
                        let start_addr = read_aram_u16(aram, entry);
                        let voice = &mut self.voices[v];
                        voice.active = true;
                        voice.kon_delay = 5;
                        voice.brr_addr = start_addr;
                        voice.brr_offset = 1;
                        voice.brr_pos = 0;
                        voice.brr_buf = [0; BRR_RING_LEN * 2];
                        voice.interp_pos = 0;
                        voice.prev1 = 0;
                        voice.prev2 = 0;
                        voice.env = 0;
                        voice.env_mode = EnvelopeMode::Attack;
                        self.active_mask |= mask;
                        self.regs[0x7C] &= !mask;
                    } else if (kof & mask) != 0 && self.voices[v].active {
                        self.voices[v].env_mode = EnvelopeMode::Release;
                    }
                }
            }
        }

        let mixed = if muted || soft_reset {
            [0, 0]
        } else {
            [mixed_l as i16, mixed_r as i16]
        };
        (voice_outputs, mixed)
    }

    /// Decodes the next 4-sample BRR group into `voice.brr_buf[brr_pos..+4]`
    /// (and its mirror at `+12`), advancing `brr_pos` and `brr_offset`.
    #[inline(never)]
    fn decode_brr_group(
        voice: &mut Voice,
        aram: &[u8; 65_536],
        dir_page: u16,
        srcn: u8,
        endx_reg: &mut u8,
        mask: u8,
    ) {
        let header = aram[usize::from(voice.brr_addr)];
        let shift = header >> 4;
        let filter = (header >> 2) & 3;
        let b0 = aram[usize::from(voice.brr_addr.wrapping_add(u16::from(voice.brr_offset)))];
        let b1 = aram[usize::from(voice.brr_addr.wrapping_add(u16::from(voice.brr_offset + 1)))];

        let pos = usize::from(voice.brr_pos);
        let nibbles = [
            (b0 as i8) >> 4,
            ((b0 << 4) as i8) >> 4,
            (b1 as i8) >> 4,
            ((b1 << 4) as i8) >> 4,
        ];
        let mut p1 = voice.prev1;
        let mut p2 = voice.prev2;
        let mut out = [0i16; 4];
        for (slot, n) in out.iter_mut().zip(nibbles) {
            let shifted = if shift <= 12 {
                (i32::from(n) << shift) >> 1
            } else if n < 0 {
                -2048
            } else {
                0
            };
            let filtered = match filter {
                0 => shifted,
                1 => shifted + p1 + ((-p1) >> 4),
                2 => shifted + (p1 << 1) + ((-(p1 * 3)) >> 5) - p2 + (p2 >> 4),
                _ => shifted + (p1 << 1) + ((-(p1 * 13)) >> 6) - p2 + ((p2 * 3) >> 4),
            };
            let clamped = filtered.clamp(-32_768, 32_767) as i16;
            let sample15 = (clamped << 1) >> 1;
            p2 = p1;
            p1 = i32::from(sample15);
            *slot = sample15;
        }
        voice.prev1 = p1;
        voice.prev2 = p2;
        voice.brr_buf[pos..pos + 4].copy_from_slice(&out);
        voice.brr_buf[pos + BRR_RING_LEN..pos + BRR_RING_LEN + 4].copy_from_slice(&out);
        voice.brr_pos = if pos + 4 >= BRR_RING_LEN {
            0
        } else {
            (pos + 4) as u8
        };

        if voice.brr_offset >= 7 {
            voice.brr_offset = 1;
            if (header & 0x01) != 0 {
                *endx_reg |= mask;
                if (header & 0x02) != 0 {
                    let loop_entry = dir_page.wrapping_add(u16::from(srcn) * 4 + 2);
                    voice.brr_addr = read_aram_u16(aram, loop_entry);
                } else {
                    voice.env = 0;
                    voice.env_mode = EnvelopeMode::Release;
                    voice.active = false;
                }
            } else {
                voice.brr_addr = voice.brr_addr.wrapping_add(9);
            }
        } else {
            voice.brr_offset += 2;
        }
    }

    #[inline(always)]
    #[expect(
        clippy::too_many_arguments,
        reason = "split voice/regs borrow avoids aliasing across hot per-voice DSP step"
    )]
    fn step_voice_split(
        voice: &mut Voice,
        regs: &mut [u8; 128],
        v: usize,
        non: u8,
        pmon: u8,
        dir_page: u16,
        prev_voice_out: i32,
        noise: i32,
        counter_events: u32,
        aram: &[u8; 65_536],
    ) -> i32 {
        let base = v * 0x10;
        let mask = 1u8 << v;
        let srcn = regs[base + 4];

        // Hardware 5-sample KON startup: prefetches 3 × 4-sample BRR groups
        // (12 samples filling the ring buffer with zero leading-zero delay)
        // while holding output & envelope muted.
        let delay = voice.kon_delay;
        if delay > 0 {
            voice.kon_delay = delay - 1;
            if delay >= 3 {
                let header = aram[usize::from(voice.brr_addr)];
                Self::decode_brr_group(voice, aram, dir_page, srcn, &mut regs[0x7C], mask);
                // Hardware kills a non-looping 1-block sample on startup if end=1, loop=0.
                if delay == 3 && (header & 0x03) == 0x01 {
                    regs[0x7C] |= mask;
                    voice.env = 0;
                    voice.env_mode = EnvelopeMode::Release;
                    voice.active = false;
                }
            }
            voice.env = 0;
            regs[base + 8] = 0;
            regs[base + 9] = 0;
            return 0;
        }

        let adsr1 = regs[base + 5];
        let adsr2 = regs[base + 6];
        let gain = regs[base + 7];
        Self::advance_voice_envelope(voice, adsr1, adsr2, gain, counter_events);

        let env = voice.env;
        let voice_out = if env == 0 {
            0
        } else {
            let sample_val = if (non & mask) != 0 {
                i32::from((noise as i16) << 1)
            } else {
                gaussian_interpolate(&voice.brr_buf, usize::from(voice.brr_pos), voice.interp_pos)
            };
            ((sample_val * env) >> 11) & !1
        };
        regs[base + 8] = (env >> 4) as u8;
        regs[base + 9] = (voice_out >> 8) as u8;

        let base_pitch = i32::from(u16::from_le_bytes([regs[base + 2], regs[base + 3] & 0x3F]));
        let modulated_pitch = if (pmon & mask) != 0 {
            (base_pitch + (((prev_voice_out >> 5) * base_pitch) >> 10)).clamp(0, 0x3FFF)
        } else {
            base_pitch
        };

        let next_pos = u32::from(voice.interp_pos) + (modulated_pitch as u32);
        voice.interp_pos = (next_pos & 0x3FFF) as u16;
        if next_pos >= 0x4000 {
            let mut groups = next_pos >> 14;
            while groups > 0 && voice.active {
                Self::decode_brr_group(voice, aram, dir_page, srcn, &mut regs[0x7C], mask);
                groups -= 1;
            }
            if !voice.active {
                regs[base + 8] = 0;
                regs[base + 9] = 0;
            }
        }

        voice_out
    }

    #[inline(always)]
    fn advance_voice_envelope(
        voice: &mut Voice,
        adsr1: u8,
        adsr2: u8,
        gain: u8,
        counter_events: u32,
    ) {
        if voice.env_mode == EnvelopeMode::Release {
            voice.env = (voice.env - 8).max(0);
            return;
        }

        let mut env = voice.env;
        if (adsr1 & 0x80) != 0 {
            match voice.env_mode {
                EnvelopeMode::Attack => {
                    let ar = adsr1 & 0x0F;
                    let rate = ar * 2 + 1;
                    if Self::counter_poll_mask(counter_events, rate) {
                        env += if ar == 0x0F { 1024 } else { 32 };
                        if env > 0x7FF {
                            env = 0x7FF;
                            voice.env_mode = EnvelopeMode::Decay;
                        }
                    }
                }
                EnvelopeMode::Decay => {
                    let dr = (adsr1 >> 4) & 0x07;
                    let sl = i32::from((adsr2 >> 5) & 0x07);
                    if (env >> 8) <= sl {
                        voice.env_mode = EnvelopeMode::Sustain;
                    } else {
                        let rate = dr * 2 + 16;
                        if Self::counter_poll_mask(counter_events, rate) {
                            env -= ((env - 1) >> 8) + 1;
                            if (env >> 8) <= sl {
                                voice.env_mode = EnvelopeMode::Sustain;
                            }
                        }
                    }
                }
                EnvelopeMode::Sustain => {
                    let sr = adsr2 & 0x1F;
                    if Self::counter_poll_mask(counter_events, sr) {
                        env -= ((env - 1) >> 8) + 1;
                    }
                }
                EnvelopeMode::Release => unreachable!(),
            }
        } else if (gain & 0x80) == 0 {
            env = i32::from(gain & 0x7F) << 4;
        } else {
            let rate = gain & 0x1F;
            if Self::counter_poll_mask(counter_events, rate) {
                match (gain >> 5) & 0x03 {
                    0 => env -= 32,
                    1 => env -= ((env - 1) >> 8) + 1,
                    2 => env += 32,
                    3 => env += if env < 0x600 { 32 } else { 8 },
                    _ => unreachable!(),
                }
            }
        }

        voice.env = env.clamp(0, 0x7FF);
    }
}

#[inline(always)]
fn gaussian_interpolate(buf: &[i16; BRR_RING_LEN * 2], brr_pos: usize, interp_pos: u16) -> i32 {
    let idx = (brr_pos & 0x0F) + usize::from((interp_pos >> 12) & 3);
    let g = usize::from((interp_pos >> 4) & 0xFF);
    let [w0, w1, w2, w3] = GAUSS_PACKED[g];
    let s = &buf[idx..idx + 4];

    let mut sum = ((i32::from(w0) * i32::from(s[0])) >> 11)
        + ((i32::from(w1) * i32::from(s[1])) >> 11)
        + ((i32::from(w2) * i32::from(s[2])) >> 11);
    // Hardware wraps the 3-tap intermediate sum to signed 15-bit precision.
    sum = (sum << 17) >> 17;
    sum += (i32::from(w3) * i32::from(s[3])) >> 11;
    sum.clamp(-16_384, 16_383) << 1
}

#[inline(always)]
fn read_aram_u16(aram: &[u8; 65_536], addr: u16) -> u16 {
    let lo = aram[usize::from(addr)];
    let hi = aram[usize::from(addr.wrapping_add(1))];
    u16::from_le_bytes([lo, hi])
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

    #[test]
    fn counter_events_bitmask_matches_modulo_for_all_30720_x_32_states() {
        for c in 0..COUNTER_MODULO {
            let mask = compute_counter_events(c);
            for rate in 0..32u8 {
                let p = u32::from(COUNTER_RATE[usize::from(rate)]);
                let off = u32::from(COUNTER_OFFSET[usize::from(rate)]);
                let expected = p != 0 && (c + off).is_multiple_of(p);
                assert_eq!(
                    Dsp::counter_poll_mask(mask, rate),
                    expected,
                    "mismatch at counter={c} rate={rate}"
                );
            }
        }
    }

    #[test]
    fn rate_may_fire_in_batch_matches_exact_events_across_counter_space() {
        for &n in &[1u32, 4, 32, 64, 128] {
            for start in (0..COUNTER_MODULO).step_by(7) {
                let mut fired_mask = 0u32;
                let mut c = start;
                for _ in 0..n {
                    c = if c == 0 { COUNTER_MODULO - 1 } else { c - 1 };
                    fired_mask |= compute_counter_events(c);
                }
                for rate in 0..32u8 {
                    let actual = ((fired_mask >> rate) & 1) != 0;
                    let predicted = rate_may_fire_in_batch(start, n, rate);
                    assert!(
                        predicted || !actual,
                        "false negative at start={start} n={n} rate={rate}"
                    );
                    if start == 0 || start >= n {
                        assert_eq!(
                            predicted, actual,
                            "non-wrap mismatch at start={start} n={n} rate={rate}"
                        );
                    }
                }
            }
        }
    }
}

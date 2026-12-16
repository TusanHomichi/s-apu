//! Zero-dependency `#![no_std]` parser and serializer for SNES `.spc` v0.30
//! audio snapshot files (66,048 bytes).

use core::fmt;

use crate::spc700::ARAM_SIZE;

/// Exact byte length of a standard SPC700 v0.30 snapshot file
/// (`256 + 65536 + 128 + 128`).
pub const SPC_FILE_SIZE: usize = 66_048;

/// Magic 33-byte header prefix of an SPC700 v0.30 snapshot file.
pub const SPC_HEADER_MAGIC: &[u8; 33] = b"SNES-SPC700 Sound File Data v0.30";

/// Errors raised when parsing or writing an `.spc` snapshot buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpcError {
    /// The supplied buffer was shorter than [`SPC_FILE_SIZE`].
    InvalidLength { actual: usize },
    /// The buffer did not start with [`SPC_HEADER_MAGIC`].
    InvalidMagic,
}

impl fmt::Display for SpcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SpcError::InvalidLength { actual } => write!(
                f,
                "SPC snapshot too short: expected at least {SPC_FILE_SIZE} bytes, got {actual}"
            ),
            SpcError::InvalidMagic => write!(f, "invalid SPC header magic"),
        }
    }
}

impl core::error::Error for SpcError {}

/// Parsed SPC700 v0.30 snapshot state (CPU registers, 64 KiB ARAM, 128 S-DSP
/// registers, 64-byte extra RAM, and ID666 text metadata).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpcFile {
    pub pc: u16,
    pub a: u8,
    pub x: u8,
    pub y: u8,
    pub psw: u8,
    pub sp: u8,
    pub aram: [u8; ARAM_SIZE],
    pub dsp_regs: [u8; 128],
    pub extra_ram: [u8; 64],
    /// Raw 32-byte ID666 song title field (`0x2E..0x4E`).
    pub title: [u8; 32],
    /// Raw 32-byte ID666 game title field (`0x4E..0x6E`).
    pub game: [u8; 32],
    /// Raw 32-byte ID666 artist field (`0xB1..0xD1` in text ID666).
    pub artist: [u8; 32],
}

impl Default for SpcFile {
    fn default() -> Self {
        Self {
            pc: 0x0200,
            a: 0,
            x: 0,
            y: 0,
            psw: 0x02,
            sp: 0xEF,
            aram: [0u8; ARAM_SIZE],
            dsp_regs: [0u8; 128],
            extra_ram: [0u8; 64],
            title: [0u8; 32],
            game: [0u8; 32],
            artist: [0u8; 32],
        }
    }
}

impl SpcFile {
    /// Parses a binary `.spc` v0.30 snapshot into structured CPU, ARAM, S-DSP,
    /// and ID666 metadata fields.
    pub fn parse(bytes: &[u8]) -> Result<Self, SpcError> {
        if bytes.len() < SPC_FILE_SIZE {
            return Err(SpcError::InvalidLength {
                actual: bytes.len(),
            });
        }
        if &bytes[..SPC_HEADER_MAGIC.len()] != SPC_HEADER_MAGIC {
            return Err(SpcError::InvalidMagic);
        }

        let mut file = Self {
            pc: u16::from_le_bytes([bytes[0x25], bytes[0x26]]),
            a: bytes[0x27],
            x: bytes[0x28],
            y: bytes[0x29],
            psw: bytes[0x2A],
            sp: bytes[0x2B],
            ..Self::default()
        };
        file.title.copy_from_slice(&bytes[0x2E..0x4E]);
        file.game.copy_from_slice(&bytes[0x4E..0x6E]);
        file.artist.copy_from_slice(&bytes[0xB1..0xD1]);
        file.aram.copy_from_slice(&bytes[0x0100..0x1_0100]);
        file.dsp_regs.copy_from_slice(&bytes[0x1_0100..0x1_0180]);
        file.extra_ram.copy_from_slice(&bytes[0x1_01C0..0x1_0200]);
        Ok(file)
    }

    /// Serializes this snapshot into `out` (must be at least [`SPC_FILE_SIZE`] bytes).
    pub fn write_into(&self, out: &mut [u8]) -> Result<(), SpcError> {
        if out.len() < SPC_FILE_SIZE {
            return Err(SpcError::InvalidLength { actual: out.len() });
        }
        out[..SPC_FILE_SIZE].fill(0);
        out[..SPC_HEADER_MAGIC.len()].copy_from_slice(SPC_HEADER_MAGIC);
        out[0x21..0x25].copy_from_slice(&[0x1A, 0x1A, 0x1A, 30]);
        out[0x25..0x27].copy_from_slice(&self.pc.to_le_bytes());
        out[0x27] = self.a;
        out[0x28] = self.x;
        out[0x29] = self.y;
        out[0x2A] = self.psw;
        out[0x2B] = self.sp;
        out[0x2E..0x4E].copy_from_slice(&self.title);
        out[0x4E..0x6E].copy_from_slice(&self.game);
        out[0xB1..0xD1].copy_from_slice(&self.artist);
        out[0x0100..0x1_0100].copy_from_slice(&self.aram);
        out[0x1_0100..0x1_0180].copy_from_slice(&self.dsp_regs);
        out[0x1_01C0..0x1_0200].copy_from_slice(&self.extra_ram);
        Ok(())
    }

    /// Trimmed UTF-8 song title if valid UTF-8, else `""`.
    pub fn title_str(&self) -> &str {
        trim_field(&self.title)
    }

    /// Trimmed UTF-8 game title if valid UTF-8, else `""`.
    pub fn game_str(&self) -> &str {
        trim_field(&self.game)
    }

    /// Trimmed UTF-8 artist name if valid UTF-8, else `""`.
    pub fn artist_str(&self) -> &str {
        trim_field(&self.artist)
    }

    /// Sets the 32-byte ID666 title field from a string (truncated to 32 bytes).
    pub fn set_title(&mut self, title: &str) {
        self.title.fill(0);
        let bytes = title.as_bytes();
        let len = bytes.len().min(32);
        self.title[..len].copy_from_slice(&bytes[..len]);
    }
}

fn trim_field(raw: &[u8; 32]) -> &str {
    let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
    core::str::from_utf8(&raw[..end]).unwrap_or("").trim()
}

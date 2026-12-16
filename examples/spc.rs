//! Render an `.spc` v0.30 SNES soundtrack snapshot to a 16-bit stereo WAV file.
//!
//! Usage:
//! ```sh
//! cargo run --release --example spc -- track.spc track.wav \
//!     [--band-limited|--linear] [--filter none|dc-block|snes|lp:<hz>] \
//!     [--rate 48000] [--duration 30] [--fade 3] [--mute <mask>]
//! ```

use snes_apu::{OutputFilter, ResampleMode, SnesApu};
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};

struct RenderOptions {
    mode: ResampleMode,
    filter: OutputFilter,
    rate_hz: u32,
    duration_secs: f64,
    fade_secs: f64,
    mute_mask: u8,
}

fn render_spc(data: &[u8], opts: &RenderOptions) -> Result<Vec<[i16; 2]>, snes_apu::SpcError> {
    let mut apu = SnesApu::from_spc_bytes(data)?
        .with_resample_mode(opts.mode)
        .with_output_filter(opts.filter);
    apu.set_voice_mute_mask(opts.mute_mask);

    let total_frames = (opts.duration_secs * f64::from(opts.rate_hz)).round() as usize;
    let mut frames = vec![[0i16; 2]; total_frames];
    apu.render_stereo_i16(opts.rate_hz, &mut frames);

    if opts.fade_secs > 0.0 && !frames.is_empty() {
        let fade_frames =
            ((opts.fade_secs * f64::from(opts.rate_hz)).round() as usize).min(frames.len());
        let start = frames.len() - fade_frames;
        for (i, frame) in frames[start..].iter_mut().enumerate() {
            let gain = if fade_frames <= 1 {
                0.0
            } else {
                1.0 - (i as f64) / ((fade_frames - 1) as f64)
            };
            frame[0] = (f64::from(frame[0]) * gain).round() as i16;
            frame[1] = (f64::from(frame[1]) * gain).round() as i16;
        }
    }
    Ok(frames)
}

fn write_wav(path: &str, rate_hz: u32, frames: &[[i16; 2]]) -> io::Result<()> {
    let mut out = BufWriter::new(File::create_new(path)?);
    let data_len = u32::try_from(frames.len() * 4)
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "WAV exceeds 4 GiB"))?;
    out.write_all(b"RIFF")?;
    out.write_all(&(36 + data_len).to_le_bytes())?;
    out.write_all(b"WAVEfmt ")?;
    out.write_all(&16_u32.to_le_bytes())?;
    out.write_all(&1_u16.to_le_bytes())?;
    out.write_all(&2_u16.to_le_bytes())?;
    out.write_all(&rate_hz.to_le_bytes())?;
    out.write_all(&(rate_hz * 4).to_le_bytes())?;
    out.write_all(&4_u16.to_le_bytes())?;
    out.write_all(&16_u16.to_le_bytes())?;
    out.write_all(b"data")?;
    out.write_all(&data_len.to_le_bytes())?;
    for &[l, r] in frames {
        out.write_all(&l.to_le_bytes())?;
        out.write_all(&r.to_le_bytes())?;
    }
    out.flush()
}

fn parse_filter(spec: &str) -> Result<OutputFilter, io::Error> {
    match spec {
        "none" => Ok(OutputFilter::None),
        "dc-block" => Ok(OutputFilter::DcBlock),
        "snes" => Ok(OutputFilter::SnesAnalog),
        other => {
            if let Some(hz) = other.strip_prefix("lp:")
                && let Ok(cutoff_hz) = hz.parse::<u32>()
            {
                return Ok(OutputFilter::LowPass { cutoff_hz });
            }
            Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid --filter (expected none, dc-block, snes, or lp:<hz>)",
            ))
        }
    }
}

fn usage() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidInput,
        "usage: spc <input.spc> <output.wav> [--band-limited|--linear] [--filter none|dc-block|snes|lp:<hz>] [--rate <hz>] [--duration <secs>] [--fade <secs>] [--mute <mask>]",
    )
}

fn main() -> io::Result<()> {
    let mut args = std::env::args().skip(1);
    let mut input = None;
    let mut output = None;
    let mut opts = RenderOptions {
        mode: ResampleMode::BandLimited,
        filter: OutputFilter::None,
        rate_hz: 48_000,
        duration_secs: 30.0,
        fade_secs: 3.0,
        mute_mask: 0,
    };

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--band-limited" => opts.mode = ResampleMode::BandLimited,
            "--linear" => opts.mode = ResampleMode::Linear,
            "--filter" => {
                let spec = args.next().ok_or_else(usage)?;
                opts.filter = parse_filter(&spec)?;
            }
            "--rate" => {
                opts.rate_hz = args
                    .next()
                    .ok_or_else(usage)?
                    .parse()
                    .map_err(|_| usage())?;
                if opts.rate_hz == 0 {
                    return Err(usage());
                }
            }
            "--duration" => {
                opts.duration_secs = args
                    .next()
                    .ok_or_else(usage)?
                    .parse()
                    .map_err(|_| usage())?;
                if !opts.duration_secs.is_finite() || opts.duration_secs <= 0.0 {
                    return Err(usage());
                }
            }
            "--fade" => {
                opts.fade_secs = args
                    .next()
                    .ok_or_else(usage)?
                    .parse()
                    .map_err(|_| usage())?;
                if !opts.fade_secs.is_finite() || opts.fade_secs < 0.0 {
                    return Err(usage());
                }
            }
            "--mute" => {
                let raw = args.next().ok_or_else(usage)?;
                opts.mute_mask = if let Some(hex) = raw.strip_prefix("0x") {
                    u8::from_str_radix(hex, 16).map_err(|_| usage())?
                } else {
                    raw.parse().map_err(|_| usage())?
                };
            }
            _ if input.is_none() => input = Some(arg),
            _ if output.is_none() => output = Some(arg),
            _ => return Err(usage()),
        }
    }

    let (Some(input), Some(output)) = (input, output) else {
        return Err(usage());
    };
    let data = fs::read(&input)?;
    let frames =
        render_spc(&data, &opts).map_err(|err| io::Error::new(io::ErrorKind::InvalidData, err))?;
    write_wav(&output, opts.rate_hz, &frames)
}

#[cfg(test)]
mod tests {
    use super::*;
    use snes_apu::{SPC_FILE_SIZE, SpcFile};

    #[test]
    fn renders_synthetic_spc_file() {
        let mut spc = SpcFile::default();
        spc.set_title("Synthetic Tone");
        let code = [
            0x8F, 0x5D, 0xF2, 0x8F, 0x1E, 0xF3, // DIR = $1E00
            0x8F, 0x0C, 0xF2, 0x8F, 0x7F, 0xF3, // MVOLL
            0x8F, 0x1C, 0xF2, 0x8F, 0x7F, 0xF3, // MVOLR
            0x8F, 0x00, 0xF2, 0x8F, 0x7F, 0xF3, // V0 VOLL
            0x8F, 0x01, 0xF2, 0x8F, 0x7F, 0xF3, // V0 VOLR
            0x8F, 0x03, 0xF2, 0x8F, 0x10, 0xF3, // V0 PITCHH = $10
            0x8F, 0x05, 0xF2, 0x8F, 0xFF, 0xF3, // V0 ADSR1
            0x8F, 0x06, 0xF2, 0x8F, 0xE0, 0xF3, // V0 ADSR2
            0x8F, 0x6C, 0xF2, 0x8F, 0x20, 0xF3, // FLG unmute
            0x8F, 0x4C, 0xF2, 0x8F, 0x01, 0xF3, // KON voice 0
            0x2F, 0xFE, // BRA -2
        ];
        spc.pc = 0x0200;
        spc.aram[0x0200..0x0200 + code.len()].copy_from_slice(&code);
        spc.aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
        spc.aram[0x2000] = (11 << 4) | 0x03;
        spc.aram[0x2001..0x2009].copy_from_slice(&[0x6A, 0x6A, 0x6A, 0x6A, 0xA6, 0xA6, 0xA6, 0xA6]);

        let mut bytes = vec![0u8; SPC_FILE_SIZE];
        spc.write_into(&mut bytes).expect("serialize");
        let opts = RenderOptions {
            mode: ResampleMode::BandLimited,
            filter: OutputFilter::SnesAnalog,
            rate_hz: 48_000,
            duration_secs: 0.2,
            fade_secs: 0.05,
            mute_mask: 0,
        };
        let frames = render_spc(&bytes, &opts).expect("render");
        assert!(frames.iter().any(|&[l, _]| l.abs() > 1000));
    }
}

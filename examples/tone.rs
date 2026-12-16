//! Synthesize a stereo SNES BRR melody with 8-tap FIR echo reverb on `SnesApu`
//! and write it to a 48 kHz 16-bit stereo WAV file.
//!
//! Usage: `cargo run --release --example tone -- tone.wav`

use snes_apu::{OutputFilter, SnesApu};
use std::fs::File;
use std::io::{self, BufWriter, Write};

const SAMPLE_RATE: u32 = 48_000;

/// Builds a 16-sample single-cycle BRR triangle/pulse wave in ARAM and renders
/// a short arpeggio with SNES hardware echo FIR reverb.
fn render_melody() -> Vec<[i16; 2]> {
    let mut apu = SnesApu::new().with_output_filter(OutputFilter::SnesAnalog);
    // Park SPC700 in an idle branch loop at $0200 while the host drives S-DSP.
    apu.cpu_mut().pc = 0x0200;
    apu.cpu_mut().aram[0x0200..0x0202].copy_from_slice(&[0x2F, 0xFE]);

    // Sample directory at $1E00: SRCN 0 loops a 16-sample BRR wave at $2000.
    apu.cpu_mut().aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    apu.cpu_mut().aram[0x2000] = (11 << 4) | 0x03; // shift 11, filter 0, loop + end
    apu.cpu_mut().aram[0x2001..0x2009]
        .copy_from_slice(&[0x24, 0x67, 0x76, 0x42, 0xEC, 0xA9, 0x9A, 0xCE]);

    let dsp = apu.dsp_mut();
    dsp.write_reg(0x5D, 0x1E); // DIR = $1E00
    dsp.write_reg(0x0C, 0x68); // MVOLL
    dsp.write_reg(0x1C, 0x68); // MVOLR
    dsp.write_reg(0x2C, 0x30); // EVOLL
    dsp.write_reg(0x3C, 0x28); // EVOLR
    dsp.write_reg(0x6D, 0xA0); // ESA = $A000
    dsp.write_reg(0x7D, 0x04); // EDL = 4 (64 ms echo delay)
    dsp.write_reg(0x0D, 0x38); // EFB = 56 (~44% feedback)
    // Gentle warm low-pass 8-tap FIR echo kernel.
    for (tap, coeff) in [12i8, 24, 32, 24, 12, 6, 4, 2].into_iter().enumerate() {
        dsp.write_reg((tap as u8) * 0x10 + 0x0F, coeff as u8);
    }
    dsp.write_reg(0x4D, 0x03); // EON voices 0 & 1
    dsp.write_reg(0x6C, 0x00); // Unmute, enable echo writes

    // Voice 0 (lead, panned slightly left) and Voice 1 (fifth harmony, slightly right).
    for (v, vol_l, vol_r) in [(0u8, 0x60u8, 0x44u8), (1, 0x30, 0x4C)] {
        let base = v * 0x10;
        dsp.write_reg(base, vol_l);
        dsp.write_reg(base + 1, vol_r);
        dsp.write_reg(base + 4, 0x00); // SRCN 0
        dsp.write_reg(base + 5, 0xEC); // ADSR on, DR=6, AR=12
        dsp.write_reg(base + 6, 0x8A); // SL=4, SR=10
    }

    // 16-sample cycle at 32 kHz -> f = (pitch / 4096) * 2000 Hz.
    let notes_hz = [261.63_f64, 329.63, 392.00, 523.25, 392.00, 329.63];
    let note_frames = (SAMPLE_RATE / 4) as usize;
    let mut frames = Vec::with_capacity(note_frames * notes_hz.len() + SAMPLE_RATE as usize);
    let mut chunk = vec![[0i16; 2]; note_frames];

    for &hz in &notes_hz {
        let p0 = ((hz / 2000.0) * 4096.0).round() as u16;
        let p1 = ((hz * 1.5 / 2000.0) * 4096.0).round() as u16;
        let dsp = apu.dsp_mut();
        dsp.write_reg(0x5C, 0x00); // clear KOF
        dsp.write_reg(0x02, p0 as u8);
        dsp.write_reg(0x03, (p0 >> 8) as u8);
        dsp.write_reg(0x12, p1 as u8);
        dsp.write_reg(0x13, (p1 >> 8) as u8);
        dsp.write_reg(0x4C, 0x03); // KON voices 0 & 1
        apu.render_stereo_i16(SAMPLE_RATE, &mut chunk);
        frames.extend_from_slice(&chunk);
    }

    // Key off and let the SNES echo tail ring out.
    apu.dsp_mut().write_reg(0x5C, 0x03);
    let mut tail = vec![[0i16; 2]; SAMPLE_RATE as usize];
    apu.render_stereo_i16(SAMPLE_RATE, &mut tail);
    frames.extend_from_slice(&tail);
    frames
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

fn main() -> io::Result<()> {
    let mut args = std::env::args().skip(1);
    let Some(path) = args.next() else {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "usage: tone <output.wav>",
        ));
    };
    if args.next().is_some() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "usage: tone <output.wav>",
        ));
    }
    let frames = render_melody();
    write_wav(&path, SAMPLE_RATE, &frames)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn melody_renders_stereo_audio_with_echo_tail() {
        let frames = render_melody();
        assert!(frames.len() > SAMPLE_RATE as usize * 2);
        let peak = frames
            .iter()
            .map(|&[l, r]| l.unsigned_abs().max(r.unsigned_abs()))
            .max()
            .unwrap_or(0);
        assert!(peak > 1_000, "expected audible melody, peak={peak}");
        // Echo tail should still have audible energy after key-off.
        let tail_start = frames.len() - SAMPLE_RATE as usize;
        let tail_peak = frames[tail_start..tail_start + 8_000]
            .iter()
            .map(|&[l, r]| l.unsigned_abs().max(r.unsigned_abs()))
            .max()
            .unwrap_or(0);
        assert!(tail_peak > 200, "expected echo tail, peak={tail_peak}");
    }
}

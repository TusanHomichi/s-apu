//! Measure S-SMP + S-DSP native 32 kHz and 48 kHz resampled throughput.

use snes_apu::{DSP_SAMPLE_RATE, OutputFilter, ResampleMode, STATE_SIZE, SnesApu};
use std::hint::black_box;
use std::time::Instant;

fn busy_apu(mode: ResampleMode) -> Box<SnesApu> {
    let mut apu = Box::new(SnesApu::new().with_resample_mode(mode));
    // Active SPC700 driver loop polling Timer 0 and modulating Voice 0 pitch.
    let code = [
        0x8F, 0x04, 0xFA, // MOV $FA, #4 (T0 target)
        0x8F, 0x01, 0xF1, // MOV $F1, #1 (enable T0)
        // loop:
        0xE4, 0xFD, // MOV A, $FD
        0xF0, 0xFC, // BEQ loop
        0x3D, // INC X
        0x8F, 0x02, 0xF2, // MOV $F2, #$02
        0xD8, 0xF3, // MOV $F3, X
        0x2F, 0xF4, // BRA loop
    ];
    apu.cpu_mut().pc = 0x0200;
    apu.cpu_mut().aram[0x0200..0x0200 + code.len()].copy_from_slice(&code);
    apu.cpu_mut().aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    apu.cpu_mut().aram[0x2000] = (11 << 4) | 0x03;
    apu.cpu_mut().aram[0x2001..0x2009]
        .copy_from_slice(&[0x24, 0x67, 0x76, 0x42, 0xEC, 0xA9, 0x9A, 0xCE]);

    let dsp = apu.dsp_mut();
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x0C, 0x7F);
    dsp.write_reg(0x1C, 0x7F);
    dsp.write_reg(0x2C, 0x24);
    dsp.write_reg(0x3C, 0x24);
    dsp.write_reg(0x6D, 0xA0);
    dsp.write_reg(0x7D, 0x04);
    dsp.write_reg(0x0D, 0x30);
    for tap in 0..8u8 {
        dsp.write_reg(tap * 0x10 + 0x0F, 16);
    }
    dsp.write_reg(0x4D, 0xFF); // Echo on all 8 voices
    dsp.write_reg(0x2D, 0x04); // PMON on voice 2
    dsp.write_reg(0x3D, 0x80); // Noise on voice 7
    dsp.write_reg(0x6C, 0x18); // Unmute, echo writes on, noise rate 24

    for v in 0..8u8 {
        let base = v * 0x10;
        dsp.write_reg(base, 0x30);
        dsp.write_reg(base + 1, 0x30);
        dsp.write_reg(base + 2, 0x20 + v * 17);
        dsp.write_reg(base + 3, 0x08 + v);
        dsp.write_reg(base + 4, 0x00);
        dsp.write_reg(base + 5, 0xEC);
        dsp.write_reg(base + 6, 0xAA);
    }
    dsp.write_reg(0x4C, 0xFF); // Key on all 8 voices!
    apu
}

fn bench_native(mut apu: Box<SnesApu>, seconds: u32) -> (f64, i64) {
    let mut buf = vec![[0i16; 2]; 1024];
    let total = (DSP_SAMPLE_RATE * seconds) as usize;
    let start = Instant::now();
    let mut done = 0;
    let mut acc = 0i64;
    while done < total {
        let n = (total - done).min(buf.len());
        apu.clock_native_samples(&mut buf[..n]);
        acc = acc
            .wrapping_add(i64::from(buf[n - 1][0]))
            .wrapping_add(i64::from(buf[n - 1][1]));
        done += n;
    }
    (f64::from(seconds) / start.elapsed().as_secs_f64(), acc)
}

fn bench_render(mut apu: Box<SnesApu>, seconds: u32) -> (f64, f64) {
    let mut buf = vec![[0.0_f32; 2]; 1024];
    let total = 48_000 * (seconds as usize);
    let start = Instant::now();
    let mut done = 0;
    let mut acc = 0.0_f64;
    while done < total {
        let n = (total - done).min(buf.len());
        apu.render_stereo_f32(48_000, &mut buf[..n]);
        acc += f64::from(buf[n - 1][0]);
        done += n;
    }
    (f64::from(seconds) / start.elapsed().as_secs_f64(), acc)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if !args.is_empty() {
        let seconds = 10u32;
        for path in &args {
            let data = std::fs::read(path).expect("read spc file");
            let make = |mode: ResampleMode, filter: OutputFilter| {
                Box::new(
                    SnesApu::from_spc_bytes(&data)
                        .expect("valid spc")
                        .with_resample_mode(mode)
                        .with_output_filter(filter),
                )
            };
            let (nat_x, a0) = bench_native(make(ResampleMode::Linear, OutputFilter::None), seconds);
            let (lin_x, f1) = bench_render(make(ResampleMode::Linear, OutputFilter::None), seconds);
            let (sinc_x, f2) =
                bench_render(make(ResampleMode::BandLimited, OutputFilter::None), seconds);
            black_box((a0, f1 + f2));
            println!(
                "{path}: 32k_native={nat_x:6.1}x  48k_linear={lin_x:6.1}x  48k_sinc={sinc_x:6.1}x"
            );
        }
        return;
    }

    let seconds = 5u32;
    let (native_x, acc) = bench_native(busy_apu(ResampleMode::BandLimited), seconds);
    let (lin_x, f1) = bench_render(busy_apu(ResampleMode::Linear), seconds);
    let (sinc_x, f2) = bench_render(busy_apu(ResampleMode::BandLimited), seconds);
    let mut filt = busy_apu(ResampleMode::BandLimited);
    filt.set_output_filter(OutputFilter::SnesAnalog);
    let (filt_x, f3) = bench_render(filt, seconds);

    black_box((acc, f1 + f2 + f3));
    println!(
        "snes-apu efficiency: size_of::<SnesApu>() = {} bytes, STATE_SIZE = {} bytes",
        core::mem::size_of::<SnesApu>(),
        STATE_SIZE
    );
    println!("snes-apu throughput ({seconds}s busy 8-voice + echo + SPC700 timer loop):");
    println!("  clock_native_samples (32 kHz):              {native_x:6.1}x realtime");
    println!("  render_stereo_f32 Linear 48k:               {lin_x:6.1}x realtime");
    println!("  render_stereo_f32 Sinc (32-tap) 48k:        {sinc_x:6.1}x realtime");
    println!("  render_stereo_f32 Sinc+SnesAnalog 48k:      {filt_x:6.1}x realtime");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn busy_apu_renders_finite_audio() {
        let mut apu = busy_apu(ResampleMode::BandLimited);
        let mut buf = [[0.0_f32; 2]; 256];
        apu.render_stereo_f32(48_000, &mut buf);
        assert!(buf.iter().all(|[l, r]| l.is_finite() && r.is_finite()));
        assert!(buf.iter().any(|[l, _]| l.abs() > 0.05));
    }
}

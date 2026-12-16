//! Resampling, additive mixing, analog filtering, and batch native API tests.

use snes_apu::{OutputFilter, ResampleMode, SnesApu};

fn tone_apu(mode: ResampleMode, filter: OutputFilter) -> Box<SnesApu> {
    let mut apu = Box::new(
        SnesApu::new()
            .with_resample_mode(mode)
            .with_output_filter(filter),
    );
    apu.cpu_mut().pc = 0x0200;
    apu.cpu_mut().aram[0x0200..0x0202].copy_from_slice(&[0x2F, 0xFE]);
    apu.cpu_mut().aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    apu.cpu_mut().aram[0x2000] = (11 << 4) | 0x03;
    apu.cpu_mut().aram[0x2001..0x2009]
        .copy_from_slice(&[0x24, 0x67, 0x76, 0x42, 0xEC, 0xA9, 0x9A, 0xCE]);

    let dsp = apu.dsp_mut();
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x0C, 0x7F);
    dsp.write_reg(0x1C, 0x7F);
    dsp.write_reg(0x6C, 0x20);
    dsp.write_reg(0x00, 0x7F);
    dsp.write_reg(0x01, 0x60);
    dsp.write_reg(0x03, 0x10);
    dsp.write_reg(0x05, 0x00);
    dsp.write_reg(0x07, 0x7F);
    dsp.write_reg(0x4C, 0x01);
    apu
}

fn render_chunks(apu: &mut SnesApu, rate: u32, chunks: &[usize]) -> Vec<[f32; 2]> {
    let mut out = Vec::new();
    for &n in chunks {
        let mut buf = vec![[0.0_f32; 2]; n];
        apu.render_stereo_f32(rate, &mut buf);
        out.extend(buf);
    }
    out
}

#[test]
fn chunk_boundaries_change_nothing() {
    for mode in [ResampleMode::BandLimited, ResampleMode::Linear] {
        for filter in [
            OutputFilter::None,
            OutputFilter::DcBlock,
            OutputFilter::SnesAnalog,
        ] {
            for rate in [32_000u32, 44_100, 48_000, 96_000] {
                let mut whole_apu = tone_apu(mode, filter);
                let mut split_apu = tone_apu(mode, filter);
                let whole = render_chunks(&mut whole_apu, rate, &[2048]);
                let sizes = [1, 2, 3, 5, 8, 13, 21, 34, 55, 89, 144, 233, 377];
                let mut chunks = sizes.to_vec();
                chunks.push(2048 - sizes.iter().sum::<usize>());
                let split = render_chunks(&mut split_apu, rate, &chunks);
                assert_eq!(split, whole, "{mode:?} {filter:?} @ {rate} Hz");
            }
        }
    }
}

#[test]
fn mix_and_i16_apis_agree_with_render_f32() {
    for mode in [ResampleMode::BandLimited, ResampleMode::Linear] {
        let mut f32_apu = tone_apu(mode, OutputFilter::SnesAnalog);
        let mut i16_apu = f32_apu.clone();
        let mut mix_apu = f32_apu.clone();

        let mut ref_f32 = vec![[0.0_f32; 2]; 512];
        let mut ref_i16 = vec![[0_i16; 2]; 512];
        f32_apu.render_stereo_f32(48_000, &mut ref_f32);
        i16_apu.render_stereo_i16(48_000, &mut ref_i16);

        for (&f, &s) in ref_f32.iter().zip(&ref_i16) {
            let want = (f64::from(f[0]) * 32_768.0).round() as i16;
            assert!(s[0].abs_diff(want) <= 1);
        }

        let mut mixed = vec![[0.25_f32, -0.15_f32]; 512];
        mix_apu.mix_stereo_f32(48_000, 0.5, &mut mixed[..137]);
        mix_apu.mix_stereo_f32(48_000, 0.5, &mut mixed[137..]);
        for (i, (&base, &got)) in ref_f32.iter().zip(&mixed).enumerate() {
            assert!((got[0] - (0.25 + base[0] * 0.5)).abs() < 1e-6, "L {i}");
            assert!((got[1] - (-0.15 + base[1] * 0.5)).abs() < 1e-6, "R {i}");
        }
    }
}

#[test]
fn batch_native_matches_single_sample_and_step_cycles() {
    let mut single = tone_apu(ResampleMode::BandLimited, OutputFilter::None);
    let mut batch = single.clone();
    let mut stepped = single.clone();

    let expected: Vec<[i16; 2]> = (0..512).map(|_| single.clock_native_sample()).collect();
    let mut got = vec![[0i16; 2]; 512];
    batch.clock_native_samples(&mut got);
    assert_eq!(got, expected);

    let mut cyc_out = Vec::new();
    stepped.step_cycles(512 * 32, |s| cyc_out.push(s));
    assert_eq!(cyc_out.len(), 512);
    assert_eq!(cyc_out, expected);
}

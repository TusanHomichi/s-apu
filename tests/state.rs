//! Deterministic binary save-state snapshot round-trip, atomic validation,
//! and corrupt-buffer fuzz tests.

use snes_apu::{OutputFilter, ResampleMode, STATE_SIZE, SnesApu, StateError};

fn active_apu(mode: ResampleMode, filter: OutputFilter) -> Box<SnesApu> {
    let mut apu = Box::new(
        SnesApu::new()
            .with_resample_mode(mode)
            .with_output_filter(filter),
    );
    let code = [
        0x8F, 0x05, 0xFA, // T0 target = 5
        0x8F, 0x01, 0xF1, // enable T0
        0xE4, 0xFD, // poll T0
        0xF0, 0xFC, 0x3D, // INC X
        0x2F, 0xF9,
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
    dsp.write_reg(0x2C, 0x20);
    dsp.write_reg(0x3C, 0x20);
    dsp.write_reg(0x6D, 0xA0);
    dsp.write_reg(0x7D, 0x02);
    dsp.write_reg(0x0D, 0x30);
    dsp.write_reg(0x0F, 0x60);
    dsp.write_reg(0x4D, 0x03);
    dsp.write_reg(0x6C, 0x14);
    for v in 0..2u8 {
        let b = v * 0x10;
        dsp.write_reg(b, 0x50);
        dsp.write_reg(b + 1, 0x50);
        dsp.write_reg(b + 3, 0x10 + v * 3);
        dsp.write_reg(b + 5, 0xEE);
        dsp.write_reg(b + 6, 0x88);
    }
    dsp.write_reg(0x4C, 0x03);
    apu.set_voice_mute_mask(0b0000_0100);

    let mut warmup = vec![[0.0_f32; 2]; 333];
    apu.render_stereo_f32(44_100, &mut warmup);
    apu
}

#[test]
fn save_and_load_state_is_bit_exact() {
    for mode in [ResampleMode::BandLimited, ResampleMode::Linear] {
        for filter in [
            OutputFilter::None,
            OutputFilter::DcBlock,
            OutputFilter::SnesAnalog,
        ] {
            let mut orig = active_apu(mode, filter);
            let mut snap = vec![0u8; STATE_SIZE];
            orig.save_state_into(&mut snap).expect("save");

            let mut restored = Box::new(SnesApu::new());
            restored.load_state(&snap).expect("load");
            let mut resaved = vec![0u8; STATE_SIZE];
            restored.save_state_into(&mut resaved).expect("resave");
            assert_eq!(resaved, snap);

            // Native continuation matches bit-for-bit.
            let mut orig_n = orig.clone();
            let mut rest_n = restored.clone();
            let mut na = vec![[0i16; 2]; 256];
            let mut nb = vec![[0i16; 2]; 256];
            orig_n.clock_native_samples(&mut na);
            rest_n.clock_native_samples(&mut nb);
            assert_eq!(nb, na, "{mode:?} {filter:?} native");

            // Resampled continuation matches bit-for-bit.
            let mut fa = vec![[0.0_f32; 2]; 512];
            let mut fb = vec![[0.0_f32; 2]; 512];
            orig.render_stereo_f32(48_000, &mut fa);
            restored.render_stereo_f32(48_000, &mut fb);
            assert_eq!(fb, fa, "{mode:?} {filter:?} resampled");
        }
    }
}

#[test]
fn load_state_rejects_corrupt_buffers_atomically_and_fuzz_never_panics() {
    let mut apu = active_apu(ResampleMode::BandLimited, OutputFilter::SnesAnalog);
    let mut good = vec![0u8; STATE_SIZE];
    apu.save_state_into(&mut good).expect("save");

    let mut short = [0u8; 16];
    assert_eq!(
        apu.save_state_into(&mut short),
        Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: 16
        })
    );
    assert_eq!(
        apu.load_state(&short),
        Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: 16
        })
    );

    let mut bad_magic = good.clone();
    bad_magic[0] = b'X';
    assert_eq!(apu.load_state(&bad_magic), Err(StateError::InvalidMagic));

    let mut bad_ver = good.clone();
    bad_ver[4..6].copy_from_slice(&99u16.to_le_bytes());
    assert_eq!(
        apu.load_state(&bad_ver),
        Err(StateError::UnsupportedVersion(99))
    );

    // Original APU must remain bit-exact after rejected loads.
    let mut check = vec![0u8; STATE_SIZE];
    apu.save_state_into(&mut check).expect("resave");
    assert_eq!(check, good);

    // Fuzz header, CPU, S-DSP, resampler, and filter byte offsets (all non-ARAM bytes).
    let mut probe = Box::new(SnesApu::new());
    for offset in (0..56).chain((56 + 65_536)..STATE_SIZE) {
        let mut mutated = good.clone();
        mutated[offset] ^= 0xFF;
        if probe.load_state(&mutated).is_ok() {
            let mut out = [[0.0_f32; 2]; 16];
            probe.render_stereo_f32(48_000, &mut out);
            assert!(out.iter().all(|[l, r]| l.is_finite() && r.is_finite()));
        }
    }
}

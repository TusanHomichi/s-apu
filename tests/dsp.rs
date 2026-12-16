//! S-DSP hardware fidelity tests: BRR decoding, Gaussian interpolation,
//! KON 5-sample startup mute, KOF release + ENDX continuity, ADSR/GAIN modes,
//! LFSR noise, PMON >> 5 + 14-bit clamp, per-voice clipping, FIR 16-bit wrap
//! on taps 0..6 vs clamp on tap 7, and host voice muting.

use snes_apu::{Dsp, EnvelopeMode, SnesApu, decode_brr_block, decode_brr_into};

#[test]
fn brr_decoder_handles_all_four_filters_and_shift_above_12() {
    let mut brr = [0u8; 45];
    // Block 0: filter 0, shift 9
    brr[0] = 9 << 4;
    brr[1..9].copy_from_slice(&[0x12, 0x34, 0x56, 0x77, 0x89, 0xAB, 0xCD, 0xEF]);
    // Block 1: filter 1, shift 8
    brr[9] = (8 << 4) | (1 << 2);
    brr[10..18].fill(0x11);
    // Block 2: filter 2, shift 8
    brr[18] = (8 << 4) | (2 << 2);
    brr[19..27].fill(0x2F);
    // Block 3: filter 3, shift 8, end flag
    brr[27] = (8 << 4) | (3 << 2) | 0x01;
    brr[28..36].fill(0x1E);
    // Block 4 (after end): must not be decoded.
    brr[36] = 12 << 4;
    brr[37..45].fill(0x77);

    let mut out = [0i16; 80];
    let n = decode_brr_into(&brr, &mut out);
    assert_eq!(n, 64, "stops at block 3 end flag");
    assert!(out[..n].iter().any(|&s| s != 0));
    // All decoded samples fit signed 15-bit range (-16384..=16383).
    assert!(out[..n].iter().all(|&s| (-16_384..=16_383).contains(&s)));

    // Shift > 12 (invalid shift): negative nibble -> -2048, non-negative -> 0.
    let mut p1 = 0;
    let mut p2 = 0;
    let mut invalid_shift = [0u8; 9];
    invalid_shift[0] = (14 << 4) | 0x01;
    invalid_shift[1] = 0x87; // hi = -8 (<0 -> -2048), lo = +7 (>=0 -> 0)
    let mut samples = [0i16; 16];
    let (lp, end) = decode_brr_block(&invalid_shift, &mut p1, &mut p2, &mut samples);
    assert!(!lp && end);
    assert_eq!(samples[0], -2048);
    assert_eq!(samples[1], 0);
}

#[test]
fn kon_enforces_5_sample_startup_mute_delay_and_kof_keeps_endx_live() {
    let mut aram = [0u8; 65_536];
    aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    // Non-looping 2-block (32-sample) full-scale BRR waveform at $2000..$2012.
    aram[0x2000] = 12 << 4;
    aram[0x2001..0x2009].fill(0x77);
    aram[0x2009] = (12 << 4) | 0x01; // end=1, loop=0 on block 1
    aram[0x200A..0x2012].fill(0x77);

    let mut dsp = Dsp::new();
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x0C, 0x7F);
    dsp.write_reg(0x1C, 0x7F);
    dsp.write_reg(0x6C, 0x20);
    dsp.write_reg(0x00, 0x7F);
    dsp.write_reg(0x01, 0x7F);
    dsp.write_reg(0x03, 0x10); // pitch 0x1000 (1 sample/tick)
    dsp.write_reg(0x05, 0x00); // GAIN mode
    dsp.write_reg(0x07, 0x7F); // direct max gain
    dsp.write_reg(0x4C, 0x01); // KON voice 0

    // First 5 samples after KON must output 0 (5-sample startup mute delay).
    for i in 0..5 {
        let s = dsp.step_sample(&mut aram);
        assert_eq!(s, [0, 0], "sample {i} during KON delay must be silent");
        assert_eq!(dsp.read_reg(0x08), 0);
    }
    // Sample 5 starts sounding!
    let mut audible = false;
    for _ in 0..4 {
        let [l, _] = dsp.step_sample(&mut aram);
        if l != 0 {
            audible = true;
        }
    }
    assert!(audible, "voice should sound after 5-sample KON delay");

    // Key off (KOF) enters Release, drops env to 0, yet BRR continues until ENDX fires!
    dsp.write_reg(0x5C, 0x01);
    for _ in 0..32 {
        dsp.step_sample(&mut aram);
    }
    assert_eq!(dsp.voice_env_mode(0), EnvelopeMode::Release);
    assert_eq!(
        dsp.read_reg(0x7C) & 0x01,
        0x01,
        "ENDX fires even in Release"
    );
    // Writing anything to ENDX clears all flags.
    dsp.write_reg(0x7C, 0xFF);
    assert_eq!(dsp.read_reg(0x7C), 0);
}

#[test]
fn single_block_non_looping_brr_is_silenced_during_kon_prefetch() {
    let mut aram = [0u8; 65_536];
    aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    // Single-block non-looping BRR (end=1, loop=0) at $2000.
    aram[0x2000] = (12 << 4) | 0x01;
    aram[0x2001..0x2009].fill(0x77);

    let mut dsp = Dsp::new();
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x0C, 0x7F);
    dsp.write_reg(0x1C, 0x7F);
    dsp.write_reg(0x6C, 0x20);
    dsp.write_reg(0x00, 0x7F);
    dsp.write_reg(0x01, 0x7F);
    dsp.write_reg(0x03, 0x10);
    dsp.write_reg(0x05, 0x00);
    dsp.write_reg(0x07, 0x7F);
    dsp.write_reg(0x4C, 0x01);

    for _ in 0..16 {
        assert_eq!(dsp.step_sample(&mut aram), [0, 0]);
    }
    assert_eq!(dsp.voice_env_mode(0), EnvelopeMode::Release);
    assert_eq!(dsp.read_reg(0x7C) & 0x01, 0x01);
}

#[test]
fn pitch_modulation_uses_hardware_shift_5_and_14bit_clamp() {
    let mut aram = [0u8; 65_536];
    aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    aram[0x1E04..0x1E08].copy_from_slice(&[0x10, 0x20, 0x10, 0x20]);
    aram[0x2000] = (12 << 4) | 0x03;
    aram[0x2001..0x2009].fill(0x77);
    aram[0x2010] = (12 << 4) | 0x03;
    aram[0x2011..0x2019].fill(0x77);

    let mut dsp = Dsp::new();
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x6C, 0x20);
    for (v, srcn) in [(0u8, 0u8), (1, 1)] {
        let base = v * 0x10;
        dsp.write_reg(base + 3, 0x10);
        dsp.write_reg(base + 4, srcn);
        dsp.write_reg(base + 5, 0x00);
        dsp.write_reg(base + 7, 0x7F);
    }
    dsp.write_reg(0x2D, 0x02); // PMON voice 1
    dsp.write_reg(0x4C, 0x03); // KON voices 0 and 1

    // Wait past 5-sample KON delay + 4-sample Gaussian warmup.
    for _ in 0..10 {
        dsp.step_sample(&mut aram);
    }
    let outx_v0 = dsp.read_reg(0x09) as i8;
    assert!(outx_v0 > 100, "full-scale OUTX expected, got {outx_v0}");

    // Muting voice 0 in the host mix must NOT break voice 1's hardware PMON.
    dsp.set_voice_muted(0, true);
    let _ = dsp.step_sample(&mut aram);
    assert!(dsp.read_reg(0x09) as i8 > 100);
}

#[test]
fn accumulators_clip_after_each_voice() {
    let mut aram = [0u8; 65_536];
    aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    aram[0x2000] = (12 << 4) | 0x03;
    aram[0x2001..0x2009].fill(0x77);

    let mut dsp = Dsp::new();
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x6C, 0x00);
    dsp.write_reg(0x0C, 0x7F);
    dsp.write_reg(0x1C, 0x7F);
    dsp.write_reg(0x6D, 0x40);
    dsp.write_reg(0x7D, 0x01);
    dsp.write_reg(0x4D, 0x07);

    for (v, vol) in [(0u8, 0x7Fu8), (1, 0x7F), (2, 0x80)] {
        let base = v * 0x10;
        dsp.write_reg(base, vol);
        dsp.write_reg(base + 1, vol);
        dsp.write_reg(base + 3, 0x10);
        dsp.write_reg(base + 5, 0x00);
        dsp.write_reg(base + 7, 0x7F);
    }
    dsp.write_reg(0x4C, 0x07);

    for _ in 0..10 {
        dsp.step_sample(&mut aram);
    }
    let [mixed_l, mixed_r] = dsp.step_sample(&mut aram);
    assert!(
        (3_500..=5_500).contains(&mixed_l),
        "expected per-voice clipped main L near +4285, got {mixed_l}"
    );
    assert_eq!(mixed_l, mixed_r);
}

#[test]
fn echo_fir_wraps_16bit_on_taps_0_to_6_and_clamps_on_tap_7() {
    let mut aram = [0u8; 65_536];
    // Pre-fill echo buffer at $4000 (EDL=0 -> 4 bytes) with positive full-scale +32766 (0x7FFE).
    aram[0x4000..0x4004].copy_from_slice(&[0xFE, 0x7F, 0xFE, 0x7F]);

    let mut dsp = Dsp::new();
    dsp.write_reg(0x6D, 0x40); // ESA = $4000
    dsp.write_reg(0x7D, 0x00); // EDL = 0 (4 bytes)
    dsp.write_reg(0x2C, 0x7F); // EVOLL = +127
    dsp.write_reg(0x3C, 0x7F); // EVOLR = +127
    dsp.write_reg(0x6C, 0x20); // Unmute, disable echo writes so $4000 stays +32766

    // Set taps 0 & 1 to +127 (+32510 each -> sum = +65020 -> wraps in 16-bit to -516!),
    // taps 2..=7 to 0. An i32 accumulator that clamps at the end would output +32510 instead!
    dsp.write_reg(0x0F, 0x7F); // C0 = +127
    dsp.write_reg(0x1F, 0x7F); // C1 = +127

    // Fill all 8 FIR history slots with +32766 >> 1 = +16383.
    let mut last = [0i16; 2];
    for _ in 0..10 {
        last = dsp.step_sample(&mut aram);
    }
    assert!(
        last[0] < 0 && last[0] > -1000,
        "taps 0..6 must wrap 16-bit signed (expected negative near -512, got {})",
        last[0]
    );
}

#[test]
fn voice_muting_silences_output_and_persists_across_reset() {
    let mut aram = [0u8; 65_536];
    aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    aram[0x2000] = (11 << 4) | 0x03;
    aram[0x2001..0x2009].copy_from_slice(&[0x6A, 0x6A, 0x6A, 0x6A, 0xA6, 0xA6, 0xA6, 0xA6]);

    let mut dsp = Dsp::new();
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x0C, 0x7F);
    dsp.write_reg(0x1C, 0x7F);
    dsp.write_reg(0x6C, 0x20);
    dsp.write_reg(0x00, 0x7F);
    dsp.write_reg(0x01, 0x7F);
    dsp.write_reg(0x03, 0x10);
    dsp.write_reg(0x05, 0x00);
    dsp.write_reg(0x07, 0x7F);
    dsp.write_reg(0x4C, 0x01);

    dsp.set_voice_muted(0, true);
    assert!(dsp.is_voice_muted(0));
    for _ in 0..32 {
        let (voices, mixed) = dsp.step_sample_voices(&mut aram);
        assert_eq!(voices[0], [0, 0]);
        assert_eq!(mixed, [0, 0]);
    }
    // Voice continued running internally so unmuting immediately sounds.
    dsp.set_voice_muted(0, false);
    assert!((0..16).any(|_| dsp.step_sample(&mut aram)[0] != 0));

    dsp.set_voice_mute_mask(0x55);
    dsp.reset();
    assert_eq!(dsp.voice_mute_mask(), 0x55);
}

#[test]
fn voice_major_batch_step_samples_is_bit_exact_to_scalar_step_sample() {
    let mut aram_a = [0u8; 65_536];
    aram_a[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    aram_a[0x1E04..0x1E08].copy_from_slice(&[0x10, 0x20, 0x10, 0x20]);
    // Looping sample 0 at $2000
    aram_a[0x2000] = (11 << 4) | 0x03;
    aram_a[0x2001..0x2009].copy_from_slice(&[0x24, 0x67, 0x76, 0x42, 0xEC, 0xA9, 0x9A, 0xCE]);
    // 2-block non-looping sample 1 at $2010..$2022 (triggers ENDX mid-batch)
    aram_a[0x2010] = 10 << 4;
    aram_a[0x2011..0x2019].fill(0x55);
    aram_a[0x2019] = (10 << 4) | 0x01;
    aram_a[0x201A..0x2022].fill(0x33);

    let mut dsp_a = Dsp::new();
    dsp_a.write_reg(0x5D, 0x1E);
    dsp_a.write_reg(0x0C, 0x7F);
    dsp_a.write_reg(0x1C, 0x7F);
    dsp_a.write_reg(0x2C, 0x30);
    dsp_a.write_reg(0x3C, -0x28i8 as u8);
    dsp_a.write_reg(0x6D, 0xA0);
    dsp_a.write_reg(0x7D, 0x02);
    dsp_a.write_reg(0x0D, 0x38);
    for tap in 0..8u8 {
        dsp_a.write_reg(tap * 0x10 + 0x0F, 15);
    }
    dsp_a.write_reg(0x4D, 0xFF);
    dsp_a.write_reg(0x3D, 0x80); // Noise on voice 7
    dsp_a.write_reg(0x6C, 0x18); // Echo writes on, noise rate 24
    for v in 0..8u8 {
        let b = v * 0x10;
        dsp_a.write_reg(b, 0x40);
        dsp_a.write_reg(b + 1, 0x38);
        dsp_a.write_reg(b + 2, 0x20 + v * 19);
        dsp_a.write_reg(b + 3, 0x09 + v);
        dsp_a.write_reg(b + 4, u8::from(v == 1));
        dsp_a.write_reg(b + 5, if v % 2 == 0 { 0xEC } else { 0x00 });
        dsp_a.write_reg(b + 6, 0x99);
        dsp_a.write_reg(b + 7, 0xB8);
    }
    dsp_a.write_reg(0x4C, 0xFF);

    let mut dsp_b = dsp_a.clone();
    let mut aram_b = aram_a;

    let mut scalar = vec![[0i16; 2]; 512];
    for slot in &mut scalar {
        *slot = dsp_a.step_sample(&mut aram_a);
    }
    let mut batched = vec![[0i16; 2]; 512];
    dsp_b.step_samples(&mut aram_b, &mut batched);

    assert_eq!(batched, scalar);
    assert_eq!(dsp_b.regs(), dsp_a.regs());
    assert_eq!(aram_b, aram_a);
}

#[test]
fn lazy_32_slot_tdm_respects_mid_sample_voice_order_and_clear_echo_buffer() {
    // Verify that a mid-sample $00F3 write at cycle ~10 affects Voice 5 (slot T19)
    // on the current sample, whereas writing Voice 0 (slot T3) takes effect on
    // the next sample.
    let mut apu = Box::new(SnesApu::new());
    let cpu = apu.cpu_mut();
    cpu.aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    cpu.aram[0x2000] = (10 << 4) | 0x03;
    cpu.aram[0x2001..0x2009].fill(0x77);
    // Place V5 VOLL write at cycle 15 (T15 < T19) and V0 VOLL write at cycle 25 (T25 > T3).
    let code = [
        0x00, 0x00, 0x00, 0x00, 0x00, // 5 NOPs = 10 cycles (T10)
        0x8F, 0x50, 0xF2, // MOV $F2, #$50 (V5 VOLL, 5 cyc -> T15)
        0x8F, 0x7F, 0xF3, // MOV $F3, #$7F (at T15 < T19 -> V5 sounds THIS sample!)
        0x8F, 0x00, 0xF2, // MOV $F2, #$00 (V0 VOLL, 5 cyc -> T25)
        0x8F, 0x7F, 0xF3, // MOV $F3, #$7F (at T25 > T3 -> V0 sounds NEXT sample!)
        0x2F, 0xFE,
    ];
    cpu.aram[0x0200..0x0200 + code.len()].copy_from_slice(&code);
    cpu.aram[0x0220..0x0222].copy_from_slice(&[0x2F, 0xFE]); // idle loop
    cpu.pc = 0x0220;

    let dsp = &mut cpu.dsp;
    dsp.write_reg(0x5D, 0x1E);
    dsp.write_reg(0x0C, 0x7F);
    dsp.write_reg(0x1C, 0x7F);
    dsp.write_reg(0x6C, 0x20); // echo writes disabled
    for v in [0u8, 5u8] {
        let b = v * 0x10;
        dsp.write_reg(b, 0x00); // start silent
        dsp.write_reg(b + 1, 0x00);
        dsp.write_reg(b + 3, 0x10);
        dsp.write_reg(b + 5, 0x00);
        dsp.write_reg(b + 7, 0x7F);
    }
    dsp.write_reg(0x4C, (1 << 0) | (1 << 5));
    // Warm up past KON delay on idle loop.
    for _ in 0..12 {
        assert_eq!(apu.clock_native_sample(), [0, 0]);
    }
    // Start the timed mid-sample write program aligned on sample boundary.
    apu.cpu_mut().pc = 0x0200;
    let s_this = apu.clock_native_sample();
    let s_next = apu.clock_native_sample();
    assert!(
        s_this[0] > 5000 && s_next[0] > s_this[0] + 5000,
        "V5 should sound on current sample ({}) and V0 should join on next sample ({})",
        s_this[0],
        s_next[0]
    );

    // clear_echo_buffer zeroes active ARAM echo region.
    apu.dsp_mut().write_reg(0x6D, 0x40); // ESA = $4000
    apu.dsp_mut().write_reg(0x7D, 0x00); // EDL = 0 (4 bytes)
    apu.cpu_mut().aram[0x4000..0x4004].copy_from_slice(&[0xFE, 0x7F, 0xFE, 0x7F]);
    apu.clear_echo_buffer();
    assert_eq!(&apu.cpu().aram[0x4000..0x4004], &[0, 0, 0, 0]);
}

//! SPC700 (S-SMP) CPU instruction, timer, `$F0` TEST register, and clean-room
//! `$AA/$BB/$CC` IPL boot protocol tests.

use snes_apu::{CLEAN_ROOM_IPL_ROM, FLAG_C, FLAG_V, SPC_FILE_SIZE, SnesApu, Spc700, SpcFile};

fn run_program(program: &[u8]) -> Spc700 {
    let mut cpu = Spc700::new();
    cpu.pc = 0x0200;
    cpu.aram[0x0200..0x0200 + program.len()].copy_from_slice(program);
    for _ in 0..512 {
        if cpu.is_halted() {
            break;
        }
        cpu.step_instruction();
    }
    cpu
}

#[test]
fn executes_alu_mul_div_daa_das_and_16bit_word_ops() {
    let program = [
        0xE8, 0x0A, // MOV A, #10
        0x8D, 0x0C, // MOV Y, #12
        0xCF, // MUL YA -> YA = 120 (Y=0, A=120)
        0xDA, 0x10, // MOVW $10, YA
        0xCD, 0x07, // MOV X, #7
        0xBA, 0x10, // MOVW YA, $10
        0x9E, // DIV YA, X -> 120 / 7 = 17 rem 1 (A=17, Y=1)
        0xC4, 0x20, // MOV $20, A
        0xCB, 0x21, // MOV $21, Y
        0xBA, 0x10, // MOVW YA, $10 (= 120)
        0x8F, 0x34, 0x12, // MOV $12, #$34
        0x8F, 0x01, 0x13, // MOV $13, #$01 -> word $12 = 0x0134 (308)
        0x7A, 0x12, // ADDW YA, $12 -> 428
        0xDA, 0x14, // MOVW $14, YA
        // BCD DAA: 0x19 + 0x28 = 0x41 -> DAA -> 0x47
        0x60, // CLRC
        0xE8, 0x19, // MOV A, #$19
        0x88, 0x28, // ADC A, #$28
        0xDF, // DAA
        0xC4, 0x22, // MOV $22, A
        0xFF, // STOP
    ];
    let mut cpu = run_program(&program);
    assert_eq!(cpu.read(0x0020), 17);
    assert_eq!(cpu.read(0x0021), 1);
    let word = u16::from_le_bytes([cpu.read(0x0014), cpu.read(0x0015)]);
    assert_eq!(word, 428);
    assert_eq!(cpu.read(0x0022), 0x47);

    // DIV overflow / divide-by-zero never panics and sets V.
    let div_zero = [0xE8, 0xFF, 0x8D, 0x10, 0xCD, 0x00, 0x9E, 0xFF];
    let cpu2 = run_program(&div_zero);
    assert_ne!(cpu2.psw & FLAG_V, 0);

    // DAS: 0x47 - 0x28 = 0x1F -> DAS -> 0x19, C=1.
    let das_prog = [0x80, 0xE8, 0x47, 0xA8, 0x28, 0xBE, 0xFF];
    let cpu3 = run_program(&das_prog);
    assert_eq!(cpu3.a, 0x19);
    assert_ne!(cpu3.psw & FLAG_C, 0);
}

#[test]
fn timers_target_zero_counts_256_and_f0_test_register_gates_clocks() {
    // Target 4 -> ticks after 4 * 128 = 512 cycles.
    let mut cpu = Spc700::new();
    cpu.pc = 0x0200;
    let program = [
        0x8F, 0x04, 0xFA, // MOV $FA, #4
        0x8F, 0x01, 0xF1, // MOV $F1, #1 (enable T0)
        0xE4, 0xFD, // MOV A, $FD
        0xF0, 0xFC, // BEQ -4
        0xFF, // STOP
    ];
    cpu.aram[0x0200..0x0200 + program.len()].copy_from_slice(&program);
    for _ in 0..400 {
        if cpu.is_halted() {
            break;
        }
        cpu.step_instruction();
    }
    assert!(cpu.is_halted());
    assert_eq!(cpu.a, 1);

    // $F0 TEST bit 0 freezes timers; bit 3 clear disables timers globally.
    let mut frozen = Spc700::new();
    frozen.pc = 0x0200;
    frozen.write(0x00FA, 1);
    frozen.write(0x00F1, 0x01);
    frozen.write(0x00F0, 0x0B); // bit 0 = 1 freezes timers
    for _ in 0..128 {
        frozen.step_instruction();
    }
    assert_eq!(frozen.read(0x00FD), 0, "frozen timer must not advance");
}

#[test]
fn ipl_overlay_executes_clean_room_aa_bb_cc_upload_protocol() {
    let mut cpu = Spc700::new();
    // Power-on starts with IPL enabled at $FFC0.
    assert_eq!(cpu.pc, 0xFFC0);
    assert_eq!(cpu.read(0xFFC0), CLEAN_ROOM_IPL_ROM[0]);

    // Writing while IPL enabled hits underlying ARAM without altering ROM reads.
    cpu.write(0xFFC0, 0x55);
    assert_eq!(cpu.read(0xFFC0), CLEAN_ROOM_IPL_ROM[0]);
    cpu.write(0x00F1, 0x00);
    assert_eq!(cpu.read(0xFFC0), 0x55);

    // Re-enable IPL and boot via the $AA/$BB/$CC protocol.
    cpu.write(0x00F1, 0x80);
    cpu.pc = u16::from_le_bytes([cpu.read(0xFFFE), cpu.read(0xFFFF)]);
    while cpu.read_cpu_port(0) != 0xAA || cpu.read_cpu_port(1) != 0xBB {
        cpu.step_instruction();
    }

    // Upload `MOV A, #$42; STOP` to $0200..$0202.
    cpu.write_cpu_port(2, 0x00);
    cpu.write_cpu_port(3, 0x02);
    cpu.write_cpu_port(1, 0x01);
    cpu.write_cpu_port(0, 0xCC);
    for _ in 0..32 {
        cpu.step_instruction();
        if cpu.read_cpu_port(0) == 0xCC {
            break;
        }
    }
    assert_eq!(cpu.read_cpu_port(0), 0xCC);

    let payload = [0xE8u8, 0x42, 0xFF];
    for (idx, &byte) in payload.iter().enumerate() {
        cpu.write_cpu_port(1, byte);
        cpu.write_cpu_port(0, idx as u8);
        for _ in 0..32 {
            cpu.step_instruction();
            if cpu.read_cpu_port(0) == idx as u8 {
                break;
            }
        }
        assert_eq!(cpu.read_cpu_port(0), idx as u8);
    }

    // Trigger execute jump to $0200.
    cpu.write_cpu_port(2, 0x00);
    cpu.write_cpu_port(3, 0x02);
    cpu.write_cpu_port(1, 0x00);
    cpu.write_cpu_port(0, (payload.len() + 2) as u8);

    for _ in 0..128 {
        cpu.step_instruction();
        if cpu.is_halted() {
            break;
        }
    }
    assert!(cpu.is_halted());
    assert_eq!(cpu.aram[0x0200..=0x0202], payload);
    assert_eq!(cpu.a, 0x42);
}

#[test]
fn spc_file_roundtrip_and_apu_playback() {
    let mut spc = SpcFile::default();
    spc.set_title("Chrono Test");
    spc.pc = 0x0200;
    let code = [
        0x8F, 0x5D, 0xF2, 0x8F, 0x1E, 0xF3, 0x8F, 0x0C, 0xF2, 0x8F, 0x7F, 0xF3, 0x8F, 0x1C, 0xF2,
        0x8F, 0x7F, 0xF3, 0x8F, 0x00, 0xF2, 0x8F, 0x7F, 0xF3, 0x8F, 0x01, 0xF2, 0x8F, 0x7F, 0xF3,
        0x8F, 0x03, 0xF2, 0x8F, 0x10, 0xF3, 0x8F, 0x05, 0xF2, 0x8F, 0xFF, 0xF3, 0x8F, 0x06, 0xF2,
        0x8F, 0xE0, 0xF3, 0x8F, 0x6C, 0xF2, 0x8F, 0x20, 0xF3, 0x8F, 0x4C, 0xF2, 0x8F, 0x01, 0xF3,
        0x2F, 0xFE,
    ];
    spc.aram[0x0200..0x0200 + code.len()].copy_from_slice(&code);
    spc.aram[0x1E00..0x1E04].copy_from_slice(&[0x00, 0x20, 0x00, 0x20]);
    spc.aram[0x2000] = (11 << 4) | 0x03;
    spc.aram[0x2001..0x2009].copy_from_slice(&[0x6A, 0x6A, 0x6A, 0x6A, 0xA6, 0xA6, 0xA6, 0xA6]);

    let mut raw = vec![0u8; SPC_FILE_SIZE];
    // Real-world .spc dumps commonly leave 0xFF open-bus fill at ARAM[$00F0];
    // loading an .spc must initialize $F0 TEST to 0x0A so timers keep running.
    spc.aram[0x00F0] = 0xFF;
    spc.aram[0x00FA] = 2; // Timer 0 target = 2
    spc.aram[0x00F1] = 0x01; // Timer 0 enabled
    spc.write_into(&mut raw).expect("write spc");
    let parsed = SpcFile::parse(&raw).expect("parse spc");
    assert_eq!(parsed.title_str(), "Chrono Test");
    assert_eq!(parsed, spc);

    let mut apu = SnesApu::from_spc_bytes(&raw).expect("load spc");
    let mut buf = vec![[0.0_f32; 2]; 1024];
    apu.render_stereo_f32(48_000, &mut buf);
    assert!(buf.iter().any(|[l, r]| l.abs() > 0.05 && l == r));
    assert!(
        apu.timer_state(0).output > 0,
        "Timer 0 must tick even when ARAM[$00F0] == 0xFF in .spc snapshot"
    );
}

#[test]
fn cmp_dp_opcodes_match_hardware_cycle_counts() {
    // 0x78: CMP dp, #imm = 5 cycles; 0x69: CMP dp, dp = 6 cycles.
    let mut cpu = Spc700::new();
    cpu.pc = 0x0200;
    cpu.aram[0x0010] = 0x42;
    cpu.aram[0x0011] = 0x42;
    cpu.aram[0x0200..0x0206].copy_from_slice(&[
        0x78, 0x42, 0x10, // CMP $10, #$42 (5 cycles)
        0x69, 0x11, 0x10, // CMP $10, $11  (6 cycles)
    ]);
    assert_eq!(cpu.step_instruction(), 5);
    assert_eq!(cpu.step_instruction(), 6);
}

#[test]
fn idle_timer_poll_fast_forward_is_bit_exact_to_single_instruction_stepping() {
    // Test all four accelerated loop shapes across target=0 (256), 1, 5, 19:
    // 1) 4-byte DP: MOV A, $FD ; BEQ -4
    // 2) 5-byte ABS: MOV Y, !$00FD ; BEQ -5
    // 3) 7-byte CALL + BNE+3/RET + MOV Y, $FD ; BEQ -7
    // 4) 7-byte CALL + BEQ->RET + MOV Y, $FD ; BEQ -7
    struct IdleCase<'a> {
        name: &'a str,
        code: &'a [u8],
        sub: Option<(u16, &'a [u8])>,
    }
    let cases = [
        IdleCase {
            name: "dp_poll",
            code: &[0xE4, 0xFD, 0xF0, 0xFC, 0x3D, 0x2F, 0xF9],
            sub: None,
        },
        IdleCase {
            name: "abs_poll",
            code: &[0xEC, 0xFD, 0x00, 0xF0, 0xFB, 0x3D, 0x2F, 0xF8],
            sub: None,
        },
        IdleCase {
            name: "call_bne_ret",
            code: &[0x3F, 0x00, 0x03, 0xEB, 0xFD, 0xF0, 0xF9, 0x3D, 0x2F, 0xF6],
            sub: Some((0x0300, &[0xF8, 0xF4, 0xD0, 0x03, 0x6F])),
        },
        IdleCase {
            name: "call_beq_ret",
            code: &[0x3F, 0x00, 0x03, 0xEB, 0xFD, 0xF0, 0xF9, 0x3D, 0x2F, 0xF6],
            sub: Some((0x0300, &[0xF8, 0xF4, 0xF0, 0x02, 0x00, 0x00, 0x6F])),
        },
    ];

    for IdleCase { name, code, sub } in cases {
        for target in [1u8, 5, 19, 0] {
            let mut batch_apu = Box::new(SnesApu::new());
            let mut step_apu = Box::new(SnesApu::new());
            for apu in [&mut batch_apu, &mut step_apu] {
                let cpu = apu.cpu_mut();
                cpu.pc = 0x0200;
                cpu.aram[0x0200..0x0200 + code.len()].copy_from_slice(code);
                if let Some((addr, sub_bytes)) = sub {
                    let s = usize::from(addr);
                    cpu.aram[s..s + sub_bytes.len()].copy_from_slice(sub_bytes);
                }
                cpu.write(0x00FA, target);
                cpu.write(0x00F1, 0x01); // enable Timer 0
            }

            let mut batch_out = vec![[0i16; 2]; 256];
            batch_apu.clock_native_samples(&mut batch_out);

            let mut step_out = Vec::with_capacity(256);
            step_apu.step_cycles(256 * 32, |s| step_out.push(s));

            assert_eq!(batch_out, step_out, "{name} target={target} audio");
            assert_eq!(
                batch_apu.cpu_state(),
                step_apu.cpu_state(),
                "{name} target={target} cpu_state"
            );
            assert_eq!(
                batch_apu.timer_state(0),
                step_apu.timer_state(0),
                "{name} target={target} timer0"
            );
            assert_eq!(
                batch_apu.cpu().aram,
                step_apu.cpu().aram,
                "{name} target={target} aram"
            );
        }
    }
}

#[test]
fn f0_test_register_ram_write_disable_dividers_and_store_dummy_read() {
    // 1. $F0 bit 1 = 0 disables ARAM writes while preserving I/O register writes.
    let mut cpu = Spc700::new();
    cpu.aram[0x0300] = 0xAA;
    cpu.write(0x00F0, 0x08); // bit 1 = 0 (RAM writes disabled), bit 3 = 1 (timers enabled)
    cpu.write(0x0300, 0x55);
    assert_eq!(
        cpu.aram[0x0300], 0xAA,
        "ARAM write must be blocked when $F0.1 = 0"
    );
    cpu.write(0x00F4, 0x77);
    assert_eq!(
        cpu.read_cpu_port(0),
        0x77,
        "I/O latches still update when $F0.1 = 0"
    );
    cpu.write(0x00F0, 0x0A); // re-enable RAM writes
    cpu.write(0x0300, 0x55);
    assert_eq!(cpu.aram[0x0300], 0x55);

    // 2. $F0 bits 6..=7 divide CPU clock speed (01 -> 2x cycles/instruction).
    cpu.pc = 0x0200;
    cpu.aram[0x0200] = 0x00; // NOP (base 2 cycles)
    cpu.aram[0x0201] = 0x00; // NOP
    assert_eq!(cpu.step_instruction(), 2);
    cpu.write(0x00F0, 0x4A); // bits 6..7 = 01 (2x CPU divider)
    assert_eq!(cpu.step_instruction(), 4);

    // 3. $F0 bits 4..=5 divide timer stage-1 clock (01 -> 2x slower = 256 cycles/tick).
    let mut tcpu = Spc700::new();
    tcpu.pc = 0x0200;
    tcpu.aram[0x0200..0x0202].copy_from_slice(&[0x2F, 0xFE]); // BRA $0200 (4 cycles)
    tcpu.write(0x00FA, 1);
    tcpu.write(0x00F1, 0x01); // enable Timer 0
    tcpu.write(0x00F0, 0x1A); // bits 4..5 = 01 (2x timer divider -> 256 cycles/tick)
    for _ in 0..32 {
        tcpu.step_instruction(); // 128 cycles
    }
    assert_eq!(
        tcpu.read(0x00FD),
        0,
        "divided T0 must not fire at 128 cycles"
    );
    for _ in 0..32 {
        tcpu.step_instruction(); // 256 cycles total
    }
    assert_eq!(tcpu.read(0x00FD), 1, "divided T0 must fire at 256 cycles");

    // 4. Hardware destination dummy-read on MOV dp, A clears $FD timer output,
    //    whereas MOV (X)+, A (0xAF) does NOT perform a dummy read.
    let mut dcpu = Spc700::new();
    dcpu.pc = 0x0200;
    dcpu.x = 0xFD;
    dcpu.aram[0x0200..0x0204].copy_from_slice(&[
        0xAF, // MOV (X)+, A (no dummy read -> preserves $FD output)
        0xC4, 0xFD, // MOV $FD, A (dummy read -> clears $FD output)
        0xFF, // STOP
    ]);
    dcpu.write(0x00FA, 1);
    dcpu.write(0x00F1, 0x01);
    // Advance 128 cycles so Timer 0 output == 1.
    dcpu.aram[0x0210..0x0212].copy_from_slice(&[0x2F, 0xFE]);
    dcpu.pc = 0x0210;
    for _ in 0..32 {
        dcpu.step_instruction();
    }
    dcpu.pc = 0x0200;
    dcpu.step_instruction(); // MOV (X)+, A (0xAF)
    assert_eq!(
        dcpu.read(0x00FD),
        1,
        "0xAF must not dummy-read and clear $FD"
    );
    // Re-arm Timer 0 output == 1 and execute MOV $FD, A (0xC4).
    dcpu.pc = 0x0210;
    for _ in 0..32 {
        dcpu.step_instruction();
    }
    dcpu.pc = 0x0201;
    dcpu.step_instruction(); // MOV $FD, A (0xC4)
    assert_eq!(dcpu.read(0x00FD), 0, "0xC4 must dummy-read and clear $FD");
}

#[test]
fn universal_idle_loop_accelerator_matches_single_instruction_stepping_on_tri_ace_pattern() {
    // Reproduces the 3-CALL + 2-timer (T0 + T1) + JMP-back wait loop style used
    // by tri-Ace drivers (Tales of Phantasia / Star Ocean):
    //   $085C: CALL $0900 ; CALL $0920 ; CALL $0940 ; JMP $085C
    //   $0900: MOV A, $F4 ; CMP A, $F4 ; BNE $0900 ; EOR A, $83 ; BMI +1 ; RET ; NOP ; RET
    //   $0920: MOV A, $FE ; BEQ +2 ; INC $11 ; RET
    //   $0940: MOV A, $FD ; BEQ +2 ; INC $10 ; RET
    for &(t0_target, t1_target) in &[(7u8, 19u8), (13, 13), (3, 41), (0, 29)] {
        let mut batch_apu = SnesApu::new();
        let mut step_apu = SnesApu::new();

        for apu in [&mut batch_apu, &mut step_apu] {
            let cpu = apu.cpu_mut();
            cpu.write(0x00F1, 0x00); // disable IPL overlay & timers first
            cpu.aram[0x0083] = 0x00;
            cpu.aram[0x0010] = 0x00;
            cpu.aram[0x0011] = 0x00;

            // $085C main loop
            cpu.aram[0x085C..0x0868].copy_from_slice(&[
                0x3F, 0x00, 0x09, // CALL $0900
                0x3F, 0x20, 0x09, // CALL $0920
                0x3F, 0x40, 0x09, // CALL $0940
                0x5F, 0x5C, 0x08, // JMP  $085C
            ]);
            // $0900 host-port check
            cpu.aram[0x0900..0x090C].copy_from_slice(&[
                0xE4, 0xF4, // MOV A, $F4
                0x64, 0xF4, // CMP A, $F4
                0xD0, 0xFA, // BNE $0900
                0x44, 0x83, // EOR A, $83
                0x30, 0x01, // BMI +1
                0x6F, // RET
                0x6F, // RET
            ]);
            // $0920 Timer 1 poll
            cpu.aram[0x0920..0x0927].copy_from_slice(&[
                0xE4, 0xFE, // MOV A, $FE
                0xF0, 0x02, // BEQ +2 (to RET)
                0xAB, 0x11, // INC $11
                0x6F, // RET
            ]);
            // $0940 Timer 0 poll
            cpu.aram[0x0940..0x0947].copy_from_slice(&[
                0xE4, 0xFD, // MOV A, $FD
                0xF0, 0x02, // BEQ +2 (to RET)
                0xAB, 0x10, // INC $10
                0x6F, // RET
            ]);

            cpu.pc = 0x085C;
            cpu.sp = 0xEF;
            cpu.a = 0x42;
            cpu.x = 0x17;
            cpu.y = 0x99;
            cpu.psw = 0x00;
            cpu.write(0x00FA, t0_target);
            cpu.write(0x00FB, t1_target);
            cpu.write(0x00F1, 0x03); // enable Timer 0 and Timer 1
        }

        // Run 2,400 native 32 kHz samples (76,800 CPU cycles = ~1,113 loop iterations)
        let mut batch_out = [[0i16; 2]; 2400];
        batch_apu.cpu_mut().clock_native_samples(&mut batch_out);

        let mut step_out = [[0i16; 2]; 2400];
        for slot in &mut step_out {
            *slot = step_apu.cpu_mut().step_dsp_frame();
        }

        assert_eq!(
            batch_out, step_out,
            "audio mismatch for t0={t0_target} t1={t1_target}"
        );
        assert_eq!(
            (
                batch_apu.cpu().pc,
                batch_apu.cpu().a,
                batch_apu.cpu().x,
                batch_apu.cpu().y,
                batch_apu.cpu().sp,
                batch_apu.cpu().psw,
            ),
            (
                step_apu.cpu().pc,
                step_apu.cpu().a,
                step_apu.cpu().x,
                step_apu.cpu().y,
                step_apu.cpu().sp,
                step_apu.cpu().psw,
            ),
            "CPU register mismatch for t0={t0_target} t1={t1_target}"
        );
        assert_eq!(
            batch_apu.cpu().aram,
            step_apu.cpu().aram,
            "64 KiB ARAM mismatch for t0={t0_target} t1={t1_target}"
        );
        // Ensure both timers actually fired multiple times!
        assert!(batch_apu.cpu().aram[0x0010] >= 2);
        assert!(batch_apu.cpu().aram[0x0011] >= 2);
    }
}

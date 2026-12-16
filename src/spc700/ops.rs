use super::alu::rmw_op_from_opcode;
use super::{FLAG_B, FLAG_C, FLAG_H, FLAG_I, FLAG_N, FLAG_P, FLAG_V, FLAG_Z, Spc700};

impl Spc700 {
    /// Decodes and executes the next SPC700 instruction, returning its cycle cost.
    #[inline]
    pub(crate) fn execute_next(&mut self) -> u32 {
        let opcode = self.fetch_u8();
        self.execute_opcode(opcode)
    }

    /// Executes an already-fetched SPC700 opcode, returning its base cycle cost.
    #[inline]
    pub(crate) fn execute_opcode(&mut self, opcode: u8) -> u32 {
        // Fast-path hot switch for the most frequent SPC700 opcodes (moves,
        // branches, calls/returns, and counter loops), avoiding a second-level
        // column dispatch call while keeping `execute_next` compact in L1 I-cache.
        match opcode {
            0xE4 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.a = self.read(addr);
                self.set_nz(self.a);
                return 3;
            }
            0xEB => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.y = self.read(addr);
                self.set_nz(self.y);
                return 3;
            }
            0xF8 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.x = self.read(addr);
                self.set_nz(self.x);
                return 3;
            }
            0xC4 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, self.a);
                return 4;
            }
            0xCB => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, self.y);
                return 4;
            }
            0xD8 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, self.x);
                return 4;
            }
            0xE8 => {
                self.a = self.fetch_u8();
                self.set_nz(self.a);
                return 2;
            }
            0x8D => {
                self.y = self.fetch_u8();
                self.set_nz(self.y);
                return 2;
            }
            0xCD => {
                self.x = self.fetch_u8();
                self.set_nz(self.x);
                return 2;
            }
            0x8F => {
                let imm = self.fetch_u8();
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, imm);
                return 5;
            }
            0xF0 => {
                let rel = self.fetch_u8() as i8;
                if self.flag(FLAG_Z) {
                    self.pc = self.pc.wrapping_add(rel as i16 as u16);
                    if matches!(rel, -4 | -5 | -7) {
                        self.idle_hint = true;
                    }
                    return 4;
                }
                return 2;
            }
            0xD0 => {
                let rel = self.fetch_u8() as i8;
                return self.branch(!self.flag(FLAG_Z), rel);
            }
            0x90 => {
                let rel = self.fetch_u8() as i8;
                return self.branch(!self.flag(FLAG_C), rel);
            }
            0xB0 => {
                let rel = self.fetch_u8() as i8;
                return self.branch(self.flag(FLAG_C), rel);
            }
            0x10 => {
                let rel = self.fetch_u8() as i8;
                return self.branch(!self.flag(FLAG_N), rel);
            }
            0x30 => {
                let rel = self.fetch_u8() as i8;
                return self.branch(self.flag(FLAG_N), rel);
            }
            0x2F => {
                let rel = self.fetch_u8() as i8;
                self.pc = self.pc.wrapping_add(rel as i16 as u16);
                return 4;
            }
            0x3F => {
                let target = self.fetch_u16();
                let pc = self.pc;
                self.push_u16(pc);
                self.pc = target;
                return 8;
            }
            0x6F => {
                self.pc = self.pop_u16();
                return 5;
            }
            0x5F => {
                self.pc = self.fetch_u16();
                return 3;
            }
            0x68 => {
                let imm = self.fetch_u8();
                self.cmp_u8(self.a, imm);
                return 2;
            }
            0x64 => {
                let off = self.fetch_u8();
                let val = self.read(self.dp(off));
                self.cmp_u8(self.a, val);
                return 3;
            }
            0xFE => {
                let rel = self.fetch_u8() as i8;
                self.y = self.y.wrapping_sub(1);
                return if self.y != 0 {
                    self.pc = self.pc.wrapping_add(rel as i16 as u16);
                    6
                } else {
                    4
                };
            }
            _ => {}
        }

        let col = opcode & 0x0F;

        match col {
            0x00 => self.exec_col0(opcode),
            0x01 => {
                let n = u16::from(opcode >> 4);
                let pc = self.pc;
                self.push_u16(pc);
                self.pc = self.read_u16_abs(0xFFDE - 2 * n);
                8
            }
            0x02 => {
                let bit = opcode >> 5;
                let dp_off = self.fetch_u8();
                let addr = self.dp(dp_off);
                let val = self.read(addr);
                let mask = 1u8 << bit;
                let next = if (opcode & 0x10) == 0 {
                    val | mask
                } else {
                    val & !mask
                };
                self.write(addr, next);
                4
            }
            0x03 => {
                let bit = opcode >> 5;
                let dp_off = self.fetch_u8();
                let rel = self.fetch_u8() as i8;
                let val = self.read(self.dp(dp_off));
                let is_set = (val & (1u8 << bit)) != 0;
                let want_set = (opcode & 0x10) == 0;
                if is_set == want_set {
                    self.pc = self.pc.wrapping_add(rel as i16 as u16);
                    7
                } else {
                    5
                }
            }
            0x04..=0x09 => self.exec_alu_or_mov_cols(opcode),
            0x0A => self.exec_col_a(opcode),
            0x0B => self.exec_col_b(opcode),
            0x0C => self.exec_col_c(opcode),
            0x0D => self.exec_col_d(opcode),
            0x0E => self.exec_col_e(opcode),
            0x0F => self.exec_col_f(opcode),
            _ => unreachable!(),
        }
    }

    fn exec_col0(&mut self, opcode: u8) -> u32 {
        match opcode {
            0x00 => 2, // NOP
            0x20 => {
                self.set_flag(FLAG_P, false);
                2
            }
            0x40 => {
                self.set_flag(FLAG_P, true);
                2
            }
            0x60 => {
                self.set_flag(FLAG_C, false);
                2
            }
            0x80 => {
                self.set_flag(FLAG_C, true);
                2
            }
            0xA0 => {
                self.set_flag(FLAG_I, true);
                3
            }
            0xC0 => {
                self.set_flag(FLAG_I, false);
                3
            }
            0xE0 => {
                self.set_flag(FLAG_V, false);
                self.set_flag(FLAG_H, false);
                2
            }
            0x10 | 0x30 | 0x50 | 0x70 | 0x90 | 0xB0 | 0xD0 | 0xF0 => {
                let rel = self.fetch_u8() as i8;
                let cond = match opcode {
                    0x10 => !self.flag(FLAG_N),
                    0x30 => self.flag(FLAG_N),
                    0x50 => !self.flag(FLAG_V),
                    0x70 => self.flag(FLAG_V),
                    0x90 => !self.flag(FLAG_C),
                    0xB0 => self.flag(FLAG_C),
                    0xD0 => !self.flag(FLAG_Z),
                    0xF0 => self.flag(FLAG_Z),
                    _ => unreachable!(),
                };
                self.branch(cond, rel)
            }
            _ => unreachable!(),
        }
    }

    fn exec_col_a(&mut self, opcode: u8) -> u32 {
        match opcode {
            0x0A | 0x2A | 0x4A | 0x6A | 0x8A | 0xAA | 0xCA | 0xEA => {
                let word = self.fetch_u16();
                let addr = word & 0x1FFF;
                let mask = 1u8 << (word >> 13);
                match opcode {
                    0x0A => {
                        let bit_on = (self.read(addr) & mask) != 0;
                        self.set_flag(FLAG_C, self.flag(FLAG_C) || bit_on);
                        5
                    }
                    0x2A => {
                        let bit_on = (self.read(addr) & mask) == 0;
                        self.set_flag(FLAG_C, self.flag(FLAG_C) || bit_on);
                        5
                    }
                    0x4A => {
                        let bit_on = (self.read(addr) & mask) != 0;
                        self.set_flag(FLAG_C, self.flag(FLAG_C) && bit_on);
                        4
                    }
                    0x6A => {
                        let bit_on = (self.read(addr) & mask) == 0;
                        self.set_flag(FLAG_C, self.flag(FLAG_C) && bit_on);
                        4
                    }
                    0x8A => {
                        let bit_on = (self.read(addr) & mask) != 0;
                        self.set_flag(FLAG_C, self.flag(FLAG_C) ^ bit_on);
                        5
                    }
                    0xAA => {
                        let bit_on = (self.read(addr) & mask) != 0;
                        self.set_flag(FLAG_C, bit_on);
                        4
                    }
                    0xCA => {
                        let val = self.read(addr);
                        let next = if self.flag(FLAG_C) {
                            val | mask
                        } else {
                            val & !mask
                        };
                        self.write(addr, next);
                        6
                    }
                    0xEA => {
                        let val = self.read(addr);
                        self.write(addr, val ^ mask);
                        5
                    }
                    _ => unreachable!(),
                }
            }
            0x1A => {
                let off = self.fetch_u8();
                let val = self.read_u16_dp(off).wrapping_sub(1);
                self.write_u16_dp(off, val);
                self.set_nz16(val);
                6
            }
            0x3A => {
                let off = self.fetch_u8();
                let val = self.read_u16_dp(off).wrapping_add(1);
                self.write_u16_dp(off, val);
                self.set_nz16(val);
                6
            }
            0x5A => {
                let off = self.fetch_u8();
                let rhs = self.read_u16_dp(off);
                let ya = self.ya();
                let diff = ya.wrapping_sub(rhs);
                self.set_flag(FLAG_C, ya >= rhs);
                self.set_nz16(diff);
                4
            }
            0x7A => {
                let off = self.fetch_u8();
                let rhs = self.read_u16_dp(off);
                let ya = self.addw(self.ya(), rhs);
                self.set_ya(ya);
                5
            }
            0x9A => {
                let off = self.fetch_u8();
                let rhs = self.read_u16_dp(off);
                let ya = self.subw(self.ya(), rhs);
                self.set_ya(ya);
                5
            }
            0xBA => {
                let off = self.fetch_u8();
                let val = self.read_u16_dp(off);
                self.set_ya(val);
                self.set_nz16(val);
                5
            }
            0xDA => {
                let off = self.fetch_u8();
                let ya = self.ya();
                self.write_u16_dp(off, ya);
                5
            }
            0xFA => {
                let src_off = self.fetch_u8();
                let dst_off = self.fetch_u8();
                let val = self.read(self.dp(src_off));
                let dst_addr = self.dp(dst_off);
                self.write_no_dummy_read(dst_addr, val);
                5
            }
            _ => unreachable!(),
        }
    }

    fn exec_col_b(&mut self, opcode: u8) -> u32 {
        match opcode {
            0xCB => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, self.y);
                4
            }
            0xDB => {
                let off = self.fetch_u8().wrapping_add(self.x);
                let addr = self.dp(off);
                self.write(addr, self.y);
                5
            }
            0xEB => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.y = self.read(addr);
                self.set_nz(self.y);
                3
            }
            0xFB => {
                let off = self.fetch_u8().wrapping_add(self.x);
                let addr = self.dp(off);
                self.y = self.read(addr);
                self.set_nz(self.y);
                4
            }
            _ => {
                let op = rmw_op_from_opcode(opcode);
                let odd = (opcode & 0x10) != 0;
                let off = self.fetch_u8();
                let addr = if odd {
                    self.dp(off.wrapping_add(self.x))
                } else {
                    self.dp(off)
                };
                let val = self.read(addr);
                let res = self.eval_rmw(op, val);
                self.write(addr, res);
                if odd { 5 } else { 4 }
            }
        }
    }

    fn exec_col_c(&mut self, opcode: u8) -> u32 {
        match opcode {
            0xCC => {
                let addr = self.fetch_u16();
                self.write(addr, self.y);
                5
            }
            0xDC => {
                self.y = self.y.wrapping_sub(1);
                self.set_nz(self.y);
                2
            }
            0xEC => {
                let addr = self.fetch_u16();
                self.y = self.read(addr);
                self.set_nz(self.y);
                4
            }
            0xFC => {
                self.y = self.y.wrapping_add(1);
                self.set_nz(self.y);
                2
            }
            _ => {
                let op = rmw_op_from_opcode(opcode);
                if (opcode & 0x10) == 0 {
                    let addr = self.fetch_u16();
                    let val = self.read(addr);
                    let res = self.eval_rmw(op, val);
                    self.write(addr, res);
                    5
                } else {
                    self.a = self.eval_rmw(op, self.a);
                    2
                }
            }
        }
    }

    fn exec_col_d(&mut self, opcode: u8) -> u32 {
        match opcode {
            0x0D => {
                self.push_u8(self.psw);
                4
            }
            0x1D => {
                self.x = self.x.wrapping_sub(1);
                self.set_nz(self.x);
                2
            }
            0x2D => {
                self.push_u8(self.a);
                4
            }
            0x3D => {
                self.x = self.x.wrapping_add(1);
                self.set_nz(self.x);
                2
            }
            0x4D => {
                self.push_u8(self.x);
                4
            }
            0x5D => {
                self.x = self.a;
                self.set_nz(self.x);
                2
            }
            0x6D => {
                self.push_u8(self.y);
                4
            }
            0x7D => {
                self.a = self.x;
                self.set_nz(self.a);
                2
            }
            0x8D => {
                self.y = self.fetch_u8();
                self.set_nz(self.y);
                2
            }
            0x9D => {
                self.x = self.sp;
                self.set_nz(self.x);
                2
            }
            0xAD => {
                let imm = self.fetch_u8();
                self.cmp_u8(self.y, imm);
                2
            }
            0xBD => {
                self.sp = self.x;
                2
            }
            0xCD => {
                self.x = self.fetch_u8();
                self.set_nz(self.x);
                2
            }
            0xDD => {
                self.a = self.y;
                self.set_nz(self.a);
                2
            }
            0xED => {
                let next_c = !self.flag(FLAG_C);
                self.set_flag(FLAG_C, next_c);
                3
            }
            0xFD => {
                self.y = self.a;
                self.set_nz(self.y);
                2
            }
            _ => unreachable!(),
        }
    }

    fn exec_col_e(&mut self, opcode: u8) -> u32 {
        match opcode {
            0x0E => {
                let addr = self.fetch_u16();
                let val = self.read(addr);
                let diff = self.a.wrapping_sub(val);
                self.set_nz(diff);
                self.write(addr, val | self.a);
                6
            }
            0x1E => {
                let addr = self.fetch_u16();
                let val = self.read(addr);
                self.cmp_u8(self.x, val);
                4
            }
            0x2E => {
                let off = self.fetch_u8();
                let rel = self.fetch_u8() as i8;
                let val = self.read(self.dp(off));
                if self.a != val {
                    self.pc = self.pc.wrapping_add(rel as i16 as u16);
                    7
                } else {
                    5
                }
            }
            0x3E => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                let val = self.read(addr);
                self.cmp_u8(self.x, val);
                3
            }
            0x4E => {
                let addr = self.fetch_u16();
                let val = self.read(addr);
                let diff = self.a.wrapping_sub(val);
                self.set_nz(diff);
                self.write(addr, val & !self.a);
                6
            }
            0x5E => {
                let addr = self.fetch_u16();
                let val = self.read(addr);
                self.cmp_u8(self.y, val);
                4
            }
            0x6E => {
                let off = self.fetch_u8();
                let rel = self.fetch_u8() as i8;
                let addr = self.dp(off);
                let val = self.read(addr).wrapping_sub(1);
                self.write(addr, val);
                if val != 0 {
                    self.pc = self.pc.wrapping_add(rel as i16 as u16);
                    7
                } else {
                    5
                }
            }
            0x7E => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                let val = self.read(addr);
                self.cmp_u8(self.y, val);
                3
            }
            0x8E => {
                self.psw = self.pop_u8();
                4
            }
            0x9E => {
                self.div_ya_x();
                12
            }
            0xAE => {
                self.a = self.pop_u8();
                4
            }
            0xBE => {
                if !self.flag(FLAG_C) || self.a > 0x99 {
                    self.a = self.a.wrapping_sub(0x60);
                    self.set_flag(FLAG_C, false);
                }
                if !self.flag(FLAG_H) || (self.a & 0x0F) > 0x09 {
                    self.a = self.a.wrapping_sub(0x06);
                }
                self.set_nz(self.a);
                3
            }
            0xCE => {
                self.x = self.pop_u8();
                4
            }
            0xDE => {
                let off = self.fetch_u8().wrapping_add(self.x);
                let rel = self.fetch_u8() as i8;
                let val = self.read(self.dp(off));
                if self.a != val {
                    self.pc = self.pc.wrapping_add(rel as i16 as u16);
                    8
                } else {
                    6
                }
            }
            0xEE => {
                self.y = self.pop_u8();
                4
            }
            0xFE => {
                let rel = self.fetch_u8() as i8;
                self.y = self.y.wrapping_sub(1);
                if self.y != 0 {
                    self.pc = self.pc.wrapping_add(rel as i16 as u16);
                    6
                } else {
                    4
                }
            }
            _ => unreachable!(),
        }
    }

    fn exec_col_f(&mut self, opcode: u8) -> u32 {
        match opcode {
            0x0F => {
                let pc = self.pc;
                self.push_u16(pc);
                self.push_u8(self.psw);
                self.set_flag(FLAG_I, false);
                self.set_flag(FLAG_B, true);
                self.pc = self.read_u16_abs(0xFFDE);
                8
            }
            0x1F => {
                let ptr = self.fetch_u16().wrapping_add(u16::from(self.x));
                self.pc = self.read_u16_abs(ptr);
                6
            }
            0x2F => {
                let rel = self.fetch_u8() as i8;
                self.pc = self.pc.wrapping_add(rel as i16 as u16);
                4
            }
            0x3F => {
                let target = self.fetch_u16();
                let pc = self.pc;
                self.push_u16(pc);
                self.pc = target;
                8
            }
            0x4F => {
                let upage = self.fetch_u8();
                let pc = self.pc;
                self.push_u16(pc);
                self.pc = 0xFF00 | u16::from(upage);
                6
            }
            0x5F => {
                self.pc = self.fetch_u16();
                3
            }
            0x6F => {
                self.pc = self.pop_u16();
                5
            }
            0x7F => {
                self.psw = self.pop_u8();
                self.pc = self.pop_u16();
                6
            }
            0x8F => {
                let imm = self.fetch_u8();
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, imm);
                5
            }
            0x9F => {
                self.a = self.a.rotate_left(4);
                self.set_nz(self.a);
                5
            }
            0xAF => {
                let addr = self.dp(self.x);
                self.write_no_dummy_read(addr, self.a);
                self.x = self.x.wrapping_add(1);
                4
            }
            0xBF => {
                let addr = self.dp(self.x);
                self.a = self.read(addr);
                self.x = self.x.wrapping_add(1);
                self.set_nz(self.a);
                4
            }
            0xCF => {
                let ya = u16::from(self.y) * u16::from(self.a);
                self.a = ya as u8;
                self.y = (ya >> 8) as u8;
                self.set_nz(self.y);
                9
            }
            0xDF => {
                if self.flag(FLAG_C) || self.a > 0x99 {
                    self.a = self.a.wrapping_add(0x60);
                    self.set_flag(FLAG_C, true);
                }
                if self.flag(FLAG_H) || (self.a & 0x0F) > 0x09 {
                    self.a = self.a.wrapping_add(0x06);
                }
                self.set_nz(self.a);
                3
            }
            0xEF | 0xFF => {
                self.stopped = true;
                3
            }
            _ => unreachable!(),
        }
    }
}

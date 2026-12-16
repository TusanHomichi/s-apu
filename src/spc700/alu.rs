use super::{FLAG_C, FLAG_H, FLAG_V, Spc700};

#[derive(Clone, Copy)]
pub(super) enum AluOp {
    Or,
    And,
    Eor,
    Cmp,
    Adc,
    Sbc,
}

#[derive(Clone, Copy)]
pub(super) enum RmwOp {
    Asl,
    Rol,
    Lsr,
    Ror,
    Dec,
    Inc,
}

impl Spc700 {
    pub(super) fn exec_alu_or_mov_cols(&mut self, opcode: u8) -> u32 {
        if opcode < 0xC0 {
            let op = match opcode >> 5 {
                0 => AluOp::Or,
                1 => AluOp::And,
                2 => AluOp::Eor,
                3 => AluOp::Cmp,
                4 => AluOp::Adc,
                5 => AluOp::Sbc,
                _ => unreachable!(),
            };
            let odd = (opcode & 0x10) != 0;
            match opcode & 0x0F {
                0x04 => {
                    let dp_off = self.fetch_u8();
                    let addr = if odd {
                        self.dp(dp_off.wrapping_add(self.x))
                    } else {
                        self.dp(dp_off)
                    };
                    let val = self.read(addr);
                    if let Some(res) = self.eval_alu(op, self.a, val) {
                        self.a = res;
                    }
                    if odd { 4 } else { 3 }
                }
                0x05 => {
                    let base = self.fetch_u16();
                    let addr = if odd {
                        base.wrapping_add(u16::from(self.x))
                    } else {
                        base
                    };
                    let val = self.read(addr);
                    if let Some(res) = self.eval_alu(op, self.a, val) {
                        self.a = res;
                    }
                    if odd { 5 } else { 4 }
                }
                0x06 => {
                    let addr = if odd {
                        self.fetch_u16().wrapping_add(u16::from(self.y))
                    } else {
                        self.dp(self.x)
                    };
                    let val = self.read(addr);
                    if let Some(res) = self.eval_alu(op, self.a, val) {
                        self.a = res;
                    }
                    if odd { 5 } else { 3 }
                }
                0x07 => {
                    let dp_off = self.fetch_u8();
                    let addr = if odd {
                        self.read_u16_dp(dp_off).wrapping_add(u16::from(self.y))
                    } else {
                        self.read_u16_dp(dp_off.wrapping_add(self.x))
                    };
                    let val = self.read(addr);
                    if let Some(res) = self.eval_alu(op, self.a, val) {
                        self.a = res;
                    }
                    6
                }
                0x08 => {
                    let imm = self.fetch_u8();
                    if odd {
                        let dp_off = self.fetch_u8();
                        let dst_addr = self.dp(dp_off);
                        let dst = self.read(dst_addr);
                        if let Some(res) = self.eval_alu(op, dst, imm) {
                            self.write(dst_addr, res);
                            5
                        } else {
                            4
                        }
                    } else {
                        if let Some(res) = self.eval_alu(op, self.a, imm) {
                            self.a = res;
                        }
                        2
                    }
                }
                0x09 => {
                    if odd {
                        let y_addr = self.dp(self.y);
                        let rhs = self.read(y_addr);
                        let x_addr = self.dp(self.x);
                        let lhs = self.read(x_addr);
                        if let Some(res) = self.eval_alu(op, lhs, rhs) {
                            self.write(x_addr, res);
                        }
                        5
                    } else {
                        // SPC700 operand order: source dp first, destination dp second.
                        let src_off = self.fetch_u8();
                        let dst_off = self.fetch_u8();
                        let rhs = self.read(self.dp(src_off));
                        let dst_addr = self.dp(dst_off);
                        let lhs = self.read(dst_addr);
                        if let Some(res) = self.eval_alu(op, lhs, rhs) {
                            self.write(dst_addr, res);
                            6
                        } else {
                            5
                        }
                    }
                }
                _ => unreachable!(),
            }
        } else {
            self.exec_high_mov(opcode)
        }
    }

    fn exec_high_mov(&mut self, opcode: u8) -> u32 {
        match opcode {
            0xC4 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, self.a);
                4
            }
            0xD4 => {
                let off = self.fetch_u8().wrapping_add(self.x);
                let addr = self.dp(off);
                self.write(addr, self.a);
                5
            }
            0xE4 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.a = self.read(addr);
                self.set_nz(self.a);
                3
            }
            0xF4 => {
                let off = self.fetch_u8().wrapping_add(self.x);
                let addr = self.dp(off);
                self.a = self.read(addr);
                self.set_nz(self.a);
                4
            }
            0xC5 => {
                let addr = self.fetch_u16();
                self.write(addr, self.a);
                5
            }
            0xD5 => {
                let addr = self.fetch_u16().wrapping_add(u16::from(self.x));
                self.write(addr, self.a);
                6
            }
            0xE5 => {
                let addr = self.fetch_u16();
                self.a = self.read(addr);
                self.set_nz(self.a);
                4
            }
            0xF5 => {
                let addr = self.fetch_u16().wrapping_add(u16::from(self.x));
                self.a = self.read(addr);
                self.set_nz(self.a);
                5
            }
            0xC6 => {
                let addr = self.dp(self.x);
                self.write(addr, self.a);
                4
            }
            0xD6 => {
                let addr = self.fetch_u16().wrapping_add(u16::from(self.y));
                self.write(addr, self.a);
                6
            }
            0xE6 => {
                let addr = self.dp(self.x);
                self.a = self.read(addr);
                self.set_nz(self.a);
                3
            }
            0xF6 => {
                let addr = self.fetch_u16().wrapping_add(u16::from(self.y));
                self.a = self.read(addr);
                self.set_nz(self.a);
                5
            }
            0xC7 => {
                let off = self.fetch_u8().wrapping_add(self.x);
                let addr = self.read_u16_dp(off);
                self.write(addr, self.a);
                7
            }
            0xD7 => {
                let off = self.fetch_u8();
                let addr = self.read_u16_dp(off).wrapping_add(u16::from(self.y));
                self.write(addr, self.a);
                7
            }
            0xE7 => {
                let off = self.fetch_u8().wrapping_add(self.x);
                let addr = self.read_u16_dp(off);
                self.a = self.read(addr);
                self.set_nz(self.a);
                6
            }
            0xF7 => {
                let off = self.fetch_u8();
                let addr = self.read_u16_dp(off).wrapping_add(u16::from(self.y));
                self.a = self.read(addr);
                self.set_nz(self.a);
                6
            }
            0xC8 => {
                let imm = self.fetch_u8();
                self.cmp_u8(self.x, imm);
                2
            }
            0xD8 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.write(addr, self.x);
                4
            }
            0xE8 => {
                self.a = self.fetch_u8();
                self.set_nz(self.a);
                2
            }
            0xF8 => {
                let off = self.fetch_u8();
                let addr = self.dp(off);
                self.x = self.read(addr);
                self.set_nz(self.x);
                3
            }
            0xC9 => {
                let addr = self.fetch_u16();
                self.write(addr, self.x);
                5
            }
            0xD9 => {
                let off = self.fetch_u8().wrapping_add(self.y);
                let addr = self.dp(off);
                self.write(addr, self.x);
                5
            }
            0xE9 => {
                let addr = self.fetch_u16();
                self.x = self.read(addr);
                self.set_nz(self.x);
                4
            }
            0xF9 => {
                let off = self.fetch_u8().wrapping_add(self.y);
                let addr = self.dp(off);
                self.x = self.read(addr);
                self.set_nz(self.x);
                4
            }
            _ => unreachable!(),
        }
    }

    pub(super) fn eval_alu(&mut self, op: AluOp, lhs: u8, rhs: u8) -> Option<u8> {
        match op {
            AluOp::Or => {
                let r = lhs | rhs;
                self.set_nz(r);
                Some(r)
            }
            AluOp::And => {
                let r = lhs & rhs;
                self.set_nz(r);
                Some(r)
            }
            AluOp::Eor => {
                let r = lhs ^ rhs;
                self.set_nz(r);
                Some(r)
            }
            AluOp::Cmp => {
                self.cmp_u8(lhs, rhs);
                None
            }
            AluOp::Adc => Some(self.adc_u8(lhs, rhs)),
            AluOp::Sbc => Some(self.adc_u8(lhs, !rhs)),
        }
    }

    pub(super) fn eval_rmw(&mut self, op: RmwOp, val: u8) -> u8 {
        let res = match op {
            RmwOp::Asl => {
                self.set_flag(FLAG_C, (val & 0x80) != 0);
                val << 1
            }
            RmwOp::Rol => {
                let c = u8::from(self.flag(FLAG_C));
                self.set_flag(FLAG_C, (val & 0x80) != 0);
                (val << 1) | c
            }
            RmwOp::Lsr => {
                self.set_flag(FLAG_C, (val & 0x01) != 0);
                val >> 1
            }
            RmwOp::Ror => {
                let c = if self.flag(FLAG_C) { 0x80 } else { 0 };
                self.set_flag(FLAG_C, (val & 0x01) != 0);
                (val >> 1) | c
            }
            RmwOp::Dec => val.wrapping_sub(1),
            RmwOp::Inc => val.wrapping_add(1),
        };
        self.set_nz(res);
        res
    }

    pub(super) fn cmp_u8(&mut self, lhs: u8, rhs: u8) {
        self.set_flag(FLAG_C, lhs >= rhs);
        self.set_nz(lhs.wrapping_sub(rhs));
    }

    pub(super) fn adc_u8(&mut self, lhs: u8, rhs: u8) -> u8 {
        let carry = u16::from(self.flag(FLAG_C));
        let sum = u16::from(lhs) + u16::from(rhs) + carry;
        let res = sum as u8;
        self.set_flag(FLAG_C, sum > 0xFF);
        self.set_flag(FLAG_H, ((lhs & 0x0F) + (rhs & 0x0F) + (carry as u8)) > 0x0F);
        self.set_flag(FLAG_V, ((!(lhs ^ rhs) & (lhs ^ res)) & 0x80) != 0);
        self.set_nz(res);
        res
    }

    #[inline]
    pub(super) fn ya(&self) -> u16 {
        (u16::from(self.y) << 8) | u16::from(self.a)
    }

    #[inline]
    pub(super) fn set_ya(&mut self, val: u16) {
        self.a = val as u8;
        self.y = (val >> 8) as u8;
    }

    pub(super) fn addw(&mut self, lhs: u16, rhs: u16) -> u16 {
        self.set_flag(FLAG_C, false);
        let lo = self.adc_u8(lhs as u8, rhs as u8);
        let hi = self.adc_u8((lhs >> 8) as u8, (rhs >> 8) as u8);
        let res = u16::from_le_bytes([lo, hi]);
        self.set_nz16(res);
        res
    }

    pub(super) fn subw(&mut self, lhs: u16, rhs: u16) -> u16 {
        self.set_flag(FLAG_C, true);
        let inv = !rhs;
        let lo = self.adc_u8(lhs as u8, inv as u8);
        let hi = self.adc_u8((lhs >> 8) as u8, (inv >> 8) as u8);
        let res = u16::from_le_bytes([lo, hi]);
        self.set_nz16(res);
        res
    }

    pub(super) fn div_ya_x(&mut self) {
        self.set_flag(FLAG_H, (self.y & 0x0F) >= (self.x & 0x0F));
        self.set_flag(FLAG_V, self.y >= self.x);
        let mut yva = (u32::from(self.y) << 8) | u32::from(self.a);
        let x_shift = u32::from(self.x) << 9;
        for _ in 0..9 {
            yva <<= 1;
            if (yva & 0x2_0000) != 0 {
                yva = (yva & 0x1_FFFF) | 1;
            }
            if yva >= x_shift {
                yva ^= 1;
            }
            if (yva & 1) != 0 {
                yva = yva.wrapping_sub(x_shift) & 0x1_FFFF;
            }
        }
        self.a = (yva & 0xFF) as u8;
        self.y = ((yva >> 9) & 0xFF) as u8;
        self.set_nz(self.a);
    }
}

pub(super) fn rmw_op_from_opcode(opcode: u8) -> RmwOp {
    match opcode >> 5 {
        0 => RmwOp::Asl,
        1 => RmwOp::Rol,
        2 => RmwOp::Lsr,
        3 => RmwOp::Ror,
        4 => RmwOp::Dec,
        5 => RmwOp::Inc,
        _ => unreachable!(),
    }
}

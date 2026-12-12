//! A minimal AVR assembler for writing test programs without a toolchain.
//!
//! Jump and branch methods take absolute word addresses, usually obtained
//! from [`Asm::here`].

pub const X: u16 = 0xC;
pub const X_INC: u16 = 0xD;
pub const X_DEC: u16 = 0xE;
pub const Y_INC: u16 = 0x9;
pub const Y_DEC: u16 = 0xA;
pub const Z_INC: u16 = 0x1;
pub const Z_DEC: u16 = 0x2;

#[derive(Default)]
pub struct Asm {
    pub words: Vec<u16>,
}

fn two_reg(base: u16, d: u16, r: u16) -> u16 {
    assert!(d < 32 && r < 32);
    base | ((r & 0x10) << 5) | (d << 4) | (r & 0x0F)
}

fn reg_imm(base: u16, d: u16, k: u8) -> u16 {
    assert!((16..32).contains(&d));
    let k = u16::from(k);
    base | ((k & 0xF0) << 4) | ((d - 16) << 4) | (k & 0x0F)
}

fn one_reg(base: u16, d: u16) -> u16 {
    assert!(d < 32);
    base | (d << 4)
}

fn displacement(base: u16, d: u16, q: u16) -> u16 {
    assert!(d < 32 && q < 64);
    base | ((q & 0x20) << 8) | ((q & 0x18) << 7) | (q & 0x07) | (d << 4)
}

impl Asm {
    pub fn new() -> Self {
        Self::default()
    }

    /// Word address of the next instruction.
    pub fn here(&self) -> u16 {
        self.words.len() as u16
    }

    pub fn word(&mut self, word: u16) -> &mut Self {
        self.words.push(word);
        self
    }

    fn offset(&self, target: u16, bits: u32) -> u16 {
        let offset = i32::from(target) - i32::from(self.here()) - 1;
        let limit = 1i32 << (bits - 1);
        assert!((-limit..limit).contains(&offset), "jump target out of range");
        (offset as u16) & ((1 << bits) - 1)
    }

    pub fn nop(&mut self) -> &mut Self {
        self.word(0x0000)
    }
    pub fn movw(&mut self, d: u16, r: u16) -> &mut Self {
        assert!(d.is_multiple_of(2) && r.is_multiple_of(2));
        self.word(0x0100 | ((d / 2) << 4) | (r / 2))
    }
    pub fn muls(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(0x0200 | ((d - 16) << 4) | (r - 16))
    }
    pub fn mulsu(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(0x0300 | ((d - 16) << 4) | (r - 16))
    }
    pub fn fmul(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(0x0308 | ((d - 16) << 4) | (r - 16))
    }
    pub fn fmuls(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(0x0380 | ((d - 16) << 4) | (r - 16))
    }
    pub fn fmulsu(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(0x0388 | ((d - 16) << 4) | (r - 16))
    }
    pub fn cpc(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x0400, d, r))
    }
    pub fn sbc(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x0800, d, r))
    }
    pub fn add(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x0C00, d, r))
    }
    pub fn cpse(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x1000, d, r))
    }
    pub fn cp(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x1400, d, r))
    }
    pub fn sub(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x1800, d, r))
    }
    pub fn adc(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x1C00, d, r))
    }
    pub fn and(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x2000, d, r))
    }
    pub fn eor(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x2400, d, r))
    }
    pub fn or(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x2800, d, r))
    }
    pub fn mov(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x2C00, d, r))
    }
    pub fn mul(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x9C00, d, r))
    }

    pub fn cpi(&mut self, d: u16, k: u8) -> &mut Self {
        self.word(reg_imm(0x3000, d, k))
    }
    pub fn sbci(&mut self, d: u16, k: u8) -> &mut Self {
        self.word(reg_imm(0x4000, d, k))
    }
    pub fn subi(&mut self, d: u16, k: u8) -> &mut Self {
        self.word(reg_imm(0x5000, d, k))
    }
    pub fn ori(&mut self, d: u16, k: u8) -> &mut Self {
        self.word(reg_imm(0x6000, d, k))
    }
    pub fn andi(&mut self, d: u16, k: u8) -> &mut Self {
        self.word(reg_imm(0x7000, d, k))
    }
    pub fn ldi(&mut self, d: u16, k: u8) -> &mut Self {
        self.word(reg_imm(0xE000, d, k))
    }

    pub fn com(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9400, d))
    }
    pub fn neg(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9401, d))
    }
    pub fn swap(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9402, d))
    }
    pub fn inc(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9403, d))
    }
    pub fn asr(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9405, d))
    }
    pub fn lsr(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9406, d))
    }
    pub fn ror(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9407, d))
    }
    pub fn dec(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x940A, d))
    }
    pub fn push(&mut self, r: u16) -> &mut Self {
        self.word(one_reg(0x920F, r))
    }
    pub fn pop(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x900F, d))
    }

    /// LD through X, Y or Z with post-increment or pre-decrement.
    pub fn ld(&mut self, d: u16, mode: u16) -> &mut Self {
        self.word(one_reg(0x9000 | mode, d))
    }
    pub fn st(&mut self, mode: u16, r: u16) -> &mut Self {
        self.word(one_reg(0x9200 | mode, r))
    }
    pub fn ldd_y(&mut self, d: u16, q: u16) -> &mut Self {
        self.word(displacement(0x8008, d, q))
    }
    pub fn ldd_z(&mut self, d: u16, q: u16) -> &mut Self {
        self.word(displacement(0x8000, d, q))
    }
    pub fn std_y(&mut self, q: u16, r: u16) -> &mut Self {
        self.word(displacement(0x8208, r, q))
    }
    pub fn std_z(&mut self, q: u16, r: u16) -> &mut Self {
        self.word(displacement(0x8200, r, q))
    }
    pub fn lds(&mut self, d: u16, addr: u16) -> &mut Self {
        self.word(one_reg(0x9000, d)).word(addr)
    }
    pub fn sts(&mut self, addr: u16, r: u16) -> &mut Self {
        self.word(one_reg(0x9200, r)).word(addr)
    }
    pub fn lpm_r0(&mut self) -> &mut Self {
        self.word(0x95C8)
    }
    pub fn lpm(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9004, d))
    }
    pub fn lpm_inc(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x9005, d))
    }

    pub fn adiw(&mut self, d: u16, k: u16) -> &mut Self {
        assert!([24, 26, 28, 30].contains(&d) && k < 64);
        self.word(0x9600 | ((k & 0x30) << 2) | (((d - 24) / 2) << 4) | (k & 0x0F))
    }
    pub fn sbiw(&mut self, d: u16, k: u16) -> &mut Self {
        assert!([24, 26, 28, 30].contains(&d) && k < 64);
        self.word(0x9700 | ((k & 0x30) << 2) | (((d - 24) / 2) << 4) | (k & 0x0F))
    }

    pub fn input(&mut self, d: u16, io: u16) -> &mut Self {
        assert!(io < 64);
        self.word(0xB000 | ((io & 0x30) << 5) | (d << 4) | (io & 0x0F))
    }
    pub fn out(&mut self, io: u16, r: u16) -> &mut Self {
        assert!(io < 64);
        self.word(0xB800 | ((io & 0x30) << 5) | (r << 4) | (io & 0x0F))
    }
    pub fn cbi(&mut self, io: u16, bit: u16) -> &mut Self {
        self.word(0x9800 | (io << 3) | bit)
    }
    pub fn sbic(&mut self, io: u16, bit: u16) -> &mut Self {
        self.word(0x9900 | (io << 3) | bit)
    }
    pub fn sbi(&mut self, io: u16, bit: u16) -> &mut Self {
        self.word(0x9A00 | (io << 3) | bit)
    }
    pub fn sbis(&mut self, io: u16, bit: u16) -> &mut Self {
        self.word(0x9B00 | (io << 3) | bit)
    }

    pub fn bld(&mut self, d: u16, bit: u16) -> &mut Self {
        self.word(0xF800 | (d << 4) | bit)
    }
    pub fn bst(&mut self, d: u16, bit: u16) -> &mut Self {
        self.word(0xFA00 | (d << 4) | bit)
    }
    pub fn sbrc(&mut self, r: u16, bit: u16) -> &mut Self {
        self.word(0xFC00 | (r << 4) | bit)
    }
    pub fn sbrs(&mut self, r: u16, bit: u16) -> &mut Self {
        self.word(0xFE00 | (r << 4) | bit)
    }

    pub fn bset(&mut self, flag_bit: u16) -> &mut Self {
        self.word(0x9408 | (flag_bit << 4))
    }
    pub fn bclr(&mut self, flag_bit: u16) -> &mut Self {
        self.word(0x9488 | (flag_bit << 4))
    }
    pub fn sei(&mut self) -> &mut Self {
        self.bset(7)
    }
    pub fn cli(&mut self) -> &mut Self {
        self.bclr(7)
    }

    pub fn rjmp(&mut self, target: u16) -> &mut Self {
        let k = self.offset(target, 12);
        self.word(0xC000 | k)
    }
    pub fn rcall(&mut self, target: u16) -> &mut Self {
        let k = self.offset(target, 12);
        self.word(0xD000 | k)
    }
    /// Branch if the given SREG bit is set.
    pub fn brbs(&mut self, flag_bit: u16, target: u16) -> &mut Self {
        let k = self.offset(target, 7);
        self.word(0xF000 | (k << 3) | flag_bit)
    }
    /// Branch if the given SREG bit is clear.
    pub fn brbc(&mut self, flag_bit: u16, target: u16) -> &mut Self {
        let k = self.offset(target, 7);
        self.word(0xF400 | (k << 3) | flag_bit)
    }
    pub fn breq(&mut self, target: u16) -> &mut Self {
        self.brbs(1, target)
    }
    pub fn brne(&mut self, target: u16) -> &mut Self {
        self.brbc(1, target)
    }
    pub fn jmp(&mut self, target: u16) -> &mut Self {
        self.word(0x940C).word(target)
    }
    pub fn call(&mut self, target: u16) -> &mut Self {
        self.word(0x940E).word(target)
    }
    pub fn ijmp(&mut self) -> &mut Self {
        self.word(0x9409)
    }
    pub fn icall(&mut self) -> &mut Self {
        self.word(0x9509)
    }
    pub fn ret(&mut self) -> &mut Self {
        self.word(0x9508)
    }
    pub fn reti(&mut self) -> &mut Self {
        self.word(0x9518)
    }

    /// Jump-to-self, which the machine reports as a halt.
    pub fn halt(&mut self) -> &mut Self {
        let here = self.here();
        self.rjmp(here)
    }
}

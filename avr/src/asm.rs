//! A minimal AVR assembler for test programs that are generated, such as
//! one per setting of a register. Fixed programs use `microsim_asm::avr_asm!`.
//!
//! Jump and branch methods take absolute word addresses, usually obtained
//! from [`Asm::here`].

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
    pub fn eor(&mut self, d: u16, r: u16) -> &mut Self {
        self.word(two_reg(0x2400, d, r))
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
    pub fn ldi(&mut self, d: u16, k: u8) -> &mut Self {
        self.word(reg_imm(0xE000, d, k))
    }

    pub fn push(&mut self, r: u16) -> &mut Self {
        self.word(one_reg(0x920F, r))
    }
    pub fn pop(&mut self, d: u16) -> &mut Self {
        self.word(one_reg(0x900F, d))
    }

    pub fn lds(&mut self, d: u16, addr: u16) -> &mut Self {
        self.word(one_reg(0x9000, d)).word(addr)
    }
    pub fn sts(&mut self, addr: u16, r: u16) -> &mut Self {
        self.word(one_reg(0x9200, r)).word(addr)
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
    pub fn sbi(&mut self, io: u16, bit: u16) -> &mut Self {
        self.word(0x9A00 | (io << 3) | bit)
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

    pub fn sleep(&mut self) -> &mut Self {
        self.word(0x9588)
    }
    pub fn wdr(&mut self) -> &mut Self {
        self.word(0x95A8)
    }
    pub fn rjmp(&mut self, target: u16) -> &mut Self {
        let k = self.offset(target, 12);
        self.word(0xC000 | k)
    }
    /// Branch if the given SREG bit is clear.
    pub fn brbc(&mut self, flag_bit: u16, target: u16) -> &mut Self {
        let k = self.offset(target, 7);
        self.word(0xF400 | (k << 3) | flag_bit)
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

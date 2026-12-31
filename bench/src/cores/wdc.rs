//! The W65C02S.

use microsim_asm::w65c02_asm;
use microsim_core::ComponentFault;
use microsim_loader::ihex_parse;
use microsim_wdc::{Answer, Bus, Cpu, Inputs, Step};

use super::{LIMIT, count_check};
use crate::benchmark::{Benchmark, Run, Work};

// The rounds are 43 times 93, as the index registers have 8 bits.
pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "w65c02s/alu", prepare: || kernel(ALU) },
    Benchmark { name: "w65c02s/memory", prepare: || kernel(MEMORY) },
    Benchmark { name: "w65c02s/branch", prepare: || kernel(BRANCH) },
    Benchmark { name: "w65c02s/call", prepare: || kernel(CALL) },
];

/// The kernel in `hex`, run to its end.
fn kernel(hex: &str) -> Run {
    let mut ram = Ram(vec![0; 0x1_0000]);
    for segment in ihex_parse(hex).unwrap() {
        let start = segment.addr as usize;
        ram.0[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    let mut cpu = Cpu::new();
    Box::new(move || {
        for _ in 0..LIMIT {
            let at = cpu.registers().pc;
            let step = cpu.step(&mut ram).unwrap();
            assert!(matches!(step, Step::Ran(_)), "at {at:#06x}: {step:?}");
            if cpu.registers().pc == at {
                count_check(1, |n| ram.0.get(0x0200 + n).copied());
                return Work::cycles(cpu.now());
            }
        }
        panic!("the program did not end");
    })
}

/// All 64 KiB as RAM.
struct Ram(Vec<u8>);

impl Bus for Ram {
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        Ok(Answer::Now(self.0[usize::from(addr)]))
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        self.0[usize::from(addr)] = value;
        Ok(Answer::Now(()))
    }

    fn inputs(&mut self, _: u64) -> Inputs {
        Inputs::default()
    }
}

const ALU: &str = w65c02_asm!(
    r#"
    reset:
        lda #0
        ldy #93
    outer:
        ldx #43
    inner:
        .repeat 16
        clc
        adc #5
        eor #$55
        eor #$55
        sec
        sbc #4
        .endrepeat
        dex
        beq next
        jmp inner
    next:
        dey
        beq done
        jmp outer
    done:
        sta $0200
        jmp *
    .segment "VECTORS"
        .word reset, reset, reset
    "#
);

const MEMORY: &str = w65c02_asm!(
    r#"
    reset:
        stz $0200
        ldy #93
    outer:
        ldx #43
    inner:
        .repeat 16
        lda $0200
        inc a
        sta $0200
        lda $10
        sta $11
        .endrepeat
        dex
        beq next
        jmp inner
    next:
        dey
        beq done
        jmp outer
    done:
        jmp *
    .segment "VECTORS"
        .word reset, reset, reset
    "#
);

const BRANCH: &str = w65c02_asm!(
    r#"
    reset:
        lda #0
        ldy #93
    outer:
        ldx #43
    inner:
        .repeat 16
        clc
        bcs :+
        bcc :++
    :   jmp *
    :   inc a
        .endrepeat
        dex
        beq next
        jmp inner
    next:
        dey
        beq done
        jmp outer
    done:
        sta $0200
        jmp *
    .segment "VECTORS"
        .word reset, reset, reset
    "#
);

const CALL: &str = w65c02_asm!(
    r#"
    reset:
        ldx #$FF
        txs
        lda #0
        ldy #93
    outer:
        ldx #43
    inner:
        .repeat 16
        jsr add
        .endrepeat
        dex
        bne inner
        dey
        bne outer
        sta $0200
        jmp *
    add:
        inc a
        rts
    .segment "VECTORS"
        .word reset, reset, reset
    "#
);

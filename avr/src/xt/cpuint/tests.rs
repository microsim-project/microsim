//! The interrupt controller's choices. Section numbers are DS40002204A's.
//! What the CPU does with them is in the tests of [`crate::xt::chip`].

use microsim_asm::avr_asm;
use microsim_core::sim::net::Drive;

use super::*;
use crate::xt::testing::{Bench, assert_fault};

const PORTA: u32 = 3;
const PORTB: u32 = 4;

fn lines(vectors: &[u32]) -> u64 {
    vectors.iter().fold(0, |lines, vector| lines | 1 << vector)
}

fn controller(ctrla: u8, lvl0pri: u8, lvl1vec: u8) -> Cpuint {
    Cpuint { ctrla, lvl0pri, lvl1vec, ..Cpuint::new(0x0110) }
}

fn chosen(cpuint: &Cpuint, vectors: &[u32]) -> Option<(u32, Level)> {
    cpuint.choose(lines(vectors)).map(|interrupt| (interrupt.vector, interrupt.level))
}

/// Section 13.3.2.4.3: by default "the interrupt vector with the lowest address
/// has the highest priority".
#[test]
fn the_lowest_vector_goes_first() {
    let cpuint = controller(0, 0, 0);
    assert_eq!(chosen(&cpuint, &[]), None);
    assert_eq!(chosen(&cpuint, &[PORTB, PORTA, 30]), Some((PORTA, Level::Normal)));
}

/// Section 13.5.3: LVL0PRI holds the vector with the lowest priority, and the
/// next one has the highest.
#[test]
fn the_vector_after_lvl0pri_goes_first() {
    let cpuint = controller(0, PORTA as u8, 0);
    assert_eq!(chosen(&cpuint, &[2, PORTA, PORTB]), Some((PORTB, Level::Normal)));
    assert_eq!(chosen(&cpuint, &[2, PORTA]), Some((2, Level::Normal)));
}

/// Table 13-2 and section 13.3.2.4: the NMI is above level 1, which is above
/// level 0, and an interrupt waits for a handler of its own level or a higher.
#[test]
fn a_higher_level_goes_first_and_interrupts_a_lower() {
    let mut cpuint = controller(0, 0, PORTB as u8);
    assert_eq!(chosen(&cpuint, &[PORTA, PORTB, NMI]), Some((NMI, Level::NonMaskable)));
    assert_eq!(chosen(&cpuint, &[PORTA, PORTB]), Some((PORTB, Level::High)));
    cpuint.status = Level::Normal.flag();
    assert_eq!(chosen(&cpuint, &[PORTA]), None);
    assert_eq!(chosen(&cpuint, &[PORTA, PORTB]), Some((PORTB, Level::High)));
    cpuint.status |= Level::High.flag();
    assert_eq!(chosen(&cpuint, &[PORTB]), None);
    assert_eq!(chosen(&cpuint, &[NMI]), Some((NMI, Level::NonMaskable)));
    cpuint.status |= Level::NonMaskable.flag();
    assert_eq!(chosen(&cpuint, &[NMI]), None);
}

/// Section 13.5.1: CVT leaves three vectors: the NMI, level 1 and level 0.
/// Section 13.3.2.5: IVSEL puts the vectors at the start of the boot section.
#[test]
fn the_vectors_follow_ivsel_and_cvt() {
    let interrupts = [(NMI, Level::NonMaskable), (PORTB, Level::High), (PORTA, Level::Normal)]
        .map(|(vector, level)| Interrupt { vector, level });
    let addresses = |ctrla| interrupts.map(|i| controller(ctrla, 0, 0).vector_address(i, 0x100, 2));
    assert_eq!(addresses(0), [0x102, 0x108, 0x106]);
    assert_eq!(addresses(IVSEL), [2, 8, 6]);
    assert_eq!(addresses(CVT), [0x102, 0x104, 0x106]);
}

/// Whether LVL0PRI then holds the interrupt's own vector, no document says.
#[test]
fn round_robin_with_the_compact_table_faults() {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "rjmp .-2"));
    assert_fault(&mcu.put(0x0110, CVT | LVL0RR).unwrap_err(), "CPUINT", "LVL0RR");
}

/// Two pins that stay low interrupt again and again. The handlers count.
const TWO_LEVELS: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "
        jmp start
        .org 12
        jmp porta
        jmp portb
        .org 0x80
    start:
        sts CPUINT_CTRLA, r0
        sts CPUINT_LVL1VEC, r1
        ldi r16, 5
        sts PORTA_PIN1CTRL, r16
        sts PORTB_PIN1CTRL, r16
        clr r20
        clr r21
        clr r22
        sei
        rjmp .-2
    porta:
        inc r20
        lds r22, CPUINT_STATUS
        sbrc r20, 3
        sts PORTA_PIN1CTRL, r2
        reti
    portb:
        inc r21
        lds r23, CPUINT_STATUS
        sts CPUINT_LVL0PRI, r3
        lds r24, CPUINT_LVL0PRI
        sbrc r21, 3
        sts PORTB_PIN1CTRL, r2
        reti
    "
);

fn two_levels(ctrla: u8, lvl1vec: u8) -> Bench {
    let mut mcu = Bench::new(TWO_LEVELS);
    let id = mcu.id;
    let cpu = &mut mcu.sim.get_mut(id).cpu.cpu;
    (cpu.r[0], cpu.r[1], cpu.r[2], cpu.r[3]) = (ctrla, lvl1vec, 0, 0);
    mcu.pin("PA1", Drive::Low);
    mcu.pin("PB1", Drive::Low);
    mcu
}

/// Section 13.3.2.4.2: level 1 interrupts "will interrupt the level 0 interrupt
/// handlers". STATUS then has both, and RETI ends the higher.
#[test]
fn status_has_the_levels_that_run_and_reti_ends_the_highest() {
    let mut mcu = two_levels(0, PORTB as u8);
    mcu.halt();
    assert_eq!((mcu.r(20), mcu.r(21)), (8, 8));
    assert_eq!((mcu.r(22), mcu.get(0x0111)), (1, 0));
    assert!(mcu.r(23) & 2 != 0);
}

/// Section 13.3.2.4.3: round robin scheduling has each of two that ask all the
/// time in turn. With static priority the lower vector runs until it is done.
#[test]
fn round_robin_takes_turns() {
    let turns = |ctrla| {
        let mut mcu = two_levels(ctrla, 0);
        while mcu.r(20) < 4 {
            mcu.step().unwrap();
        }
        mcu.r(21)
    };
    assert_eq!(turns(0), 0);
    assert!(turns(LVL0RR) >= 2);
}

#[test]
fn a_reset_clears_the_registers() {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "rjmp .-2"));
    for offset in [2, 3] {
        mcu.put(0x0110 + offset, 5).unwrap();
        assert_eq!(mcu.get(0x0110 + offset), 5);
    }
    mcu.reset(Reset::External).unwrap();
    assert_eq!([0, 1, 2, 3].map(|offset| mcu.get(0x0110 + offset)), [0; 4]);
}

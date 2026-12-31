//! Tests of writes in memory-mapped mode, with a stand-in for a RAM.

use super::octal::*;
use super::*;

/// The mailbox of [`ACCESSES`] in SRAM1: a count, and from 0x20001010 on what
/// to do, the address and the value of each.
const COUNT: u32 = 0x2000_1000;
const LIST: u32 = 0x2000_1010;

/// Do a list of accesses whenever the count is set, and clear it: a store of a
/// byte, a halfword or a word for 0 to 2, and a load of a word for 3, which
/// goes into the list.
const ACCESSES: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20000800, main
        .thumb_func
    main:
        ldr r7, =0x20001000
    1:
        ldr r0, [r7]
        cmp r0, #0
        beq 1b
        add r1, r7, #0x10
    2:
        ldmia r1!, {r3, r4, r5}
        cmp r3, #1
        blt 3f
        beq 4f
        cmp r3, #2
        beq 5f
        ldr r5, [r4]
        str r5, [r1, #-4]
        b 6f
    3:
        strb r5, [r4]
        b 6f
    4:
        strh r5, [r4]
        b 6f
    5:
        str r5, [r4]
    6:
        subs r0, #1
        bne 2b
        str r0, [r7]
        b 1b
    "
);

#[derive(Clone, Copy, Debug)]
enum Access {
    Byte(u32, u8),
    Half(u32, u16),
    Word(u32, u32),
    Read(u32),
}
use Access::*;

const ABORTED: u32 = EN | MEMORY_MAPPED << 28 | ABORT;

fn mapped(kind: Kind) -> Octal {
    let mut b = octal_of(kind, ACCESSES);
    b.map_all(0);
    b
}

impl Octal {
    fn access_start(&mut self, accesses: &[Access]) {
        for (entry, &access) in (LIST..).step_by(12).zip(accesses) {
            let (what, address, value) = match access {
                Byte(address, value) => (0, address, value.into()),
                Half(address, value) => (1, address, value.into()),
                Word(address, value) => (2, address, value),
                Read(address) => (3, address, 0),
            };
            self.poke(entry, what).poke(entry + 4, WINDOW + address).poke(entry + 8, value);
        }
        self.poke(COUNT, accesses.len() as u32);
    }

    /// Have the core do `accesses`, and return what the last one has read.
    #[track_caller]
    fn access(&mut self, accesses: &[Access]) -> u32 {
        self.access_start(accesses);
        for _ in 0..2_000 {
            if self.peek(COUNT) == 0 {
                return self.peek(LIST + 12 * accesses.len() as u32 - 4);
            }
            self.pass(Time::from_us(1));
        }
        panic!("the core still waits, with OCTOSPI_SR at {:#x}", self.get(reg::SR));
    }

    fn word(&self, address: u32) -> u32 {
        u32::from_le_bytes(self.held(address, 4).try_into().unwrap())
    }
}

/// The core writes bytes, halfwords and words of the memory in its window, on
/// one to eight lines.
///
/// RM0456 rev 7 section 28.4.11.
#[test]
fn the_core_writes_the_memory_in_its_window() {
    let quad = Kind { lines: [1, 4, 4], doubles: [false; 3], bytes: [1, 3], ..SINGLE };
    for kind in [
        SINGLE,
        DOUBLE,
        Kind { is_reversed: true, ..DOUBLE },
        quad,
        Kind { lines: [1, 1, 1], ..quad },
        Kind { doubles: [false, true, true], ..quad },
    ] {
        let mut b = mapped(kind);
        let read = b.access(&[
            Word(0x100, 0x4433_2211),
            Byte(0x203, 0xA5),
            Half(0x306, 0xBEEF),
            Byte(0x400, 0x5A),
            Read(0x100),
        ]);
        assert_eq!(read, 0x4433_2211, "{kind:?}");
        assert_eq!(b.held(0x203, 1), [0xA5]);
        assert_eq!(b.held(0x306, 2), [0xEF, 0xBE]);
        assert_eq!(b.held(0x400, 1), [0x5A]);
        // And nothing around them.
        for address in [0xFF, 0x104, 0x202, 0x204, 0x305, 0x308, 0x3FF, 0x401] {
            assert_eq!(b.held(address, 1), [first_byte(address)], "{address:#x} {kind:?}");
        }
        b.clean();
    }
}

/// Writes that follow each other are of one command, for which the interface
/// keeps NCS low with CLK low. Another address needs another command.
///
/// RM0456 rev 7 section 28.4.20: "if the FIFO stays empty during a write
/// operation, the operation stalls and CLK stays low until firmware services
/// the FIFO".
#[test]
fn writes_that_follow_each_other_are_of_one_command() {
    for kind in [SINGLE, DOUBLE] {
        let mut b = mapped(kind);
        b.access(&[Word(0x100, 1), Word(0x104, 2)]);
        b.pass(Time::from_us(50));
        assert_eq!([0x100, 0x104].map(|address| b.word(address)), [1, 2]);
        assert_eq!(b.get(reg::SR), BUSY);
        let levels = [b.ncs, b.clk].map(|net| b.mcu.nets().level(net));
        assert_eq!(levels, [Level::Low; 2]);
        b.access(&[Half(0x108, 3), Half(0x10A, 4), Word(0x200, 5), Word(0x204, 6)]);
        b.pass(Time::from_us(50));
        assert_eq!([0x108, 0x200, 0x204].map(|address| b.word(address)), [0x4_0003, 5, 6]);
        let ir = b.instruction(WRITE);
        assert_eq!(b.seen(), [(ir, 0x100, 12), (ir, 0x200, 8)]);
        b.clean();
    }
}

/// The FIFO takes 32 bytes, for which the core does not wait. It waits for the
/// room of the next, and for a write to another address until the FIFO is
/// empty.
///
/// RM0456 rev 7 section 28.4.9 has the size of the FIFO.
#[test]
fn a_write_waits_for_the_fifo() {
    // CLK at 200 kHz, with a byte in 5 µs.
    let slow = || {
        let mut b = octal_of(SINGLE, ACCESSES);
        b.set(reg::DCR2, 19);
        b.map_all(0);
        b
    };
    let mut b = slow();
    let words: Vec<_> = (0..8).map(|n| Word(0x100 + 4 * n, n)).collect();
    b.access(&words);
    assert_eq!(b.get(reg::SR) >> 8 & 0x3F, 32);
    let mut b = slow();
    let from = b.now();
    let words: Vec<_> = (0..40).map(|n| Word(0x100 + 4 * n, n)).collect();
    b.access(&words);
    // All but the last 32 of 160 bytes.
    assert!(b.now() - from > Time::from_us(128 * 5));
    b.access(&[Word(0x800, 7), Read(0x800)]);
    for n in 0..40 {
        assert_eq!(b.word(0x100 + 4 * n), n);
    }
    assert_eq!(b.word(0x800), 7);
    b.clean();
}

/// A read gets what was written before it, in a command of its own, and a write
/// ends a read that goes on.
#[test]
fn a_read_comes_after_the_writes_before_it() {
    for kind in [SINGLE, DOUBLE] {
        let mut b = mapped(kind);
        assert_eq!(b.access(&[Word(0x100, 0x1234_5678), Read(0x100)]), 0x1234_5678);
        // The prefetch has 0x104 already, or is about to.
        assert_eq!(b.access(&[Word(0x104, 0xAABB_CCDD), Read(0x104)]), 0xAABB_CCDD);
        b.pass(Time::from_us(100));
        assert_eq!(b.access(&[Word(0x108, 9), Read(0x108)]), 9);
        let kinds: Vec<_> = b.seen().iter().map(|seen| (seen.0, seen.1)).collect();
        let [read, write] = [READ, WRITE].map(|instruction| b.instruction(instruction));
        let each = [0x100, 0x104, 0x108].map(|address| [(write, address), (read, address)]);
        assert_eq!(kinds, each.concat());
        // A read of what follows the last byte written.
        let mut b = mapped(kind);
        let old = b.word(0x204);
        assert_eq!(b.access(&[Word(0x200, 1), Read(0x204)]), old);
        b.clean();
    }
}

/// On eight lines at double transfer rate, a byte waits for the other of its
/// cycle. An access that is not that one has it go out alone.
#[test]
fn a_single_byte_of_a_cycle_waits_for_the_other() {
    for is_reversed in [false, true] {
        let mut b = mapped(Kind { is_reversed, ..DOUBLE });
        b.access(&[Byte(0x100, 0x11)]);
        b.pass(Time::from_us(50));
        assert_eq!(b.held(0x100, 1), [first_byte(0x100)]);
        assert_eq!(b.get(reg::SR), 1 << 8 | BUSY);
        b.access(&[Byte(0x101, 0x22), Byte(0x102, 0x33)]);
        b.pass(Time::from_us(50));
        assert_eq!(b.held(0x100, 3), [0x11, 0x22, first_byte(0x102)]);
        b.access(&[Byte(0x111, 0x44), Read(0x100)]);
        assert_eq!(b.held(0x100, 4), [0x11, 0x22, 0x33, first_byte(0x103)]);
        assert_eq!(b.held(0x110, 3), [first_byte(0x110), 0x44, first_byte(0x112)]);
        let seen = b.seen();
        assert_eq!(seen[..2], [(WRITE, 0x100, 3), (WRITE, 0x110, 1)]);
        b.clean();
    }
}

/// The timeout ends a write too, and has a single byte go out.
///
/// RM0456 rev 7 section 28.7.18.
#[test]
fn the_timeout_ends_a_write() {
    for (access, count) in [(Half(0x100, 0x2211), 2), (Byte(0x100, 0x11), 1)] {
        let mut b = octal_of(DOUBLE, ACCESSES);
        b.set(reg::LPTR, 20);
        b.map_all(TCEN);
        b.access(&[access]);
        b.pass(Time::from_us(50));
        assert_eq!(b.get(reg::SR), BUSY | TOF);
        assert_eq!(b.mcu.nets().level(b.ncs), Level::High);
        assert_eq!(b.held(0x100, count), [0x11, 0x22][..count]);
        assert_eq!(b.seen(), [(WRITE, 0x100, count)]);
        // What follows on is of another command.
        b.access(&[Half(0x102, 0x4433)]);
        b.pass(Time::from_us(50));
        assert_eq!(b.seen(), [(WRITE, 0x102, 2)]);
        // An abort comes after the byte that went out alone.
        b.access(&[Byte(0x104, 1)]);
        b.pass(Time::from_us(50)).set(reg::CR, ABORTED | TCEN).pass(Time::from_us(50));
        assert_eq!(b.get(reg::SR) & BUSY, 0);
        b.clean();
    }
}

/// An NCS boundary splits a write.
///
/// RM0456 rev 7 section 28.4.7.
#[test]
fn an_ncs_boundary_splits_a_write() {
    for kind in [SINGLE, DOUBLE] {
        let mut b = octal_of(kind, ACCESSES);
        b.set(reg::DCR3, 3 << 16);
        b.map_all(0);
        let words: Vec<_> = (0..5).map(|n| Word(0x104 + 4 * n, n)).collect();
        b.access(&words);
        b.pass(Time::from_us(100));
        let ir = b.instruction(WRITE);
        assert_eq!(b.seen(), [(ir, 0x104, 4), (ir, 0x108, 8), (ir, 0x110, 8)]);
        assert!((0..5).all(|n| b.word(0x104 + 4 * n) == n));
        b.clean();
    }
}

/// An abort before a write is through is a fault, and after a read it is not.
///
/// RM0456 rev 7 section 28.4.19: "After a memory-mapped write, the software
/// must perform a dummy read followed by a synchronization barrier, then an
/// abort."
#[test]
fn an_abort_needs_a_read_after_a_write() {
    for stop in [ABORTED, MEMORY_MAPPED << 28] {
        let mut b = mapped(DOUBLE);
        b.access(&[Word(0x100, 5)]);
        let what = b.refused(reg::CR, stop);
        assert!(what.contains("before a write to its memory is through"), "{what}");
        // A byte that waits for the other of its cycle.
        let mut b = mapped(DOUBLE);
        b.access(&[Byte(0x100, 5)]);
        b.pass(Time::from_us(50));
        assert!(b.refused(reg::CR, stop).contains("before a write"));
        let mut b = mapped(DOUBLE);
        b.access(&[Byte(0x100, 5), Read(0x100)]);
        b.set(reg::CR, stop).pass(Time::from_us(50));
        assert_eq!(b.get(reg::SR) & BUSY, 0);
        assert_eq!(b.held(0x100, 1), [5]);
        // The model knows when the last byte is through.
        let mut b = mapped(DOUBLE);
        b.access(&[Word(0x100, 5)]);
        b.pass(Time::from_us(50)).set(reg::CR, stop).pass(Time::from_us(50));
        assert_eq!((b.get(reg::SR) & BUSY, b.word(0x100)), (0, 5));
        assert_eq!(b.mcu.nets().level(b.ncs), Level::High);
        b.clean();
        // So it does at the end of the memory, where no write can follow.
        let mut b = mapped(DOUBLE);
        b.access(&[Word(octal::SIZE as u32 - 4, 5)]);
        b.pass(Time::from_us(50)).set(reg::CR, stop);
        b.clean();
    }
}

/// Writes that the interface cannot serve are errors on the bus: beyond the
/// memory, without a data phase, and without DQSE.
///
/// RM0456 rev 7 section 28.4.17, and ES0587 rev 6 section 2.3.1.
#[test]
fn a_write_that_cannot_be_served_is_a_bus_error() {
    let error = |b: &mut Octal, address: u32| {
        let addr = WINDOW + address;
        let fault = b.mcu.write(addr, Size::Word, 0).unwrap_err();
        let Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. } = fault else {
            panic!("{fault:?}")
        };
        assert_eq!(fault, PeripheralFault::BadDataAddress { addr });
    };
    let mut b = mapped(SINGLE);
    error(&mut b, octal::SIZE as u32);
    error(&mut b, octal::SIZE as u32 - 2);
    let mut b = octal(SINGLE);
    error(&mut b, 0);
    b.map_all(0);
    let wccr = b.get(reg::WCCR);
    b.set(reg::WCCR, wccr & !DQSE);
    error(&mut b, 0);
    b.set(reg::WCCR, wccr & !DMODE);
    error(&mut b, 0);
    b.set(reg::WCCR, wccr & !ADMODE);
    let what = what(b.mcu.write(WINDOW, Size::Word, 0).unwrap_err());
    assert_eq!(what, UNADDRESSED);
}

/// The data cache has what the core writes, so that a read after it gets that.
/// What another master writes it does not have: RM0456 rev 7 section 9.4.5.
#[test]
fn a_write_of_the_core_reaches_the_data_cache() {
    use crate::dcache;
    /// RM0456 rev 7 table 6.
    const DCACHE1: u32 = 0x4003_1400;
    let mut b = mapped(SINGLE);
    b.poke(DCACHE1 + dcache::reg::CR, dcache::EN).pass(Time::from_us(100));
    let old = b.word(0x100);
    assert_eq!(b.access(&[Read(0x100)]), old);
    b.access(&[Byte(0x101, 0x77), Read(0x104)]);
    let new = old & !0xFF00 | 0x7700;
    assert_eq!(b.access(&[Read(0x100)]), new);
    b.clean();
    b.mcu.write(WINDOW + 0x102, Size::Byte, u32::from(!first_byte(0x102))).unwrap();
    b.access_start(&[Read(0x100)]);
    assert_eq!(what(b.stops(Time::from_us(100))), dcache::STALE);
    // A line has the whole of its 16 bytes, so also one that no read had.
    let mut b = mapped(SINGLE);
    b.poke(DCACHE1 + dcache::reg::CR, dcache::EN).pass(Time::from_us(100));
    b.access(&[Read(0x100), Byte(0x10A, 0x77), Read(0x200)]);
    b.mcu.write(WINDOW + 0x10A, Size::Byte, 0x78).unwrap();
    b.access_start(&[Read(0x108)]);
    assert_eq!(what(b.stops(Time::from_us(100))), dcache::STALE);
}

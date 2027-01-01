//! The TWIMs. 4413_417 v1.11 section 6.31.

use microsim_core::sim::net::{Drive, Level};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, idle, level, program, skip, trace, until, word};
use crate::two_wire::{
    ADDRESS, ANACK, DNACK, EEPROM, ENABLE, ERROR, ERRORSRC, FREQUENCY, HIGH, K100, K250, PSEL_SCL,
    PSEL_SDA, RESUME, SCL, SDA, SHORTS, STARTRX, STARTTX, STOP, STOPPED, SUSPEND, SUSPENDED, TWIM0,
    TWIM1, eeprom_place, enabled, event_cycle,
};

const RXSTARTED: u32 = 0x14C;
const TXSTARTED: u32 = 0x150;
const LASTRX: u32 = 0x15C;
const LASTTX: u32 = 0x160;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;

const TWIM: u32 = 6;
const K400: u32 = 0x0640_0000;
/// 390 kbps, which 4413_679 v1.4 section 3.41 has for slaves that need SCL to
/// be low for 1.3 µs, as the EEPROM does.
const K390: u32 = 0x0620_0000;
/// The cycles of a bit at 390 kbps, and those of tTWIM,HD_STA.
const BIT: u64 = 164;
const HOLD: u64 = BIT - 4;

/// SHORTS.
const LASTTX_STARTRX: u32 = 1 << 7;
const LASTTX_SUSPEND: u32 = 1 << 8;
const LASTTX_STOP: u32 = 1 << 9;
const LASTRX_STARTTX: u32 = 1 << 10;
const LASTRX_STOP: u32 = 1 << 12;

/// Where the tests have their buffers.
const TX: u32 = 0x2000_0100;
const RX: u32 = 0x2000_0200;

/// A chip whose TWIM0 is enabled at 390 kbps, with an EEPROM.
fn with_eeprom(shorts: u32) -> Standalone {
    let mut mcu = enabled(TWIM0, TWIM, K390);
    eeprom_place(&mut mcu, [SCL, SDA]);
    mcu.set(TWIM0 + ADDRESS, EEPROM);
    mcu.set(TWIM0 + SHORTS, shorts);
    mcu
}

/// Set the buffer with `tx` to send.
fn tx(mcu: &mut Standalone, tx: &[u8]) {
    for (n, bytes) in tx.chunks(4).enumerate() {
        let mut word = [0; 4];
        word[..bytes.len()].copy_from_slice(bytes);
        program(mcu, TX + 4 * n as u32, u32::from_le_bytes(word));
    }
    mcu.set(TWIM0 + TXD_PTR, TX);
    mcu.set(TWIM0 + TXD_MAXCNT, tx.len() as u32);
}

/// Set the buffer to receive `size` bytes.
fn rx(mcu: &mut Standalone, size: u32) {
    mcu.set(TWIM0 + RXD_PTR, RX);
    mcu.set(TWIM0 + RXD_MAXCNT, size);
}

/// The cycles between the changes of `levels`, from the first `0` on.
fn runs(levels: &str) -> Vec<(char, usize)> {
    let levels = levels.trim_start_matches('1').as_bytes();
    levels.chunk_by(|a, b| a == b).map(|run| (run[0].into(), run.len())).collect()
}

/// Section 6.31.8: tTWIM,START is 1.5 µs. tTWIM,HD_STA is 9937.5 ns at 100
/// kbps, 3937.5 ns at 250 and 2437.5 ns at 400, and SCL then has the rate that
/// FREQUENCY selects. tTWIM,HD_DAT is 500 ns. tTWIM,SU_STO is 5000, 2000 and
/// 1250 ns.
///
/// 4413_679 v1.4 section 3.41, erratum 219: at 400 kbps "the actual low period
/// of the SCL clock is 1.25 µs", and with 0x06200000 it is "greater than 1.3
/// µs".
#[test]
fn a_write_without_a_slave_has_the_timing_of_the_bus() {
    for (frequency, hold, low, high) in
        [(K100, 636, 320, 320), (K250, 252, 128, 128), (K400, 156, 80, 80), (K390, 160, 84, 80)]
    {
        let mut mcu = enabled(TWIM0, TWIM, frequency);
        mcu.set(TWIM0 + ADDRESS, 0x55);
        tx(&mut mcu, &[0]);
        let start = mcu.cycles() + 96;
        mcu.set(TWIM0 + STARTTX, 1);
        mcu.set(TWIM0 + STOP, 1);
        until(&mut mcu, start - 1);
        assert_eq!((level(&mcu, SDA), level(&mcu, SCL)), (Level::High, Level::High));
        let bit = low + high;
        let [scl, sda] = trace(&mut mcu, [SCL, SDA], (10 * bit + hold + 500) as u64);
        let clock = runs(&scl);
        assert_eq!(scl.find('0'), Some(1 + hold), "{frequency:#x}");
        // Eight bits and the acknowledge bit, and then the STOP.
        for pulse in clock[..18].chunks(2) {
            assert_eq!(pulse, [('0', low), ('1', high)], "{frequency:#x}");
        }
        assert_eq!(clock[18], ('0', low));
        // 0b1010_1010, which is the address and WRITE, changes in each bit.
        let data = runs(&sda);
        assert_eq!(data[0], ('0', hold + 32));
        assert!(data[1..7].iter().all(|run| run.1 == bit), "{data:?}");
        assert_eq!(sda.rfind("01"), Some(hold + 9 * bit + low + low));
        assert_eq!(mcu.get(TWIM0 + STOPPED), 1);
    }
}

/// 4413_679 v1.4 section 3.41, erratum 219: at 400 kbps "communication might
/// not work [...] with I2C compatible devices", as SCL is low for only 1.25 µs.
/// The EEPROM needs 1.3 µs.
#[test]
fn an_eeprom_finds_scl_too_short_at_400_kbps() {
    for (frequency, works) in [(K400, false), (K390, true)] {
        let mut mcu = enabled(TWIM0, TWIM, frequency);
        eeprom_place(&mut mcu, [SCL, SDA]);
        mcu.set(TWIM0 + ADDRESS, EEPROM);
        mcu.set(TWIM0 + STARTTX, 1);
        let end = mcu.time_of_cycle(mcu.cycles() + 3000);
        let ran = mcu.advance_to(end);
        assert_eq!(ran.is_ok(), works);
        if let Err(fault) = ran {
            assert!(fault.to_string().contains("SCL low"), "{fault}");
        }
    }
}

/// Section 6.31.4: "one write followed by one read". The shortcuts
/// LASTTX_STARTRX and LASTRX_STOP make the EEPROM's random read of them.
#[test]
fn a_write_and_a_read_make_a_random_read_of_an_eeprom() {
    let mut mcu = with_eeprom(LASTTX_STARTRX | LASTRX_STOP);
    tx(&mut mcu, &[0x01, 0x02]);
    rx(&mut mcu, 4);
    mcu.set(TWIM0 + STARTTX, 1);
    assert_eq!((mcu.get(TWIM0 + TXSTARTED), mcu.get(TWIM0 + RXSTARTED)), (1, 0));
    event_cycle(&mut mcu, TWIM0 + STOPPED);
    assert_eq!(mcu.get(TWIM0 + RXSTARTED), 1);
    assert_eq!(word(&mcu, RX), 0x0605_0403);
    assert_eq!((mcu.get(TWIM0 + TXD_AMOUNT), mcu.get(TWIM0 + RXD_AMOUNT)), (2, 4));
    assert_eq!((mcu.get(TWIM0 + ERROR), mcu.get(TWIM0 + ERRORSRC)), (0, 0));
}

/// Section 6.31.2: "The TWI master will generate a LASTTX event when it starts
/// to transmit the last byte".
#[test]
fn a_written_page_is_read_back() {
    let mut mcu = with_eeprom(LASTTX_STOP);
    tx(&mut mcu, &[0x00, 0x40, 0xAA, 0xBB, 0xCC, 0xDD]);
    let first = mcu.cycles() + 96 + HOLD;
    mcu.set(TWIM0 + STARTTX, 1);
    // The address and five bytes, of nine bits each, come before the last one.
    assert_eq!(event_cycle(&mut mcu, TWIM0 + LASTTX), first + 6 * 9 * BIT);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
    // The write cycle, of 5 ms at most.
    skip(&mut mcu, 6 * 64_000);
    mcu.set(TWIM0 + STOPPED, 0);
    mcu.set(TWIM0 + SHORTS, LASTTX_STARTRX | LASTRX_STOP);
    tx(&mut mcu, &[0x00, 0x40]);
    rx(&mut mcu, 4);
    mcu.set(TWIM0 + STARTTX, 1);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
    assert_eq!(word(&mcu, RX), 0xDDCC_BBAA);
}

/// Section 6.31.3: "If RXD.MAXCNT > 1, the LASTRX event is generated after
/// sending the ACK of the previously received byte. If RXD.MAXCNT = 1, the
/// LASTRX event is generated after receiving the ACK following the address".
#[test]
fn lastrx_comes_before_the_last_byte() {
    for size in [1, 3] {
        let mut mcu = with_eeprom(LASTTX_STARTRX | LASTRX_STOP);
        tx(&mut mcu, &[0, 0]);
        rx(&mut mcu, size);
        mcu.set(TWIM0 + STARTTX, 1);
        let read = event_cycle(&mut mcu, TWIM0 + RXSTARTED);
        // The repeated START takes half a bit with SCL low, as long with it
        // high and tHD_STA.
        let address = read + BIT + HOLD;
        let last = event_cycle(&mut mcu, TWIM0 + LASTRX);
        assert_eq!(last, address + u64::from(size) * 9 * BIT);
    }
}

/// Section 6.31.7.17: "NACK received after sending the address". Without a STOP
/// nothing more happens: it "does not stop by itself [...] when an error
/// occurs".
#[test]
fn a_nack_of_the_address_is_an_error() {
    let mut mcu = with_eeprom(LASTTX_STOP);
    mcu.set(TWIM0 + ADDRESS, 0x33);
    tx(&mut mcu, &[1, 2]);
    mcu.set(TWIM0 + STARTTX, 1);
    event_cycle(&mut mcu, TWIM0 + ERROR);
    assert_eq!(mcu.get(TWIM0 + ERRORSRC), ANACK);
    skip(&mut mcu, 10_000);
    assert_eq!((mcu.get(TWIM0 + STOPPED), mcu.get(TWIM0 + LASTTX)), (0, 0));
    assert_eq!(level(&mcu, SCL), Level::Low);
    // As Nordic's driver does.
    mcu.set(TWIM0 + RESUME, 1);
    mcu.set(TWIM0 + STOP, 1);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
    assert_eq!(mcu.get(TWIM0 + TXD_AMOUNT), 0);
    mcu.set(TWIM0 + ERRORSRC, ANACK);
    assert_eq!(mcu.get(TWIM0 + ERRORSRC), 0);
    assert_eq!((level(&mcu, SCL), level(&mcu, SDA)), (Level::High, Level::High));
}

/// Section 6.31.7.17: "NACK received after sending a data byte". TXD.AMOUNT "in
/// case of NACK error, includes the NACK'ed byte."
///
/// The bench acknowledges the address and the first byte.
#[test]
fn a_nack_of_a_byte_is_an_error() {
    let mut mcu = enabled(TWIM0, TWIM, K400);
    mcu.set(TWIM0 + SHORTS, LASTTX_STOP);
    let slave = bench(&mut mcu, SDA);
    tx(&mut mcu, &[0xFF, 0xFF, 0xFF]);
    let first = mcu.cycles() + 96 + 156;
    mcu.set(TWIM0 + STARTTX, 1);
    for byte in 0..2 {
        let bit = first + (byte * 9 + 8) * 160;
        for (cycle, drive) in [(bit + 40, Drive::Low), (bit + 190, Drive::HighZ)] {
            let at = mcu.time_of_cycle(cycle);
            mcu.driver_schedule(slave, drive, at);
        }
    }
    assert_eq!(event_cycle(&mut mcu, TWIM0 + ERROR), first + 27 * 160);
    // An nRF52840-QIAA-D has the AMOUNT of the last transfer before the STOP.
    assert_eq!([mcu.get(TWIM0 + ERRORSRC), mcu.get(TWIM0 + TXD_AMOUNT)], [DNACK, 0]);
    mcu.set(TWIM0 + STOP, 1);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
    assert_eq!(mcu.get(TWIM0 + TXD_AMOUNT), 2);
}

/// Section 6.31: "Any ongoing byte transfer will be allowed to complete before
/// the suspend is enforced", and the interface is then "performing a continuous
/// clock stretching until it is instructed to resume". Figure 183: a start task
/// given while it is suspended makes a repeated START.
#[test]
fn a_suspended_transfer_goes_on_with_another_buffer() {
    let mut mcu = with_eeprom(LASTTX_SUSPEND);
    tx(&mut mcu, &[0x00, 0x10]);
    mcu.set(TWIM0 + STARTTX, 1);
    let last = event_cycle(&mut mcu, TWIM0 + LASTTX);
    assert_eq!(event_cycle(&mut mcu, TWIM0 + SUSPENDED), last + 9 * BIT);
    let [scl] = trace(&mut mcu, [SCL], 1000);
    assert_eq!(scl.matches('1').count(), 0);
    rx(&mut mcu, 1);
    mcu.set(TWIM0 + SHORTS, LASTRX_STOP);
    mcu.set(TWIM0 + STARTRX, 1);
    mcu.set(TWIM0 + RESUME, 1);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
    assert_eq!(word(&mcu, RX) & 0xFF, 0x10);
}

/// Section 6.31: "A SUSPEND task has no effect unless the TWI master is
/// actively involved in a transfer."
#[test]
fn suspend_without_a_transfer_does_nothing() {
    let mut mcu = with_eeprom(LASTTX_STOP);
    mcu.set(TWIM0 + SUSPEND, 1);
    skip(&mut mcu, 100);
    assert_eq!(mcu.get(TWIM0 + SUSPENDED), 0);
    tx(&mut mcu, &[0, 0]);
    mcu.set(TWIM0 + STARTTX, 1);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
}

/// Section 6.31.2: "The TWI master does not stop by itself when the entire RAM
/// buffer has been sent". It holds SCL low until it is told to go on.
#[test]
fn the_bus_is_held_without_a_stop() {
    let mut mcu = with_eeprom(0);
    tx(&mut mcu, &[0x00, 0x20]);
    mcu.set(TWIM0 + STARTTX, 1);
    event_cycle(&mut mcu, TWIM0 + LASTTX);
    skip(&mut mcu, 5000);
    assert_eq!((level(&mcu, SCL), mcu.get(TWIM0 + STOPPED)), (Level::Low, 0));
    mcu.set(TWIM0 + STOP, 1);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
}

/// Section 6.31: "This TWI master supports clock stretching performed by the
/// slaves."
#[test]
fn a_slave_can_stretch_the_clock() {
    let mut mcu = enabled(TWIM0, TWIM, K400);
    let slave = bench(&mut mcu, SCL);
    tx(&mut mcu, &[]);
    let first = mcu.cycles() + 96 + 156;
    mcu.set(TWIM0 + STARTTX, 1);
    mcu.set(TWIM0 + STOP, 1);
    let [low, high] = [first + 10, first + 1000].map(|cycle| mcu.time_of_cycle(cycle));
    mcu.driver_schedule(slave, Drive::Low, low);
    mcu.driver_schedule(slave, Drive::HighZ, high);
    until(&mut mcu, first + 1000);
    let [scl] = trace(&mut mcu, [SCL], 160);
    assert_eq!(runs(&scl), [('0', 80)]);
    assert_eq!(event_cycle(&mut mcu, TWIM0 + STOPPED), first + 1000 + 80 + 8 * 160 + 160);
}

/// Section 6.31.8.2: tTWIM,BUF, the "bus free time between STOP and START
/// conditions", is 2100 ns at 400 kbps, and is taken to be at 390.
#[test]
fn the_bus_is_free_between_a_stop_and_a_start() {
    let mut mcu = with_eeprom(LASTTX_STOP);
    tx(&mut mcu, &[0, 0]);
    mcu.set(TWIM0 + STARTTX, 1);
    let stop = event_cycle(&mut mcu, TWIM0 + STOPPED);
    mcu.set(TWIM0 + STARTTX, 1);
    let [sda] = trace(&mut mcu, [SDA], 200);
    assert_eq!(mcu.cycles(), stop + 199);
    assert_eq!(sda.find('0'), Some(135));
}

/// A read can be followed by a write, by the shortcut LASTRX_STARTTX.
#[test]
fn a_read_can_be_followed_by_a_write() {
    let mut mcu = with_eeprom(LASTTX_STARTRX | LASTRX_STARTTX);
    tx(&mut mcu, &[0, 3]);
    rx(&mut mcu, 2);
    mcu.set(TWIM0 + STARTTX, 1);
    event_cycle(&mut mcu, TWIM0 + RXSTARTED);
    mcu.set(TWIM0 + TXSTARTED, 0);
    mcu.set(TWIM0 + SHORTS, LASTRX_STARTTX | LASTTX_STOP);
    event_cycle(&mut mcu, TWIM0 + TXSTARTED);
    assert_eq!(word(&mcu, RX), 0x0403);
    event_cycle(&mut mcu, TWIM0 + STOPPED);
}

/// Section 4.2.4: TWIM0 has ID 3, and TWIM1 ID 4.
#[test]
fn stopped_requests_the_interrupt() {
    for (base, irq) in [(TWIM0, 3), (TWIM1, 4)] {
        let mut mcu = enabled(base, TWIM, K400);
        mcu.set(base + 0x304, 1 << 1);
        mcu.set(base + STARTTX, 1);
        mcu.set(base + STOP, 1);
        assert!(!mcu.requested(irq));
        event_cycle(&mut mcu, base + STOPPED);
        assert!(mcu.requested(irq));
    }
}

/// What the document does not define or allow.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let refused = |writes: &[(u32, u32)]| {
        let mut mcu = enabled(TWIM0, TWIM, K400);
        let mut writes = writes.iter();
        assert!(writes.any(|&(register, value)| mcu.try_set(TWIM0 + register, value).is_err()));
        assert_eq!(writes.count(), 0);
    };
    refused(&[(TXD_MAXCNT, 1), (STARTTX, 1)]);
    refused(&[(STARTRX, 1)]);
    refused(&[(STARTTX, 1), (STARTTX, 1)]);
    refused(&[(STARTTX, 1), (STARTRX, 1)]);
    refused(&[(STARTTX, 1), (STOP, 1), (ENABLE, 0)]);
    refused(&[(FREQUENCY, 0x0668_0000), (STARTTX, 1)]);
    refused(&[(ADDRESS, 0x80), (STARTTX, 1)]);
    refused(&[(PSEL_SCL, 1)]);
    refused(&[(PSEL_SDA, 1)]);
    // Table 52: the drive strength is S0D1. The input buffers are connected.
    for cnf in [0, 6 << 8 | 2] {
        let mut mcu = idle();
        mcu.set(HIGH, cnf);
        mcu.set(TWIM0 + PSEL_SCL, 27);
        mcu.set(TWIM0 + PSEL_SDA, 26);
        assert!(mcu.try_set(TWIM0 + ENABLE, TWIM).is_err());
    }
}

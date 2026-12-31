//! eUSCI_B0 of the MSP430FR2433 in I2C mode, at its pins. SLAU445I chapter
//! 24.
//!
//! eUSCI_B0's registers are UCB0CTLW0 at 0540h, UCB0CTLW1 at 0542h, UCB0BRW
//! at 0546h, UCB0STATW at 0548h, UCB0TBCNT at 054Ah, UCB0RXBUF at 054Ch,
//! UCB0TXBUF at 054Eh, UCB0I2COA0 to UCB0I2COA3 at 0554h to 055Ah,
//! UCB0ADDRX at 055Ch, UCB0ADDMASK at 055Eh, UCB0I2CSA at 0560h, UCB0IE at
//! 056Ah, UCB0IFG at 056Ch and UCB0IV at 056Eh, SLASE59F table 6-42. P1SEL0
//! gives P1.2 to UCB0SDA and P1.3 to UCB0SCL, table 6-17. Pull-ups on the
//! board hold SCL and SDA high.
//!
//! The programs stop the watchdog first and clear LOCKLPM5. A master waits
//! for the FLL to lock, which here takes 1 ms, and runs on SMCLK at its
//! 1048576 Hz after a reset, where UCBRx = 10 gives about 100 kHz. UCB0CTLW0
//! = 0FC1h selects a master on SMCLK in reset, and 07C1h a slave.

use microsim_asm::msp430_asm;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, of_u1, r};
use crate::i2c::tests::{
    controlled_on, decoded_on, with_acknowledger_on, with_controller_on, with_pcf8574_on,
    with_target_on,
};
use crate::usci_a::tests::{pulses, spans, transitions};

/// SCL and SDA: the pins that eUSCI_B0 has them on.
const LINES: (&str, &str) = ("P1.3", "P1.2");

/// The chip with `elf` loaded, its FLL locking in 1 ms, and pull-ups on
/// SCL and SDA.
fn board(elf: &[u8]) -> Standalone {
    let mut mcu = load(config().param("tFLL,lock", Time::from_ms(1)).unwrap(), elf);
    let bench = mcu.sim.component_add("pull-ups", None);
    mcu.sim.rails_set(bench, mcu.rails);
    for name in [LINES.0, LINES.1] {
        let net = mcu.pad(name).unwrap();
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::PullUp);
    }
    mcu
}

/// `mcu` run to `time`.
fn run_to(mcu: &mut Standalone, time: Time) {
    let stop = mcu.advance_to(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// What went over the bus, as [`crate::i2c::tests`] decodes it.
fn decoded(mcu: &Standalone) -> Vec<String> {
    decoded_on(mcu, LINES)
}

/// eUSCI_B0's fault that `mcu` stops with within 10 ms.
fn fault_of(mut mcu: Standalone) -> PeripheralFault {
    fault_by(&mut mcu, Time::from_ms(10))
}

/// eUSCI_B0's fault that `mcu` stops with by `time`.
fn fault_by(mcu: &mut Standalone, time: Time) -> PeripheralFault {
    let fault = of_u1(mcu.advance_to(time).unwrap_err());
    let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
    assert_eq!(peripheral, "eUSCI_B0", "{fault:?}");
    fault
}

fn undefined(elf: &[u8]) -> bool {
    matches!(fault_of(board(elf)), PeripheralFault::Undefined { .. })
}

fn unmodelled(elf: &[u8]) -> bool {
    matches!(fault_of(board(elf)), PeripheralFault::Unmodelled { .. })
}

// ---- master ----

/// "Tests talk I2C to a PCF8574": the master writes A5h to it, which its
/// port shows, and reads the port back, each with UCASTPx = 10b and
/// UCB0TBCNT = 1, so that the byte counter makes the STOP, of a receiver
/// after a NACK. UCTXIFG0 "is set as many times as defined in UCBxTBCNT",
/// once at the START: not again as A5h moves to the shift register. Each
/// STOP sets UCSTPIFG in master mode too, and UCBCNTIFG is set as the count
/// reaches UCB0TBCNT, which UCB0STATW's high byte gives. SLAU445I sections
/// 24.3.5.2.1, 24.3.5.2.2, 24.3.8 and 24.3.11.1, table 24-2, SCPS068J section
/// 8.4.
#[test]
fn the_master_writes_and_reads_a_pcf8574() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #0x0008, &0x0542
         mov #12, &0x0546
         mov #1, &0x054a
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x12, &0x0540
     ready:
         bit #0x02, &0x056c
         jz ready
         mov #0xa5, &0x054e
     stop:
         bit #0x08, &0x056c
         jz stop
         mov &0x056c, r8
         bic #0x4048, &0x056c
         bic #0x10, &0x0540
         bis #0x02, &0x0540
     received:
         bit #0x01, &0x056c
         jz received
         mov &0x054c, r5
     stopped:
         bit #0x08, &0x056c
         jz stopped
         mov &0x0548, r6
         mov &0x056c, r7
         jmp ."
    ));
    let p = with_pcf8574_on(&mut mcu, LINES);
    run_to(&mut mcu, Time::from_ms(4));
    let shown = p
        .iter()
        .enumerate()
        .fold(0, |byte, (bit, &net)| byte | u16::from(mcu.nets().level(net) == Level::High) << bit);
    assert_eq!(shown, 0xA5);
    assert_eq!(decoded(&mcu), ["S", "40+", "A5+", "P", "S", "41+", "A5-", "P"]);
    assert_eq!(r(&mcu, 8), 0x4048, "UCBIT9IFG, UCSTPIFG and UCBCNTIFG, without UCTXIFG0");
    assert_eq!(r(&mcu, 5), 0xA5);
    assert_eq!(r(&mcu, 6), 0x0100, "one byte counted, the bus free");
    assert_eq!(r(&mcu, 7), 0x4048, "UCBIT9IFG of the read, UCSTPIFG and UCBCNTIFG");
}

/// The master's SCL has UCBRx BRCLKs per bit, half low and half high, for
/// an even UCBRx: "tLOW,MIN = tHIGH,MIN = (UCBRx/2)/fBRCLK". UCTXSTP set
/// with UCTXSTT makes the STOP after a NACK of the address, "even if no
/// data was transmitted", and sets UCNACKIFG and UCSTPIFG. UCTXIFG0 stays
/// as the START set it. SLAU445I sections 24.3.5.2.1, 24.3.7 and 24.3.8.2,
/// figure 24-12.
#[test]
fn a_nack_of_the_address_with_uctxstp_set_makes_the_stop() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x16, &0x0540
     stop:
         bit #0x04, &0x0540
         jnz stop
         mov &0x056c, r5
         mov &0x0540, r6
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(3));
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x002A, 0x0FD0));
    let half = 1e12 / 1_048_576.0 * 5.0;
    let scl = transitions(&mcu, LINES.0);
    for pair in scl[..19].windows(2) {
        assert!(((pair[1] - pair[0]).as_ps() as f64 - half).abs() < 1e3, "{scl:?}");
    }
}

/// "If the slave does not acknowledge the transmitted data", UCNACKIFG is
/// set and "Any set UCTXSTT or UCTXSTP is also discarded": the master holds
/// SCL low until UCTXSTP is set again. SLAU445I section 24.3.5.2.1.
#[test]
fn a_nack_of_a_character_discards_uctxstp() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x12, &0x0540
     ready:
         bit #0x02, &0x056c
         jz ready
         mov #0xa5, &0x054e
     moved:
         bit #0x02, &0x056c
         jz moved
         bis #0x04, &0x0540
     nack:
         bit #0x20, &0x056c
         jz nack
         mov &0x0540, r5
         mov #500, r8
     delay:
         dec r8
         jnz delay
         bis #0x04, &0x0540
     stop:
         bit #0x04, &0x0540
         jnz stop
         jmp ."
    ));
    with_target_on(&mut mcu, LINES, &[true, false]);
    run_to(&mut mcu, Time::from_ms(6));
    assert_eq!(decoded(&mcu), ["S", "40+", "A5-", "P"]);
    assert_eq!(r(&mcu, 5) & 0x06, 0, "UCTXSTP and UCTXSTT discarded");
    let longest = spans(&transitions(&mcu, LINES.0)).into_iter().max();
    assert!(longest.is_some_and(|us| us > 1000), "{longest:?}");
}

/// UCSTPNACK "allows to make the eUSCI_B master acknowledge the last byte
/// in master receiver mode as well": the byte counter's STOP follows an
/// ACK. The PCF8574's port is high after power-on. SLAU445I table 24-5.
#[test]
fn ucstpnack_acknowledges_a_receivers_last_byte() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #0x0028, &0x0542
         mov #12, &0x0546
         mov #2, &0x054a
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x02, &0x0540
     first:
         bit #0x01, &0x056c
         jz first
         mov &0x054c, r5
     second:
         bit #0x01, &0x056c
         jz second
         mov &0x054c, r6
         jmp ."
    ));
    with_pcf8574_on(&mut mcu, LINES);
    run_to(&mut mcu, Time::from_ms(4));
    assert_eq!(decoded(&mcu), ["S", "41+", "FF+", "FF+", "P"]);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0xFF, 0xFF));
}

/// UCBIT9IFG "is generated each time the eUSCI_B is transferring the
/// nineth clock cycle of a byte of data", and "is not set for address
/// information": not by the time UCTXSTT clears after the address, and set
/// while SCL is low before the ninth rising edge of the character. With
/// UCBRx = 40 each half is 20 BRCLKs. SLAU445I table 24-2.
#[test]
fn ucbit9ifg_marks_the_ninth_clock_of_a_character() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #0x0008, &0x0542
         mov #40, &0x0546
         mov #1, &0x054a
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x12, &0x0540
     ready:
         bit #0x02, &0x056c
         jz ready
         mov #0xa5, &0x054e
     started:
         bit #0x02, &0x0540
         jnz started
         mov &0x056c, r5
     bit9:
         bit #0x4000, &0x056c
         jz bit9
         mov.b &0x0200, r6
         jmp ."
    ));
    with_acknowledger_on(&mut mcu, LINES);
    run_to(&mut mcu, Time::from_ms(5));
    assert_eq!(decoded(&mcu), ["S", "40+", "A5+", "P"]);
    assert_eq!(r(&mcu, 5) & 0x4000, 0, "not for the address");
    assert_eq!(r(&mcu, 6) & 0x08, 0, "SCL low");
}

/// eUSCI_B's flags "are not cleared automatically": UCSTPIFG, which the
/// master's STOP set, is still set after the next START. SLAU445I section
/// 24.3.11, table 24-2.
#[test]
fn a_start_leaves_ucstpifg_set() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x16, &0x0540
     stop:
         bit #0x04, &0x0540
         jnz stop
         mov &0x056c, r4
         bis #0x12, &0x0540
     started:
         bit #0x02, &0x0540
         jnz started
         mov &0x056c, r5
         bis #0x04, &0x0540
         jmp ."
    ));
    with_acknowledger_on(&mut mcu, LINES);
    run_to(&mut mcu, Time::from_ms(4));
    assert_eq!(decoded(&mcu), ["S", "40+", "P", "S", "40+", "P"]);
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (0x000A, 0x000A));
}

/// A master between transfers goes on with the new SMCLK, and one that takes
/// SCL above SLASE59F's fSCL of 400 kHz is undefined, as at the release from
/// reset: UCBRx = 8 makes 250 kHz of SMCLK from the FLL at 16 MHz, SLAU445I
/// section 3.2.11.1, with DIVS = /8, and 500 kHz once DIVS = /4 in CSCTL5,
/// table 3-9.
#[test]
fn a_change_of_smclk_that_takes_scl_above_fscl_is_undefined() {
    let fault = fault_of(board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0xa510, &0x01a0
         bis #0x40, sr
         mov #0x10, &0x0186
         mov #0, &0x0180
         mov #0x003b, &0x0182
         mov #487, &0x0184
         nop
         nop
         nop
         bic #0x40, sr
     lock:
         bit #0x0300, &0x018e
         jnz lock
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x0030, &0x018a
         mov #0x0fc1, &0x0540
         mov #8, &0x0546
         bic #1, &0x0540
         mov #0x0020, &0x018a
         jmp ."
    )));
    let what = "an SCL above SLASE59F's fSCL of 400 kHz";
    assert_eq!(fault, PeripheralFault::Undefined { what });
}

// ---- slave ----

/// The own addresses: "UCBxI2COA3 has the highest priority if the address
/// received on the bus matches more than one", and UCBxI2COA0 compares under
/// UCBxADDMASK, here 40h to 4Fh. Each sets its own UCRXIFGx, and
/// UCBxADDRX keeps the address. 50h is none of them. The program clears
/// UCSTPIFG after each STOP. SLAU445I sections 24.3.9.1 and 24.3.9.2, table
/// 24-15.
#[test]
fn the_own_address_first_in_priority_takes_the_character() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0440, &0x0554
         mov #0x03f0, &0x055e
         mov #0x0449, &0x0556
         mov #0x044b, &0x055a
         bic #1, &0x0540
     three:
         bit #0x1000, &0x056c
         jz three
         mov &0x054c, r4
         mov &0x055c, r5
         call #stop
     one:
         bit #0x0100, &0x056c
         jz one
         mov &0x054c, r6
         mov &0x055c, r7
         call #stop
     zero:
         bit #0x0001, &0x056c
         jz zero
         mov &0x054c, r8
         mov &0x055c, r9
         call #stop
         jmp .
     stop:
         bit #0x08, &0x056c
         jz stop
         bic #0x08, &0x056c
         ret"
    ));
    let acks = controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        let mut acks = Vec::new();
        for (address, byte) in [(0x4B, 0x12), (0x49, 0x34), (0x45, 0x56), (0x50, 0x78)] {
            bus.start().await;
            acks.push(bus.send(address << 1).await);
            if acks.last() == Some(&true) {
                acks.push(bus.send(byte).await);
            }
            bus.stop().await;
            bus.cx.delay(Time::from_us(200)).await;
        }
        acks
    });
    assert_eq!(acks, [true, true, true, true, true, true, false]);
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (0x12, 0x4B));
    assert_eq!((r(&mcu, 6), r(&mcu, 7)), (0x34, 0x49));
    assert_eq!((r(&mcu, 8), r(&mcu, 9)), (0x56, 0x45));
}

/// A slave transmitter addressed at UCBxI2COA2 sets UCTXIFG2, and UCTR,
/// and sends what UCB0TXBUF gets. SLAU445I sections 24.3.5.1.1 and
/// 24.3.11.1.
#[test]
fn a_slave_transmitter_flags_the_own_address_it_answers() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         mov #0x044a, &0x0558
         bic #1, &0x0540
     addressed:
         bit #0x0800, &0x056c
         jz addressed
         mov &0x056c, r4
         mov &0x0540, r5
         mov #0xa5, &0x054e
         jmp ."
    ));
    let byte = controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        assert!(bus.send(0x95).await, "the address acknowledged");
        let byte = bus.receive(false).await;
        bus.stop().await;
        byte
    });
    assert_eq!(byte, 0xA5);
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (0x0804, 0x07D0));
}

/// A slave receiver takes each character, and the byte counter counts them
/// from the START, without the address. With UCASTPx = 01b it sets
/// UCBCNTIFG at the second bit of the character that reaches UCB0TBCNT, not
/// before. The STOP sets UCSTPIFG and leaves UCSTTIFG. SLAU445I sections
/// 24.3.5.1.2, 24.3.8 and 24.3.8.1.
#[test]
fn a_slave_counts_the_characters_it_receives() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0004, &0x0542
         mov #2, &0x054a
         mov #0x0448, &0x0554
         bic #1, &0x0540
     first:
         bit #0x01, &0x056c
         jz first
         mov &0x056c, r4
         mov &0x054c, r5
     second:
         bit #0x01, &0x056c
         jz second
         mov &0x054c, r6
     third:
         bit #0x01, &0x056c
         jz third
         mov &0x054c, r7
     stop:
         bit #0x08, &0x056c
         jz stop
         mov &0x056c, r8
         mov &0x0548, r9
         jmp ."
    ));
    let acks = controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        let mut acks = Vec::new();
        for byte in [0x90, 0x12, 0x34, 0x56] {
            acks.push(bus.send(byte).await);
        }
        bus.stop().await;
        bus.wait().await;
        acks
    });
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(acks, [true; 4]);
    // UCBIT9IFG comes at the start of the ninth clock, UCRXIFG0 at its end.
    assert_eq!(r(&mcu, 4), 0x4005, "UCBIT9IFG, UCSTTIFG and UCRXIFG0");
    assert_eq!((r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x12, 0x34, 0x56));
    assert_eq!(r(&mcu, 8), 0x404C, "UCBIT9IFG, UCSTTIFG, UCSTPIFG and UCBCNTIFG");
    assert_eq!(r(&mcu, 9), 0x0300);
}

/// UCGCEN makes the slave answer the general call, address 0, which sets
/// With UCASTPx = 00b UCBxTBCNT is a don't care: the counter still counts
/// in UCBxSTATW, but UCBCNTIFG stays clear. SLAU445I section 24.3.8.1 and
/// table 24-4.
#[test]
fn ucbcntifg_needs_ucastpx_01b_or_10b() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #2, &0x054a
         mov #0x0448, &0x0554
         bic #1, &0x0540
     stop:
         bit #0x01, &0x056c
         jz empty
         mov &0x054c, r5
     empty:
         bit #0x08, &0x056c
         jz stop
         mov &0x056c, r8
         mov &0x0548, r9
         jmp ."
    ));
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        for byte in [0x90, 0x12, 0x34, 0x56] {
            bus.send(byte).await;
        }
        bus.stop().await;
    });
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(r(&mcu, 8) & 0x0040, 0, "UCBCNTIFG");
    assert_eq!(r(&mcu, 9), 0x0300);
}

/// UCBIT9IFG marks characters that eUSCI_B sends or takes, not those of a
/// transfer to another slave. SLAU445I table 24-2.
#[test]
fn ucbit9ifg_is_clear_for_a_transfer_to_another_slave() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         bic #1, &0x0540
         mov #2000, r8
     delay:
         dec r8
         jnz delay
         mov &0x056c, r5
         jmp ."
    ));
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        for byte in [0xA0, 0x12, 0x34] {
            bus.send(byte).await;
        }
        bus.stop().await;
    });
    run_to(&mut mcu, Time::from_ms(10));
    assert_eq!(decoded(&mcu), ["S", "A0-", "12-", "34-", "P"]);
    assert_eq!(r(&mcu, 5) & 0x4000, 0, "UCBIT9IFG");
}

/// UCGC. SLAU445I section 24.3.5.1, tables 24-7 and 24-11.
#[test]
fn ucgcen_makes_the_slave_answer_the_general_call() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x8448, &0x0554
         bic #1, &0x0540
     first:
         bit #0x01, &0x056c
         jz first
         mov &0x0548, r4
         mov &0x054c, r5
         jmp ."
    ));
    let acks = controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x00).await, bus.send(0x12).await];
        bus.stop().await;
        acks
    });
    assert_eq!(acks, [true; 2]);
    assert_eq!((r(&mcu, 4) & 0x20, r(&mcu, 5)), (0x20, 0x12));
}

/// `elf` run to 10 ms as the slave at 48h, with a controller that addresses
/// it twice, and after the second address holds the bus for 9 ms.
fn after_a_second_address(elf: &[u8]) -> Result<Stop, Fault> {
    let mut mcu = board(elf);
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        bus.send(0x90).await;
        bus.stop().await;
        bus.start().await;
        bus.send(0x90).await;
        // The next STOP sets UCSTPIFG again.
        bus.cx.delay(Time::from_ms(9)).await;
        bus.stop().await;
    });
    mcu.advance_to(Time::from_ms(10))
}

/// SLAU445I figure 24-10 clears UCSTPIFG as a slave's address comes, and
/// section 24.3.11 says that the flags "are not cleared automatically":
/// left set from the last STOP, UCSTPIFG holds no defined value after, and
/// a read of UCB0IFG is a finding.
#[test]
fn reading_ucstpifg_after_the_next_address_is_a_finding() {
    let Err(fault) = after_a_second_address(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         bic #1, &0x0540
         mov #2000, r8
     delay:
         dec r8
         jnz delay
         mov &0x056c, r5
         jmp ."
    )) else {
        panic!("no finding")
    };
    let ComponentFault::Finding { kind, .. } = of_u1(fault) else { panic!("not a finding") };
    assert_eq!(kind, FindingKind::UndefinedRegister);
}

/// A write of UCB0IFG gives UCSTPIFG its value again, after which a read is
/// no finding.
#[test]
fn writing_ucb0ifg_gives_ucstpifg_a_value() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         bic #1, &0x0540
         mov #2000, r8
     delay:
         dec r8
         jnz delay
         mov #0, &0x056c
         mov &0x056c, r5
         jmp ."
    );
    let stop = after_a_second_address(elf);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// Enabling UCSTPIE while UCSTPIFG holds no defined value leaves open
/// whether the interrupt comes, which faults.
#[test]
fn enabling_ucstpie_while_ucstpifg_has_no_value_faults() {
    let Err(fault) = after_a_second_address(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         bic #1, &0x0540
         mov #2000, r8
     delay:
         dec r8
         jnz delay
         mov #0x08, &0x056a
         jmp ."
    )) else {
        panic!("no fault")
    };
    assert!(matches!(
        of_u1(fault),
        ComponentFault::Peripheral { fault: PeripheralFault::Undefined { .. }, .. }
    ));
}

/// UCGLITx sets the longest spike that the input filter suppresses, tSP:
/// up to 600 ns with 00b, which makes two changes of SDA 400 ns apart a
/// finding, and up to 300 ns with 01b, which does not. SLASE59F table 5-19,
/// SLAU445I table 24-1.
#[test]
fn ucglitx_sets_the_spike_that_the_filter_may_suppress() {
    let spike = |elf: &[u8]| {
        let mut mcu = board(elf);
        with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
            bus.sda(false);
            bus.cx.delay(Time::from_ns(400)).await;
            bus.sda(true);
        });
        mcu.advance_to(Time::from_ms(1))
    };
    let Err(fault) = spike(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         bic #1, &0x0540
         jmp ."
    )) else {
        panic!("no finding with UCGLITx = 00b")
    };
    let ComponentFault::Finding { kind, .. } = of_u1(fault) else { panic!("not a finding") };
    assert_eq!(kind, FindingKind::PulseDuration);
    let stop = spike(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0001, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
         jmp ."
    ));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// Two changes of SCL 400 ns apart are a finding whatever SDA does.
/// SLASE59F table 5-19.
#[test]
fn a_pulse_of_scl_shorter_than_tsp_is_a_finding() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         bic #1, &0x0540
         jmp ."
    ));
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.scl(false);
        bus.cx.delay(Time::from_ns(400)).await;
        bus.scl(true);
    });
    let Err(fault) = mcu.advance_to(Time::from_ms(1)) else { panic!("no finding") };
    let ComponentFault::Finding { kind, .. } = of_u1(fault) else { panic!("not a finding") };
    assert_eq!(kind, FindingKind::PulseDuration);
}

/// The filter acts on SDA while SCL is low too, but a pulse there is
/// neither a START nor a STOP and is not sampled, so two changes of SDA
/// 400 ns apart while SCL is low are no finding. SLAU445I section 24.3.6.
#[test]
fn a_pulse_of_sda_while_scl_is_low_is_no_finding() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0448, &0x0554
         bic #1, &0x0540
     wait:
         bit #0x01, &0x056c
         jz wait
         mov &0x054c, r5
         jmp ."
    ));
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        bus.send(0x90).await;
        bus.sda(false);
        bus.cx.delay(Time::from_ns(400)).await;
        bus.sda(true);
        bus.cx.delay(Time::from_us(5)).await;
        bus.send(0x12).await;
        bus.stop().await;
    });
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(decoded(&mcu), ["S", "90+", "12+", "P"]);
    assert_eq!(r(&mcu, 5), 0x12);
}

// ---- registers ----

/// Setting UCSWRST in I2C mode clears UCBxIE and UCBxIFG, here as the write
/// that selects I2C mode leaves it set: UCB0IFG's UCTXIFG, set in SPI mode
/// after a reset, is cleared. UCBxCTLW0's bit 12 is reserved in I2C mode.
/// SLAU445I sections 23.3.1 and 24.3.1, table 24-4.
#[test]
fn ucswrst_in_i2c_mode_clears_ucbxie_and_ucbxifg() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x056c, r4
         mov #0x0002, &0x056a
         mov #0x1fc1, &0x0540
         mov &0x056c, r5
         mov &0x056a, r6
         mov &0x0540, r7
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!((r(&mcu, 4), r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x0002, 0, 0, 0x0FC1));
}

/// "UCTXIFGx is automatically reset if ... the UCALIFG is cleared", by a
/// write of UCB0IFG or by the read of UCB0IV that takes UCALIFG. SLAU445I
/// sections 24.3.11.1 and 24.3.11.5.
#[test]
fn clearing_ucalifg_clears_the_transmit_flags() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         bic #1, &0x0540
         mov #0x0212, &0x056c
         mov &0x056c, r4
         bic #0x10, &0x056c
         mov &0x056c, r5
         mov #0x0012, &0x056c
         mov #0x0010, &0x056a
         mov &0x056e, r6
         mov &0x056c, r7
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!((r(&mcu, 4), r(&mcu, 5), r(&mcu, 6), r(&mcu, 7)), (0x0212, 0, 0x02, 0));
}

/// UCB0IV gives the enabled flag first in priority, UCALIFG 02h, UCSTPIFG
/// 08h, UCRXIFG3 0Ah, UCBCNTIFG 1Ah and UCBIT9IFG 1Eh, and a read clears
/// it. A write "clears all pending Interrupt conditions and flags": those
/// enabled. SLAU445I section 24.3.11.5, table 24-20.
#[test]
fn ucb0iv_gives_the_enabled_i2c_flag_first_in_priority() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         bic #1, &0x0540
         mov #0x7fff, &0x056a
         mov #0x5058, &0x056c
         mov &0x056e, r4
         mov &0x056e, r5
         mov &0x056e, r6
         mov &0x056e, r7
         mov &0x056e, r8
         mov &0x056e, r9
         mov #0x5058, &0x056c
         mov #0x0048, &0x056a
         mov #0, &0x056e
         mov &0x056c, r10
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    let read = [4, 5, 6, 7, 8, 9].map(|n| r(&mcu, n));
    assert_eq!(read, [0x02, 0x08, 0x0A, 0x1A, 0x1E, 0x00]);
    assert_eq!(r(&mcu, 10), 0x5010);
}

// ---- faults ----

/// The automatic STOP settings that SLAU445I leaves open fault: UCASTPx =
/// 11b, which table 24-5 reserves, a slave with UCASTPx = 10b, which only a
/// master has, an automatic STOP after 0 bytes, which section 24.3.8.2 rules
/// out, and UCTXSTP set with UCASTPx = 10b, which table 24-4 calls a don't
/// care for the opposite of what table 24-5 says.
#[test]
fn automatic_stop_settings_that_slau445i_leaves_open_fault() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x000c, &0x0542
         bic #1, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x07c1, &0x0540
         mov #0x0008, &0x0542
         bic #1, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x0008, &0x0542
         bic #1, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x0008, &0x0542
         mov #1, &0x054a
         bic #1, &0x0540
         bis #0x04, &0x0540
         jmp ."
    )));
}

/// What else SLAU445I leaves open faults: a master addressing its own
/// enabled address, which section 24.3.5.2 calls unpredictable, a write to
/// UCBxSTATW or UCBxADDRX, which table 24-3 makes read-only, and UCBxIE or
/// UCBxIFG written in reset.
#[test]
fn settings_that_slau445i_leaves_open_fault() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x0420, &0x0554
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x12, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0fc1, &0x0540
         mov #0, &0x0548
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0, &0x055c
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x0001, &0x056a
         bic #1, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x0001, &0x056c
         bic #1, &0x0540
         jmp ."
    )));
}

/// Addresses 20h as a master on UCLKI, UCSSELx 00b, SLAU445I table 24-4,
/// with UCBRx = 40, and then sleeps in LPM3 with CSCTL8's SMCLKREQEN clear,
/// which stops SMCLK, SLAU445I section 3.2.12. P1SEL0.1 gives P1.1 to
/// UCB0CLK, SLASE59F tables 6-7 and 6-17.
const ADDRESSES_ON_UCLKI: &[u8] = msp430_asm!(
    cpu = "msp430x",
    base = "0xc400",
    "mov #0x5a80, &0x01cc
     mov #0x0000, &0x0190
     bis.b #0x0e, &0x020a
     bic #1, &0x0130
     mov #0x0f01, &0x0540
     mov #40, &0x0546
     mov #0x20, &0x0560
     bic #1, &0x0540
     bis #0x16, &0x0540
     bis #0x00d0, sr
     jmp ."
);

/// [`board`] with `elf` and a clock of `hz` from 0 s at P1.1, UCB0CLK, from
/// a driver on the board, which it gives too.
fn on_uclki(elf: &[u8], hz: u64) -> (Standalone, DriverId) {
    let mut mcu = board(elf);
    let net = mcu.pad("P1.1").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO)));
    (mcu, driver)
}

/// A clock of 4 MHz at UCLKI with UCBRx = 40 gives halves of SCL of 20 of its
/// cycles, 5 µs, SLAU445I section 24.3.7, without waiting for the FLL. No
/// low-power mode stops it: the master goes on in LPM3.
#[test]
fn a_master_on_uclki_times_scl_from_the_clock_at_ucb0clk() {
    let (mut mcu, _) = on_uclki(ADDRESSES_ON_UCLKI, 4_000_000);
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
    let scl = transitions(&mcu, LINES.0);
    for pair in scl[..19].windows(2) {
        assert!(((pair[1] - pair[0]).as_ps() as f64 - 5e6).abs() < 1e3, "{scl:?}");
    }
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// SLASE59F table 5-19 gives feUSCI as 16 MHz at most for UCLK: 20 MHz at
/// UCB0CLK is a finding, here with UCBRx = 200 for 100 kHz.
#[test]
fn a_clock_at_uclki_above_feusci_is_a_finding() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0e, &0x020a
         bic #1, &0x0130
         mov #0x0f01, &0x0540
         mov #200, &0x0546
         bic #1, &0x0540
         jmp ."
    );
    let (mut mcu, _) = on_uclki(elf, 20_000_000);
    let fault = of_u1(mcu.advance_to(Time::from_ms(1)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::ClockFrequency, "eUSCI_B's UCLKI"));
}

/// A change of the clock at UCLKI is followed, as the master counts its
/// rises: from 4 MHz to 2 MHz while it addresses, after which the halves of
/// SCL are 20 cycles of the new clock, 10 µs.
#[test]
fn a_change_of_the_clock_at_uclki_is_followed() {
    let (mut mcu, driver) = on_uclki(ADDRESSES_ON_UCLKI, 4_000_000);
    let at = Time::from_us(80);
    mcu.driver_schedule(driver, Drive::Clock(Square::new(Frequency::from_hz(2_000_000), at)), at);
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
    let scl = transitions(&mcu, LINES.0);
    let after: Vec<Time> = scl.into_iter().filter(|&t| t > at + Time::from_us(20)).collect();
    assert!(after.len() > 4, "{after:?}");
    for pair in after[..4].windows(2) {
        assert!(((pair[1] - pair[0]).as_ps() as f64 - 10e6).abs() < 1e3, "{after:?}");
    }
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// [`board`] with `elf` and a driver on the board at P1.1, UCB0CLK, which
/// it gives too.
fn with_uclki_driver(elf: &[u8]) -> (Standalone, DriverId) {
    let mut mcu = board(elf);
    let net = mcu.pad("P1.1").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    (mcu, driver)
}

/// UCLKI is the rises at UCB0CLK, which need not be a clock's: with uneven
/// pulses each half of SCL is 20 of them, about 20 µs, and the master pulls
/// SCL low at their rises, between MCLK's edges, in LPM3 too.
#[test]
fn a_master_on_uclki_times_scl_from_pulses_at_ucb0clk() {
    let (mut mcu, driver) = with_uclki_driver(ADDRESSES_ON_UCLKI);
    let rises =
        pulses(&mut mcu, driver, (Time::from_ns(1_123), Time::from_ms(2)), Time::from_ns(200));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
    let history = mcu.nets().history(mcu.pad(LINES.0).unwrap());
    let falls =
        history.windows(2).filter(|pair| pair[0].1 == Level::High && pair[1].1 == Level::Low);
    let falls: Vec<Time> = falls.map(|pair| pair[1].0).collect();
    assert_eq!(falls.len(), 10, "{falls:?}");
    assert!(falls.iter().all(|t| rises.binary_search(t).is_ok()), "{falls:?}");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// A pulse at UCLKI shorter than 40 % of a period of feUSCI, 16 MHz, 25 ns, is
/// a finding, as the 50 % ± 10 % duty cycle of SLASE59F table 5-19 allows no
/// less.
#[test]
fn a_pulse_at_uclki_shorter_than_feusci_allows_is_a_finding() {
    let (mut mcu, driver) = with_uclki_driver(ADDRESSES_ON_UCLKI);
    pulses(&mut mcu, driver, (Time::from_us(50), Time::from_us(60)), Time::from_ns(20));
    let fault = of_u1(mcu.advance_to(Time::from_us(100)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::PulseDuration, "eUSCI_B's UCLKI"));
}

/// fSCL is 400 kHz at most, SLASE59F table 5-19: pulses at 2 MHz, within
/// feUSCI, give a period of SCL of 2 µs with UCBRx = 4, which is a finding.
#[test]
fn an_scl_that_uclkis_pulses_make_faster_than_fscl_is_a_finding() {
    let (mut mcu, driver) = with_uclki_driver(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0e, &0x020a
         bic #1, &0x0130
         mov #0x0f01, &0x0540
         mov #4, &0x0546
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x16, &0x0540
         jmp ."
    ));
    mcu.drive(driver, Drive::Low);
    for k in 0..200 {
        let at = Time::from_us(50) + Time::from_ns(500 * k);
        mcu.driver_schedule(driver, Drive::High, at);
        mcu.driver_schedule(driver, Drive::Low, at + Time::from_ns(200));
    }
    let fault = of_u1(mcu.advance_to(Time::from_us(200)).unwrap_err());
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::ClockFrequency, "an I2C master's SCL"));
}

/// UCLKI at P1.1 reaches eUSCI_B0 only while P1SEL0.1 gives the pin to it,
/// SLASE59F table 6-17: counting it otherwise has no model.
#[test]
fn a_master_on_uclki_at_a_pin_its_port_keeps_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov #0x0f01, &0x0540
         mov #10, &0x0546
         bic #1, &0x0540
         jmp ."
    );
    let (mut mcu, _) = on_uclki(elf, 4_000_000);
    let what = "eUSCI_B counting UCLKI at a pin that its port does not give to eUSCI_B";
    let fault = fault_by(&mut mcu, Time::from_ms(1));
    assert_eq!(fault, PeripheralFault::Unmodelled { what });
}

/// UCETXINT is "Only in slave mode", and with it "the slave addresses defined
/// in UCxI2COA1 to UCxI2COA3 must be disabled". SLAU445I section 24.3.9.2
/// does not say which byte of a 10-bit own address UCSWACK leaves to the
/// software. UCTXACK is set "After the UCSTTIFG has been set", with UCSWACK.
/// All are undefined otherwise. SLAU445I tables 24-4 and 24-5.
#[test]
fn what_slau445i_rules_out_for_the_software_acknowledge_and_ucetxint_faults() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x07c1, &0x0540
         mov #0x0100, &0x0542
         mov #0x0448, &0x0554
         mov #0x0449, &0x0556
         bic #1, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0fc1, &0x0540
         mov #0x0100, &0x0542
         mov #10, &0x0546
         bic #1, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x87c1, &0x0540
         mov #0x0010, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
         jmp ."
    )));
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0010, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
         bis #0x20, &0x0540
         jmp ."
    )));
}

/// With SMCLKREQEN clear, LPM3 stops SMCLK, SLAU445I section 3.2.12, which
/// the master needs while it makes a transfer: what it does then has no
/// model. Section 24.3.10.
#[test]
fn lpm3_without_smclkreqen_while_the_master_is_busy_faults() {
    assert!(unmodelled(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov #0x0003, &0x0190
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0fc1, &0x0540
         mov #10, &0x0546
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x12, &0x0540
         bis #0xd0, sr
         jmp ."
    )));
}

// ---- the software acknowledge, the early UCTXIFG0 and the time-out ----

/// With UCETXINT, "UCTXIFG0 is set for each START condition": the slave
/// has UCTXIFG0 set before its address comes, and UCSTTIFG not yet. What
/// UCB0TXBUF gets then goes out after the address. SLAU445I sections
/// 24.3.11.1 and 24.3.11.2, table 24-5.
#[test]
fn ucetxint_sets_uctxifg0_at_the_start() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0100, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
     early:
         bit #0x02, &0x056c
         jz early
         mov &0x056c, r4
         mov #0xa5, &0x054e
         jmp ."
    ));
    let byte = controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        assert!(bus.send(0x91).await, "the address acknowledged");
        let byte = bus.receive(false).await;
        bus.stop().await;
        byte
    });
    assert_eq!(byte, 0xA5);
    assert_eq!(r(&mcu, 4), 0x0002, "UCTXIFG0 without UCSTTIFG");
}

/// With UCSWACK, an address that matches UCB0I2COA0 under UCB0ADDMASK holds
/// SCL low until UCB0CTL1 is written: with UCTXACK set the slave
/// acknowledges it, and UCTXACK clears itself, and without it the slave
/// answers with a NACK. The software reads the address from UCB0ADDRX.
/// SLAU445I sections 24.3.7.2 and 24.3.9.2, tables 24-4 and 24-5.
#[test]
fn ucswack_leaves_the_address_acknowledge_to_uctxack() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0010, &0x0542
         mov #0x0448, &0x0554
         mov #0x03fe, &0x055e
         bic #1, &0x0540
     first:
         bit #0x04, &0x056c
         jz first
         bic #0x04, &0x056c
         mov &0x055c, r4
         mov &0x0548, r9
         bis #0x20, &0x0540
     received:
         bit #0x01, &0x056c
         jz received
         mov &0x054c, r5
         mov &0x0540, r6
     stop:
         bit #0x08, &0x056c
         jz stop
         bic #0x08, &0x056c
     second:
         bit #0x04, &0x056c
         jz second
         mov &0x055c, r7
         bic #0x20, &0x0540
         jmp ."
    ));
    let acks = controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        let mut acks = vec![bus.send(0x48 << 1).await, bus.send(0x12).await];
        bus.stop().await;
        bus.cx.delay(Time::from_us(200)).await;
        bus.start().await;
        acks.push(bus.send(0x49 << 1).await);
        bus.stop().await;
        acks
    });
    assert_eq!(acks, [true, true, false]);
    assert_eq!((r(&mcu, 4), r(&mcu, 5), r(&mcu, 7)), (0x48, 0x12, 0x49));
    assert_eq!(r(&mcu, 9) & 0x40, 0x40, "UCSCLLOW while the address waits");
    assert_eq!(r(&mcu, 6), 0x07C0, "UCTXACK cleared after the acknowledge");
}

/// "If the user selects manual acknowledge of slave addresses, TXIFG is set
/// if the slave is addressed as a transmitter": UCTXIFG0 comes with
/// UCSTTIFG, and after UCTXACK the slave holds SCL low until UCB0TXBUF is
/// written: "Then the address is acknowledged", so that SCL is low from the
/// address's eighth bit to its acknowledge. SLAU445I sections 24.3.5.1.1 and
/// 24.3.9.2.
#[test]
fn ucswack_sets_uctxifg0_of_a_slave_transmitter() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0010, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
     addressed:
         bit #0x04, &0x056c
         jz addressed
         mov &0x056c, r4
         bis #0x20, &0x0540
         mov #100, r8
     delay:
         dec r8
         jnz delay
         mov #0xa5, &0x054e
         jmp ."
    ));
    let byte = controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        assert!(bus.send(0x91).await, "the address acknowledged");
        let byte = bus.receive(false).await;
        bus.stop().await;
        byte
    });
    assert_eq!(byte, 0xA5);
    assert_eq!(r(&mcu, 4), 0x0006, "UCSTTIFG and UCTXIFG0");
    let spans = spans(&transitions(&mcu, LINES.0));
    let longest = spans.iter().enumerate().max_by_key(|&(_, &us)| us).map(|(k, _)| k);
    assert_eq!(longest, Some(16), "SCL held from the eighth bit's fall: {spans:?}");
}

/// "If the clock has been low longer than the time defined with the UCCLTO
/// bits and the eUSCI_B was actively receiving or transmitting, the
/// UCCLTOIFG is set", "only once, even if the clock is stretched a multiple
/// of the time": with UCCLTOx = 01b, 135000 cycles of MODCLK at its 4.8 MHz,
/// 28.125 ms after SCL fell, and not again in the 70 ms that it stays low.
/// SLAU445I section 24.3.7.3, table 24-5, SLASE59F table 5-9.
#[test]
fn ucclto_flags_scl_held_low_once() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0, &0x0202
         bis.b #0x01, &0x0204
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0040, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
     wait:
         bit #0x80, &0x056c
         jz wait
         xor.b #0x01, &0x0202
         inc r5
         bic #0x80, &0x056c
         jmp wait"
    ));
    controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        assert!(bus.send(0x90).await, "the address acknowledged");
        bus.cx.delay(Time::from_ms(70)).await;
        assert!(bus.send(0x12).await, "the character acknowledged");
        bus.stop().await;
    });
    assert_eq!(r(&mcu, 5), 1);
    let scl = transitions(&mcu, LINES.0);
    let fell = scl.iter().copied().rfind(|&time| time < Time::from_ms(10)).unwrap();
    let flagged = transitions(&mcu, "P1.0")[0] - fell;
    let due = Time::from_ps(135_000 * 1_000_000_000_000 / 4_800_000);
    assert!(flagged > due && flagged < due + Time::from_us(20), "{flagged:?}");
}

/// The time-out counts while SCL is low: SCL held high for 40 ms in the
/// first bit of a character does not set UCCLTOIFG. SLAU445I section
/// 24.3.7.3.
#[test]
fn ucclto_counts_only_while_scl_is_low() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0040, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
     copy:
         mov &0x056c, r5
         jmp copy"
    ));
    controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        assert!(bus.send(0x90).await, "the address acknowledged");
        bus.sda(false);
        bus.wait().await;
        bus.scl_release().await;
        bus.cx.delay(Time::from_ms(40)).await;
        bus.scl(false);
        bus.wait().await;
        for bit in (0..7).rev() {
            bus.clock(0x12 >> bit & 1 != 0).await;
        }
        assert_eq!(bus.clock(true).await, Level::Low, "the character acknowledged");
        bus.stop().await;
    });
    assert_eq!(r(&mcu, 5) & 0x0080, 0, "UCCLTOIFG clear");
}

/// The time-out flags only a transfer that the eUSCI_B takes part in: not
/// SCL held low after another slave's address. SLAU445I section 24.3.7.3.
#[test]
fn ucclto_leaves_a_transfer_to_another_slave_alone() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0040, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
     copy:
         mov &0x056c, r5
         jmp copy"
    ));
    with_acknowledger_on(&mut mcu, LINES);
    controlled_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        bus.send(0x50 << 1).await;
        bus.cx.delay(Time::from_ms(40)).await;
        bus.stop().await;
    });
    assert_eq!(r(&mcu, 5) & 0x0080, 0, "UCCLTOIFG clear");
}

/// A slave with UCCLTOx = 01b that, once addressed, sleeps in LPM3 until the
/// watchdog's interval, vector 51, wakes it after 64 cycles of the VLO.
/// SLASE59F table 6-4.
const WOKEN_BY_THE_WATCHDOG: &[u8] = msp430_asm!(
    cpu = "msp430x",
    base = "0xc400",
    "mov #0x3000, sp
     mov #0x5a80, &0x01cc
     bis.b #0x0c, &0x020a
     bic #1, &0x0130
     mov #0x07c1, &0x0540
     mov #0x0040, &0x0542
     mov #0x0448, &0x0554
     bic #1, &0x0540
 addressed:
     bit #0x04, &0x056c
     jz addressed
     mov #0x5ad7, &0x01cc
     mov #0x5a5f, &0x01cc
     bis #0x01, &0x0100
     bis #0xd8, sr
     mov #0x5ad7, &0x01cc
     jmp .
 isr:
     bic #0x00f0, 0(sp)
     reti
     .section .vectors, \"a\"
     .space 2 * 51
     .word isr
     "
);

/// SLAU445I section 24.3.7.3 does not say whether the time-out counts while
/// a slave takes an address, and SLASE59F table 6-1 has MODCLK off in LPM3,
/// which the section does not say the time-out requests: both are
/// undefined, the second also where the chip wakes before the time-out:
/// whether SCL falls before or after it sleeps.
#[test]
fn a_time_out_in_an_address_or_through_lpm3_is_undefined() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0040, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
         jmp ."
    ));
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        for _ in 0..4 {
            bus.clock(true).await;
        }
        bus.scl(false);
        bus.cx.delay(Time::from_ms(40)).await;
    });
    assert!(matches!(fault_by(&mut mcu, Time::from_ms(50)), PeripheralFault::Undefined { .. }));
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0040, &0x0542
         mov #0x0448, &0x0554
         bic #1, &0x0540
         bis #0xd0, sr
         jmp ."
    ));
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        bus.send(0x90).await;
        bus.cx.delay(Time::from_ms(40)).await;
    });
    assert!(matches!(fault_by(&mut mcu, Time::from_ms(50)), PeripheralFault::Undefined { .. }));
    for pause in [Time::ZERO, Time::from_ms(1)] {
        let mut mcu = board(WOKEN_BY_THE_WATCHDOG);
        with_controller_on(&mut mcu, (LINES, Time::from_us(200)), move |bus| async move {
            bus.start().await;
            bus.send(0x90).await;
            if pause > Time::ZERO {
                bus.scl_release().await;
                bus.cx.delay(pause).await;
                bus.scl(false);
            }
            bus.cx.delay(Time::from_ms(40)).await;
        });
        let fault = fault_by(&mut mcu, Time::from_ms(50));
        assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{pause:?}");
    }
}

/// The general call matches UCB0I2COA0's UCGCEN, and SLAU445I section
/// 24.3.9.2 does not say whether UCSWACK leaves its acknowledge to the
/// software: undefined.
#[test]
fn the_general_call_with_ucswack_is_undefined() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x07c1, &0x0540
         mov #0x0010, &0x0542
         mov #0x8448, &0x0554
         bic #1, &0x0540
         jmp ."
    ));
    with_controller_on(&mut mcu, (LINES, Time::from_us(200)), |bus| async move {
        bus.start().await;
        bus.send(0x00).await;
        bus.stop().await;
    });
    assert!(matches!(fault_by(&mut mcu, Time::from_ms(5)), PeripheralFault::Undefined { .. }));
}

/// UCSSELx = 01b gives a master MODCLK as BRCLK, SLASE59F table 6-7, at
/// fMODOSC, 4.8 MHz: with UCBRx = 48 each half of SCL is 24 cycles of it,
/// 5 µs, whatever the FLL. SLAU445I section 24.3.7, SLASE59F table 5-9.
#[test]
fn a_master_on_modclk_times_scl_from_fmodosc() {
    let mut mcu = board(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x0f41, &0x0540
         mov #48, &0x0546
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x16, &0x0540
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(1));
    assert_eq!(decoded(&mcu), ["S", "40-", "P"]);
    let scl = transitions(&mcu, LINES.0);
    for pair in scl[..19].windows(2) {
        assert!(((pair[1] - pair[0]).as_ps() as f64 - 5e6).abs() < 1e3, "{scl:?}");
    }
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// SLASE59F table 6-1 has MODCLK off in LPM3, and SLAU445I section 24.3.10
/// does not name it among the clocks that eUSCI_B turns on: a master on
/// MODCLK that is busy in LPM3 is undefined.
#[test]
fn a_master_on_modclk_busy_in_lpm3_is_undefined() {
    assert!(undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0c, &0x020a
         bic #1, &0x0130
         mov #0x0f41, &0x0540
         mov #48, &0x0546
         mov #0x20, &0x0560
         bic #1, &0x0540
         bis #0x12, &0x0540
         bis #0xd0, sr
         jmp ."
    )));
}

//! eUSCI_A0 and eUSCI_B0 of the MSP430FR2433 in SPI mode, at their pins.
//! SLAU445I chapter 23.
//!
//! eUSCI_A0's registers start at 0500h, see [`crate::fr2xx::uart_tests`].
//! eUSCI_B0's are UCB0CTLW0 at 0540h, UCB0BRW at 0546h, UCB0STATW at 0548h,
//! UCB0RXBUF at 054Ch, UCB0TXBUF at 054Eh, UCB0IE at 056Ah, UCB0IFG at 056Ch
//! and UCB0IV at 056Eh, SLASE59F table 6-42. P1SEL0 gives P1.0 to P1.3 to
//! UCB0STE, UCB0CLK, UCB0SIMO and UCB0SOMI, and P1.4, P1.5 and P1.6 to
//! UCA0SIMO, UCA0SOMI and UCA0CLK, table 6-17.
//!
//! The programs stop the watchdog first, clear LOCKLPM5 where they use the
//! pins, and wait for the FLL to lock, which here takes 1 ms, before a master
//! runs on SMCLK at its 1048576 Hz after a reset.

use microsim_asm::msp430_asm;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_parts::logic::hc595::{self, Pins, Timing};

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{config, load, of_u1, r};

/// The chip with `elf` loaded, its FLL locking in 1 ms.
fn chip(elf: &[u8]) -> Standalone {
    load(config().param("tFLL,lock", Time::from_ms(1)).unwrap(), elf)
}

/// `mcu` run to `time`.
fn run_to(mcu: &mut Standalone, time: Time) {
    let stop = mcu.advance_to(time);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// A driver on the chip's pin `name`, as something on the board, which
/// holds it high.
fn bench(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    driver
}

/// The level of the chip's pin `name` at `time`.
fn level_at(mcu: &Standalone, name: &str, time: Time) -> Level {
    mcu.nets().level_at(mcu.pad(name).unwrap(), time)
}

/// The spans between the changes of the chip's pin `name` from high to low
/// or back, in half periods of SMCLK at 1048576 Hz.
fn half_brclks(mcu: &Standalone, name: &str) -> Vec<u64> {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let changes = history.windows(2).filter(|pair| {
        matches!((pair[0].1, pair[1].1), (Level::High, Level::Low) | (Level::Low, Level::High))
    });
    let times: Vec<Time> = changes.map(|pair| pair[1].0).collect();
    let half = |pair: &[Time]| ((pair[1] - pair[0]).as_ps() as f64 * 2.0 * 1048576e-12).round();
    times.windows(2).map(|pair| half(pair) as u64).collect()
}

/// The fault of `peripheral` that `elf` stops with within 10 ms.
fn fault(elf: &[u8], peripheral: &str) -> PeripheralFault {
    let fault = of_u1(chip(elf).advance_to(Time::from_ms(10)).unwrap_err());
    let ComponentFault::Peripheral { peripheral: by, fault } = fault else {
        panic!("not a peripheral's: {fault:?}")
    };
    assert_eq!(by, peripheral, "{fault:?}");
    fault
}

fn undefined(elf: &[u8], peripheral: &str) -> bool {
    matches!(fault(elf, peripheral), PeripheralFault::Undefined { .. })
}

fn unmodelled(elf: &[u8], peripheral: &str) -> bool {
    matches!(fault(elf, peripheral), PeripheralFault::Unmodelled { .. })
}

// ---- master ----

/// A 74HC595 on eUSCI_B0: UCB0SIMO to SER, UCB0CLK to SRCLK and UCB0SOMI
/// from QH′, with P2.3 to RCLK and P2.2 to SRCLR, and OE held low. Also the
/// nets of QA to QH. The programs clear it with SRCLR first.
fn with_hc595(mcu: &mut Standalone) -> [NetId; 8] {
    let pin = |name| mcu.pad(name).unwrap();
    let (ser, srclk, qh_serial) = (pin("P1.2"), pin("P1.1"), pin("P1.3"));
    let (rclk, srclr) = (pin("P2.3"), pin("P2.2"));
    let oe = mcu.sim.net_add("OE");
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(oe, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    let q = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH"].map(|name| mcu.sim.net_add(name));
    let pins = Pins { ser, srclk, srclr, rclk, oe, q, qh_serial };
    let u2 = mcu.sim.component_add("U2", Some("74HC595"));
    mcu.sim.rails_set(u2, mcu.rails);
    hc595::add(&mut mcu.sim.build(u2), pins, Timing::TYPICAL_4V5);
    q
}

/// "Tests talk SPI to a 74HC595": eUSCI_B0's master shifts a byte out MSB
/// first and latches it with RCLK, and receives the byte that was in the
/// 74HC595, from QH′. With UCCKPH set and UCCKPL clear, data is captured at
/// the first edge of each cycle and changed at the second, the rising and
/// the falling one, and the 74HC595 shifts at rising edges of SRCLK.
/// SLAU445I sections 23.3.3 and 23.3.6.1, SCLS041J table 8-1.
#[test]
fn the_master_shifts_bytes_through_a_74hc595() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov.b #0, &0x0203
         bis.b #0x0c, &0x0205
         bis.b #0x0e, &0x020a
         bic #1, &0x0130
         bis.b #0x04, &0x0203
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0xa9c1, &0x0540
         mov #2, &0x0546
         bic #1, &0x0540
         mov.b #0xa5, r4
         call #send
         mov.b r4, r5
         mov.b #0x3c, r4
         call #send
         mov.b r4, r6
         jmp .
     send:
         bit #0x02, &0x056c
         jz send
         mov r4, &0x054e
     wait:
         bit #0x01, &0x056c
         jz wait
         mov &0x054c, r4
         bis.b #0x08, &0x0203
         bic.b #0x08, &0x0203
         ret"
    ));
    let q = with_hc595(&mut mcu);
    run_to(&mut mcu, Time::from_ms(2));
    let shown = q
        .iter()
        .enumerate()
        .fold(0, |byte, (bit, &net)| byte | u16::from(mcu.nets().level(net) == Level::High) << bit);
    assert_eq!(shown, 0x3C, "the second byte latched");
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x00, 0xA5), "what the 74HC595 held");
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// "Odd UCBRx settings result in odd divisions. In this case, the high phase
/// of the bit clock is one BRCLK cycle longer than the low phase": with
/// UCBRx = 3, eUSCI_A0's UCA0CLK is low for one BRCLK and high for two, for
/// each of the eight bits. SLAU445I section 23.3.6.
#[test]
fn an_odd_ucbrx_makes_the_high_phase_a_brclk_longer() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x70, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x2981, &0x0500
         mov #3, &0x0506
         bic #1, &0x0500
         mov #0x55, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    let mut expected = [4, 2].repeat(8);
    expected.pop();
    assert_eq!(half_brclks(&mcu, "P1.6"), expected);
}

/// eUSCI_A0's master sends on UCA0SIMO, P1.4, which it shares with UCA0TXD,
/// and which TXD lets go of in SPI mode. With UCCKPH clear, each bit goes out
/// at the first edge of its cycle, so it holds at the second, SLAU445I
/// figure 23-4: A5h, MSB first.
#[test]
fn eusci_a0s_master_sends_on_its_simo_pin() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x70, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x2981, &0x0500
         mov #4, &0x0506
         bic #1, &0x0500
         mov #0xa5, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    let history = mcu.nets().history(mcu.pad("P1.6").unwrap());
    let falling =
        history.windows(2).filter(|pair| (pair[0].1, pair[1].1) == (Level::High, Level::Low));
    let falling: Vec<Time> = falling.map(|pair| pair[1].0).collect();
    assert_eq!(falling.len(), 8);
    let sent = falling
        .iter()
        .fold(0, |byte, &time| byte << 1 | u8::from(level_at(&mcu, "P1.4", time) == Level::High));
    assert_eq!(sent, 0xA5);
}

/// "With UCBRx = 0 the maximum bit clock that can be generated in master mode
/// is BRCLK": UCA0CLK changes at every half period of SMCLK. SLAU445I section
/// 23.3.6.
#[test]
fn a_ucbrx_of_0_gives_brclk_itself() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x70, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x2981, &0x0500
         mov #0, &0x0506
         bic #1, &0x0500
         mov #0x55, &0x050e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(half_brclks(&mcu, "P1.6"), [1; 15]);
}

/// Between transfers the master goes on with a new SMCLK: DIVS = /1 in
/// CSCTL5 after /8, SLAU445I table 3-9, once UCRXIFG tells that the first
/// byte is in, takes the half periods of UCB0CLK at UCBRx = 4 from 16 BRCLKs
/// at 1048576 Hz to 2 for the second. Section 23.3.6.
#[test]
fn a_change_of_smclk_between_transfers_retimes_the_next() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0e, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x0030, &0x018a
         mov #0x2981, &0x0540
         mov #4, &0x0546
         bic #1, &0x0540
         mov #0x55, &0x054e
     wait:
         bit #1, &0x056c
         jz wait
         clr &0x018a
         mov #0x55, &0x054e
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(3));
    let halves = half_brclks(&mcu, "P1.1");
    assert_eq!(halves.len(), 31, "{halves:?}");
    assert_eq!((&halves[..15], &halves[16..]), (&[32; 15][..], &[4; 15][..]));
}

/// SLAU445I does not say what a transfer does when SMCLK changes during it:
/// DIVS = /2 in CSCTL5 while the master shifts faults.
#[test]
fn a_change_of_smclk_while_the_master_shifts_faults() {
    assert!(unmodelled(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x2981, &0x0540
         mov #4, &0x0546
         bic #1, &0x0540
         mov #0x55, &0x054e
         mov #0x0010, &0x018a
         jmp ."
        ),
        "eUSCI_B0"
    ));
}

/// With UCLISTEN set, "UCAxTXD is internally fed back to the receiver": the
/// master receives what it sends, which UCRXIFG and UCA0IV, 02h, tell.
/// SLAU445I sections 23.3.8.2 and 23.4.3.
#[test]
fn a_listening_master_receives_what_it_sends() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x2981, &0x0500
         mov #2, &0x0506
         mov #0x80, &0x050a
         bic #1, &0x0500
         mov #0x01, &0x051a
         mov #0x96, &0x050e
     wait:
         bit #0x01, &0x051c
         jz wait
         mov &0x051e, r4
         mov &0x050c, r5
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (0x02, 0x96));
}

// ---- slave ----

/// A slave shifts with the clock that the master gives it on UCB0CLK: with
/// UCCKPH set, it samples UCB0SIMO at the rising edges and changes UCB0SOMI
/// at the falling ones, from the character it had in its shift register
/// before the clock started. SLAU445I section 23.3.4, figure 23-4.
#[test]
fn a_slave_shifts_with_the_masters_clock() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0e, &0x020a
         bic #1, &0x0130
         mov #0xa101, &0x0540
         bic #1, &0x0540
         mov #0x3c, &0x054e
     wait:
         bit #0x01, &0x056c
         jz wait
         mov &0x054c, r5
         jmp ."
    ));
    let (clk, simo) = (bench(&mut mcu, "P1.1"), bench(&mut mcu, "P1.2"));
    mcu.drive(clk, Drive::Low);
    let start = Time::from_ms(1);
    let at = |i: u64, us: u64| start + Time::from_us(10 * i + us);
    let mut rising = Vec::new();
    for i in 0..8 {
        let bit = 0xA5u8 >> (7 - i) & 1 != 0;
        mcu.driver_schedule(simo, if bit { Drive::High } else { Drive::Low }, at(i, 0));
        mcu.driver_schedule(clk, Drive::High, at(i, 5));
        mcu.driver_schedule(clk, Drive::Low, at(i, 10));
        rising.push(at(i, 5));
    }
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!(r(&mcu, 5), 0xA5);
    let sent = rising
        .iter()
        .fold(0, |byte, &time| byte << 1 | u8::from(level_at(&mcu, "P1.3", time) == Level::High));
    assert_eq!(sent, 0x3C);
}

// ---- errata and faults ----

/// SLAZ664S USCI47: a slave with UCCKPH set whose UCxCLK is not at its idle
/// level, low with UCCKPL clear, as UCSWRST is cleared sends wrongly.
#[test]
fn releasing_a_slave_with_its_clock_not_idle_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0e, &0x020a
         bic #1, &0x0130
         mov #0xa101, &0x0540
         bic #1, &0x0540
         jmp ."
    );
    let mut mcu = chip(elf);
    bench(&mut mcu, "P1.1");
    let fault = of_u1(mcu.advance_to(Time::from_ms(1)).unwrap_err());
    let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
    assert_eq!(peripheral, "eUSCI_B0");
    assert!(matches!(fault, PeripheralFault::Undefined { what } if what.contains("USCI47")));
}

/// SLAZ664S USCI50: a character written to UCxTXBUF while UCxSTE holds a
/// 4-pin master inactive "may not be transmitted correctly". With UCMODEx =
/// 01b a high UCB0STE makes the master inactive, table 23-1.
#[test]
fn a_write_to_txbuf_of_a_held_master_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0f, &0x020a
         bic #1, &0x0130
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0xabc1, &0x0540
         mov #2, &0x0546
         bic #1, &0x0540
         mov #0x41, &0x054e
         jmp ."
    );
    let mut mcu = chip(elf);
    bench(&mut mcu, "P1.0");
    let fault = of_u1(mcu.advance_to(Time::from_ms(3)).unwrap_err());
    let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
    assert_eq!(peripheral, "eUSCI_B0");
    assert!(matches!(fault, PeripheralFault::Undefined { what } if what.contains("USCI50")));
}

/// UCSTEM, the slave enable that a 4-pin master drives, has no model.
#[test]
fn ucstem_faults() {
    assert!(unmodelled(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0xabc3, &0x0540
             mov #2, &0x0546
             bic #1, &0x0540
             jmp ."
        ),
        "eUSCI_B0"
    ));
}

/// The spans between the changes of the chip's pin `name` from high to low
/// or back.
fn spans(mcu: &Standalone, name: &str) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let changes = history.windows(2).filter(|pair| {
        matches!((pair[0].1, pair[1].1), (Level::High, Level::Low) | (Level::Low, Level::High))
    });
    let times: Vec<Time> = changes.map(|pair| pair[1].0).collect();
    times.windows(2).map(|pair| pair[1] - pair[0]).collect()
}

/// UCSSELx = 01b gives a master MODCLK as BRCLK, SLASE59F table 6-7, at
/// fMODOSC, 4.8 MHz, table 5-9: with UCBRx = 4 each half of the clock lasts
/// two cycles of it, 416.7 ns, without waiting for the FLL. SLAU445I section
/// 23.3.6. MODCLK is asynchronous to MCLK, which SLAZ664S USCI45 says may
/// stretch the high phase of the first bit: a finding.
#[test]
fn a_master_on_modclk_times_its_clock_from_fmodosc() {
    let programs: [(&[u8], &str, &str); 2] = [
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 bis.b #0x0f, &0x020a
                 bic #1, &0x0130
                 mov #0x2941, &0x0540
                 mov #4, &0x0546
                 bic #1, &0x0540
                 mov #0x55, &0x054e
                 jmp ."
            ),
            "eUSCI_B0",
            "P1.1",
        ),
        (
            msp430_asm!(
                cpu = "msp430x",
                base = "0xc400",
                "mov #0x5a80, &0x01cc
                 bis.b #0x70, &0x020a
                 bic #1, &0x0130
                 mov #0x2941, &0x0500
                 mov #4, &0x0506
                 bic #1, &0x0500
                 mov #0x55, &0x050e
                 jmp ."
            ),
            "eUSCI_A0",
            "P1.6",
        ),
    ];
    for (elf, peripheral, clk) in programs {
        let mut mcu = chip(elf);
        mcu.sim.allow(FindingKind::Erratum);
        run_to(&mut mcu, Time::from_ms(1));
        let halves = spans(&mcu, clk);
        assert_eq!(halves.len(), 15, "{peripheral}: {halves:?}");
        let half = 2.0 / 4.8e6 * 1e12;
        for span in &halves {
            assert!((span.as_ps() as f64 - half).abs() < 1e3, "{peripheral}: {halves:?}");
        }
        let kinds: Vec<FindingKind> = mcu.sim.findings().iter().map(|f| f.kind).collect();
        assert_eq!(kinds, [FindingKind::Erratum], "{peripheral}");
    }
}

/// SLASE59F table 6-1 has MODCLK off in LPM3, and CSCTL8's MODOSCREQEN,
/// clear after a reset, leaves the "conditional module requests for MODOSC"
/// disabled, SLAU445I table 3-12: a master on MODCLK that is busy in LPM3 is
/// undefined.
#[test]
fn a_master_on_modclk_busy_in_lpm3_is_undefined() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x0f, &0x020a
         bic #1, &0x0130
         mov #0x2941, &0x0540
         mov #4, &0x0546
         bic #1, &0x0540
         mov #0x55, &0x054e
         bis #0xd0, sr
         jmp ."
    ));
    mcu.sim.allow(FindingKind::Erratum);
    let fault = of_u1(mcu.advance_to(Time::from_ms(10)).unwrap_err());
    let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
    assert_eq!(peripheral, "eUSCI_B0");
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
}

/// "UCAxMCTL should be cleared when using SPI mode for eUSCI_A", SLAU445I
/// section 23.3.6, and UCSSELx = 00b is reserved for a master, table 23-3.
#[test]
fn a_modulation_or_a_reserved_clock_in_spi_mode_faults() {
    assert!(undefined(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0x2981, &0x0500
             mov #2, &0x0506
             mov #0x0001, &0x0508
             bic #1, &0x0500
             jmp ."
        ),
        "eUSCI_A0"
    ));
    assert!(undefined(
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov #0x5a80, &0x01cc
             mov #0x2901, &0x0500
             mov #2, &0x0506
             bic #1, &0x0500
             jmp ."
        ),
        "eUSCI_A0"
    ));
}

// ---- registers ----

/// UCBxCTLW0 reads 01C1h and UCBxIFG UCTXIFG after a reset, SLAU445I table
/// 23-11, and "Any access, read or write, of the UCxIV register automatically
/// resets the highest-pending interrupt flag": a write with UCRXIFG and
/// UCTXIFG set and enabled leaves UCTXIFG. Section 23.3.8.3.
#[test]
fn a_write_to_ucbxiv_clears_the_flag_first_in_priority() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0540, r4
         mov &0x056c, r5
         mov #0x03, &0x056c
         mov #0x03, &0x056a
         mov #0, &0x056e
         mov &0x056c, r6
         jmp ."
    ));
    run_to(&mut mcu, Time::from_us(100));
    let values = [4, 5, 6].map(|n| r(&mcu, n));
    assert_eq!(values, [0x01C1, 0x0002, 0x0002]);
}

/// "When set, the UCSWRST bit resets the UCRXIE, UCTXIE, UCRXIFG, UCOE, and
/// UCFE bits, and sets the UCTXIFG flag." R4 has UCB0IE and R5 UCB0IFG after
/// UCSWRST is set again with the enables and UCRXIFG set. SLAU445I section
/// 23.3.1.
#[test]
fn setting_ucswrst_resets_the_spis_flags() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
     lock:
         bit #0x0300, &0x018e
         jnz lock
         mov #0x29c1, &0x0540
         mov #2, &0x0546
         bic #1, &0x0540
         mov #0x03, &0x056a
         mov #0x01, &0x056c
         bis #1, &0x0540
         mov &0x056a, r4
         mov &0x056c, r5
         jmp ."
    ));
    run_to(&mut mcu, Time::from_ms(2));
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (0x00, 0x02));
}

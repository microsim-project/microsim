//! A board: an ATmega328P's SPI talks to an MCP23S17 as master, and the
//! test looks at the expander's pins.
//!
//! The firmware selects the MCP23S17 with PB2 (SS, an output), and runs
//! SCK at fosc/4, 4 MHz, on PB5 to its SCK, MOSI on PB3 to its SI and MISO
//! on PB4 from its SO (DS40002061B table 14-3). The board ties A0 to A2
//! low and RESET high, and drives GPB0 to GPB7.

use microsim_asm::avr_asm;
use microsim_avr::atmega328p::{Config, Standalone, Stop, device};
use microsim_core::chip::oscillator::{self, add_crystal};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Level, NetId};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_AVR, parse_elf};
use microsim_parts::io::mcp23s17::{self, Pins, Timing};

/// Makes GPA0 to GPA7 outputs, writes 0xA5 to GPIOA and reads GPIOB into
/// r19, in the SPI mode that SPCR's value in r20 selects. PORTB4 enables
/// MISO's pull-up, for the bytes the MCP23S17 leaves SO at high impedance
/// in (DS40002061B table 14-4: as master, MISO's PUOV is PORTB4·!PUD).
const FIRMWARE: &[u8] = avr_asm!(
    "
        ldi r16, (1 << PORTB2) | (1 << PORTB4)
        out PORTB, r16          ; CS high, MISO pulled up
        ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
        out DDRB, r16
        out SPCR, r20
        cbi PORTB, 2            ; CS toggled once, for mode 1,1
        sbi PORTB, 2

        cbi PORTB, 2
        ldi r16, 0x40           ; opcode: write, address 0
        rcall xfer
        ldi r16, 0x00           ; IODIRA
        rcall xfer
        ldi r16, 0x00           ; all outputs
        rcall xfer
        sbi PORTB, 2

        cbi PORTB, 2
        ldi r16, 0x40
        rcall xfer
        ldi r16, 0x12           ; GPIOA
        rcall xfer
        ldi r16, 0xA5
        rcall xfer
        sbi PORTB, 2

        cbi PORTB, 2
        ldi r16, 0x41           ; opcode: read, address 0
        rcall xfer
        ldi r16, 0x13           ; GPIOB
        rcall xfer
        rcall xfer
        mov r19, r16
        sbi PORTB, 2
    done:
        rjmp done

    xfer:
        out SPDR, r16
    1:  in r17, SPSR
        sbrs r17, SPIF
        rjmp 1b
        in r16, SPDR
        ret
    "
);

/// What GPB0 to GPB7 are driven to.
const GPB: u8 = 0x3C;

fn board(spcr: u8) -> (Standalone, Pins) {
    let mut mcu = crystal_16mhz();
    mcu.load(&parse_elf(FIRMWARE, EM_AVR).unwrap()).unwrap();
    mcu.cpu.r[20] = spcr;
    let [cs, si, so, sck] = ["PB2", "PB3", "PB4", "PB5"].map(|name| mcu.pad(name).unwrap());

    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driven = |name: &str, drive: Drive| {
        let net = sim.add_net(name);
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        net
    };
    let [a0, a1, a2] = ["A0", "A1", "A2"].map(|name| driven(name, Drive::Low));
    let reset = driven("RESET", Drive::High);
    let gpb = std::array::from_fn(|bit| {
        let drive = if GPB >> bit & 1 != 0 { Drive::High } else { Drive::Low };
        driven(&format!("GPB{bit}"), drive)
    });
    let pins = Pins {
        cs,
        sck,
        si,
        so,
        a0,
        a1,
        a2,
        reset,
        int_a: sim.add_net("INTA"),
        int_b: sim.add_net("INTB"),
        gpa: std::array::from_fn(|bit| sim.add_net(format!("GPA{bit}"))),
        gpb,
    };
    let u2 = sim.add_component("U2", Some("MCP23S17"));
    sim.set_rails(u2, rails);
    mcp23s17::add(&mut sim.build(u2), pins, Timing::VDD_2V7);
    (mcu, pins)
}

/// What `nets` show, bit 0 from the first, or `None` while any is not a
/// plain 0 or 1.
fn shown(mcu: &Standalone, nets: &[NetId; 8]) -> Option<u8> {
    nets.iter()
        .enumerate()
        .try_fold(0, |byte, (bit, &net)| Some(byte | u8::from(mcu.nets().level(net).bit()?) << bit))
}

/// The SPI as master writes the MCP23S17's registers and reads them back,
/// in both modes the MCP23S17 takes, with nothing found.
///
/// DS20001952D section 3.2: the opcode `0100 A2 A1 A0 R/W`, then the
/// register's address, then the data (figure 3-7). Table 3-3: IODIRA is at
/// 00h, GPIOA at 12h and GPIOB at 13h with IOCON.BANK clear, as it is after
/// reset. Figures 1-5 and 1-6: modes 0,0 and 1,1. DS40002061B table 19-2:
/// SPI modes 0 and 3, CPOL and CPHA both clear or both set.
#[test]
fn the_spi_writes_and_reads_the_expander_in_modes_0_and_3() {
    // SPCR: SPE and MSTR, and CPOL and CPHA (DS40002061B section 19.5.1).
    for spcr in [0x50, 0x5C] {
        let (mut mcu, pins) = board(spcr);
        assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Halted), "SPCR {spcr:#x}");
        assert!(mcu.sim.findings().is_empty(), "SPCR {spcr:#x}: {:?}", mcu.sim.findings());
        assert_eq!(shown(&mcu, &pins.gpa), Some(0xA5), "SPCR {spcr:#x}");
        assert_eq!(mcu.cpu.r[19], GPB, "SPCR {spcr:#x}");
        assert_eq!(mcu.nets().level(pins.cs), Level::High);
    }
}

/// An ATmega328P on a 16 MHz crystal, undivided: the full swing crystal
/// oscillator, DS40002061B table 9-5, and CKDIV8 unprogrammed. It starts
/// 14 CK and 4 ms after power-on (table 9-6).
fn crystal_16mhz() -> Standalone {
    let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8");
    let mut mcu = Standalone::new(config).unwrap();
    let [input, output] = ["PB6", "PB7"].map(|name| mcu.pad(name).unwrap());
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let pins = oscillator::Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.build_component("Y1", None);
    add_crystal(&mut y1, pins, crystal, Capacitance::from_pf(22));
    mcu
}

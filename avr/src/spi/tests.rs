//! The SPI at its pins, on an ATmega328P at 16 MHz.
//!
//! Its pins are PB2 (SS), PB3 (MOSI), PB4 (MISO) and PB5 (SCK): DS40002061B
//! table 14-3. A bench outside the chip drives what a test needs of them.
//! The sections cited are DS40002061B's.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Fault, FindingKind, PeripheralFault};

use super::{CPHA, CPOL, DORD, MSTR, SPE, SPI2X, SPIE, SPIF, WCOL};
use crate::ComponentFault;
use crate::atmega328p::{Standalone, Stop};
use crate::testing::{elf_load, in_atmega328p, in_peripheral};

mod sleep;

const CYCLE_PS: u64 = 62_500;

// DDRB's bits for the SPI's pins.
const SS: u8 = 1 << 2;
const MOSI: u8 = 1 << 3;
const MISO: u8 = 1 << 4;
const SCK: u8 = 1 << 5;

fn cycle(n: u64) -> Time {
    Time::from_ps(n * CYCLE_PS)
}

/// One byte: DDRB, SPSR, SPCR and SPDR are written from r19 to r22 in turn,
/// and once SPIF is set, r17 has SPSR as the wait found it and r18 what
/// came in.
const BYTE: &[u8] = avr_asm!(
    "
        out DDRB, r19
        out SPSR, r20
        out SPCR, r21
        out SPDR, r22
    1:  in r17, SPSR
        sbrs r17, SPIF
        rjmp 1b
        in r18, SPDR
    done:
        rjmp done
    "
);

/// As [`BYTE`], and then a second byte that comes in, in r19, with nothing
/// written to SPDR for it.
const TWO_BYTES: &[u8] = avr_asm!(
    "
        out DDRB, r19
        out SPSR, r20
        out SPCR, r21
        out SPDR, r22
    1:  in r17, SPSR
        sbrs r17, SPIF
        rjmp 1b
        in r18, SPDR
    2:  in r17, SPSR
        sbrs r17, SPIF
        rjmp 2b
        in r19, SPDR
    done:
        rjmp done
    "
);

/// A chip with `program`, and DDRB, SPSR, SPCR and SPDR to write in r19 to
/// r22.
fn chip(program: &[u8], ddrb: u8, spsr: u8, spcr: u8, spdr: u8) -> Standalone {
    let mut mcu = elf_load(program);
    mcu.cpu.r[19..=22].copy_from_slice(&[ddrb, spsr, spcr, spdr]);
    mcu
}

/// A driver of the bench on the pin `name`, driving `drive` from the start.
fn bench(mcu: &mut Standalone, name: &str, drive: Drive) -> DriverId {
    let pin = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add(format!("bench on {name}"), None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pin, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, drive);
    driver
}

fn net(mcu: &Standalone, name: &str) -> NetId {
    mcu.pad(name).unwrap()
}

/// The changes of `sck` between low and high, as (time, leading) where a
/// leading edge leaves the idle level that `spcr`'s CPOL gives.
fn edges(mcu: &Standalone, sck: NetId, spcr: u8) -> Vec<(Time, bool)> {
    let idle = if spcr & CPOL != 0 { Level::High } else { Level::Low };
    let plain = |level| matches!(level, Level::High | Level::Low);
    let mut edges = Vec::new();
    let mut previous = Level::Floating;
    for &(time, level) in mcu.nets().history(sck) {
        // The first change of all is SCK going to the idle level, as the
        // SPI is enabled.
        let enabling = edges.is_empty() && previous != idle;
        if plain(previous) && plain(level) && level != previous && !enabling {
            edges.push((time, previous == idle));
        }
        previous = level;
    }
    edges
}

/// The times of the edges of `sck` that `spcr`'s CPHA samples at (table
/// 19-2).
fn sampling_edges(mcu: &Standalone, sck: NetId, spcr: u8) -> Vec<Time> {
    let leading = spcr & CPHA == 0;
    edges(mcu, sck, spcr).into_iter().filter(|&(_, edge)| edge == leading).map(|(t, _)| t).collect()
}

/// The bytes on `data` as a logic analyser decodes them: sampled just
/// before the edges of `sck` that `spcr` samples at, MSB first or LSB first
/// as DORD says.
fn decode(mcu: &Standalone, sck: NetId, data: NetId, spcr: u8) -> Vec<u8> {
    let bits: Vec<bool> = sampling_edges(mcu, sck, spcr)
        .into_iter()
        .map(|time| mcu.nets().level_at(data, time - Time::from_ps(1)) == Level::High)
        .collect();
    bits.chunks(8)
        .map(|bits| {
            let byte = bits.iter().fold(0u8, |byte, &bit| byte << 1 | u8::from(bit));
            if spcr & DORD != 0 { byte.reverse_bits() } else { byte }
        })
        .collect()
}

/// The bench as master: clock `byte` out on MOSI and SCK from `start`,
/// with halves of SCK of `half`, as `spcr` sets the mode. Returns the end.
fn clock_in(
    mcu: &mut Standalone,
    [sck, mosi]: [DriverId; 2],
    start: Time,
    half: Time,
    spcr: u8,
    byte: u8,
) -> Time {
    let idle = spcr & CPOL != 0;
    let level = |high: bool| if high { Drive::High } else { Drive::Low };
    let at = |n: u64| start + Time::from_ps(half.as_ps() * n);
    for index in 0..8 {
        let bit = byte >> (7 - index) & 1 != 0;
        let setup = if spcr & CPHA == 0 { at(2 * index) } else { at(2 * index + 1) };
        mcu.driver_schedule(mosi, level(bit), setup);
        mcu.driver_schedule(sck, level(!idle), at(2 * index + 1));
        mcu.driver_schedule(sck, level(idle), at(2 * index + 2));
    }
    at(16)
}

/// A run that stops with a finding: its kind.
fn finding(run: &Result<Stop, Fault>) -> FindingKind {
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. }) = run else {
        panic!("not a finding: {run:?}");
    };
    *kind
}

fn spi_fault(fault: PeripheralFault) -> Result<Stop, Fault> {
    Err(in_atmega328p(in_peripheral("SPI", fault)))
}

// ---- master ----

/// A master shifts SPDR out on MOSI, MSB first, while SCK runs 8 periods,
/// and then sets SPIF.
///
/// Section 19.2: "Writing a byte to the SPI Data Register starts the SPI
/// clock generator, and the hardware shifts the eight bits into the Slave.
/// After shifting one byte, the SPI clock generator stops, setting the end
/// of Transmission Flag (SPIF)". Table 19-5: SPR1 and SPR0 clear make SCK
/// fosc/4.
#[test]
fn a_master_shifts_spdr_out_msb_first_on_eight_periods_of_sck() {
    let spcr = SPE | MSTR;
    let mut mcu = chip(BYTE, SS | MOSI | SCK, 0, spcr, 0xA5);
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let (sck, mosi) = (net(&mcu, "PB5"), net(&mcu, "PB3"));
    assert_eq!(decode(&mcu, sck, mosi, spcr), [0xA5]);
    let edges = edges(&mcu, sck, spcr);
    assert_eq!(edges.len(), 16);
    for pair in edges.windows(2) {
        assert_eq!(pair[1].0 - pair[0].0, cycle(2));
    }
    assert_eq!(mcu.cpu.r[17] & SPIF, SPIF);
}

/// SCK idles at CPOL's level, and each mode samples at the edges, and sets
/// up at the others, that table 19-2 gives. With CPHA clear the first bit
/// is on MOSI before the first edge.
///
/// Section 19.4, table 19-2, and figures 19-3 and 19-4.
#[test]
fn each_mode_samples_and_sets_up_at_the_edges_of_table_19_2() {
    for mode in [0, CPHA, CPOL, CPOL | CPHA] {
        let spcr = SPE | MSTR | mode;
        let mut mcu = chip(BYTE, SS | MOSI | SCK, 0, spcr, 0x6C);
        bench(&mut mcu, "PB4", Drive::Low);
        assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
        let (sck, mosi) = (net(&mcu, "PB5"), net(&mcu, "PB3"));
        assert_eq!(decode(&mcu, sck, mosi, spcr), [0x6C], "mode {mode:#x}");
        let idle = if mode & CPOL != 0 { Level::High } else { Level::Low };
        assert_eq!(mcu.nets().level(sck), idle, "mode {mode:#x}");
        let edges = edges(&mcu, sck, spcr);
        let setups: Vec<Time> = edges
            .iter()
            .filter(|&&(_, leading)| leading == (mode & CPHA != 0))
            .map(|e| e.0)
            .collect();
        let first = edges[0].0;
        // MOSI changes only at the setup edges, and with CPHA clear once
        // before the first edge.
        for &(time, _) in mcu.nets().history(mosi) {
            if time >= first {
                assert!(setups.contains(&time), "mode {mode:#x}: MOSI changed at {time}");
            }
        }
        if mode & CPHA == 0 {
            assert_eq!(mcu.nets().level_at(mosi, first), Level::Low, "0x6C's bit 7");
        }
    }
}

/// DORD set shifts the LSB first.
///
/// Section 19.5.1: "When the DORD bit is written to one, the LSB of the
/// data word is transmitted first."
#[test]
fn dord_shifts_the_lsb_first() {
    let spcr = SPE | MSTR | DORD;
    let mut mcu = chip(BYTE, SS | MOSI | SCK, 0, spcr, 0x01);
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let (sck, mosi) = (net(&mcu, "PB5"), net(&mcu, "PB3"));
    assert_eq!(decode(&mcu, sck, mosi, spcr), [0x01]);
    let first = sampling_edges(&mcu, sck, spcr)[0];
    assert_eq!(mcu.nets().level_at(mosi, first), Level::High);
}

/// SPI2X, SPR1 and SPR0 divide the system clock for SCK as table 19-5
/// gives.
///
/// Section 19.5.1, table 19-5: fosc/4, 16, 64 and 128, and with SPI2X
/// fosc/2, 8, 32 and 64.
#[test]
fn spi2x_and_spr_divide_the_clock_for_sck_as_table_19_5_gives() {
    for (spi2x, spr, division) in [
        (0, 0b00, 4),
        (0, 0b01, 16),
        (0, 0b10, 64),
        (0, 0b11, 128),
        (SPI2X, 0b00, 2),
        (SPI2X, 0b01, 8),
        (SPI2X, 0b10, 32),
        (SPI2X, 0b11, 64),
    ] {
        let spcr = SPE | MSTR | spr;
        let mut mcu = chip(BYTE, SS | MOSI | SCK, spi2x, spcr, 0x00);
        bench(&mut mcu, "PB4", Drive::Low);
        assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
        let rising: Vec<Time> = sampling_edges(&mcu, net(&mcu, "PB5"), spcr);
        assert_eq!(rising.len(), 8);
        for pair in rising.windows(2) {
            assert_eq!(pair[1] - pair[0], cycle(division), "SPI2X {spi2x} SPR {spr:#b}");
        }
    }
}

/// A master reads MISO at the sampling edges, and the byte that came in is
/// what SPDR reads.
///
/// Section 19.2: "Master and Slave prepare the data to be sent in their
/// respective shift Registers, and the Master generates the required clock
/// pulses on the SCK line to interchange data." Section 19.5.3: reading
/// SPDR reads the receive buffer.
#[test]
fn a_master_reads_miso_at_the_sampling_edges_into_spdr() {
    for mode in [0, CPHA, CPOL, CPOL | CPHA] {
        let spcr = SPE | MSTR | mode;
        // The same run twice: the first finds the sampling edges, and in
        // the second the bench sets MISO up a cycle before each.
        let mut first = chip(BYTE, SS | MOSI | SCK, 0, spcr, 0x00);
        bench(&mut first, "PB4", Drive::Low);
        assert_eq!(first.run(10_000), Ok(Stop::Halted));
        let samples = sampling_edges(&first, net(&first, "PB5"), spcr);
        let mut mcu = chip(BYTE, SS | MOSI | SCK, 0, spcr, 0x00);
        let miso = bench(&mut mcu, "PB4", Drive::Low);
        for (index, &time) in samples.iter().enumerate() {
            let bit = 0x3C >> (7 - index) & 1 != 0;
            let drive = if bit { Drive::High } else { Drive::Low };
            mcu.driver_schedule(miso, drive, time - cycle(1));
        }
        assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[18], 0x3C, "mode {mode:#x}");
    }
}

/// A master's MISO floating at a sampling edge is a finding.
///
/// AGENTS.md: reading a floating input is a finding.
#[test]
fn a_master_reading_a_floating_miso_is_a_finding() {
    let mut mcu = chip(BYTE, SS | MOSI | SCK, 0, SPE | MSTR, 0x00);
    assert_eq!(finding(&mcu.run(10_000)), FindingKind::FloatingInput);
}

/// A master takes MISO as an input whatever DDRB says, so a pin that DDRB
/// and PORTB would drive high does not fight the slave.
///
/// Table 19-1: as master, MISO is "Input". Table 14-4: PB4's DDOE is
/// SPE·MSTR, with DDOV 0.
#[test]
fn a_master_takes_miso_as_an_input_whatever_ddrb_says() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 0xFF
            out PORTB, r16          ; SS pulled up, then driven high
            ldi r17, (1 << SPE) | (1 << MSTR)
            out SPCR, r17
            out DDRB, r16
            out SPDR, r16
        1:  in r17, SPSR
            sbrs r17, SPIF
            rjmp 1b
            in r18, SPDR
        done:
            rjmp done
        "
    ));
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[18], 0x00);
}

/// The port values of SCK and MOSI follow the SPI only where DDRB makes
/// them outputs.
///
/// Table 19-1: as master, SCK and MOSI are "User Defined". Table 14-4:
/// their PVOE is SPE·MSTR, and their DDOE 0 as master.
#[test]
fn a_master_drives_sck_and_mosi_only_where_ddrb_makes_them_outputs() {
    let mut mcu = chip(BYTE, SS | SCK, 0, SPE | MSTR, 0xFF);
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(net(&mcu, "PB3")), Level::Floating);
    assert_eq!(edges(&mcu, net(&mcu, "PB5"), SPE | MSTR).len(), 16);
}

/// A write of SPDR during a byte sets WCOL, and the byte goes on as it
/// was. A read of SPSR that finds WCOL set and then an access to SPDR clear
/// it.
///
/// Section 19.5.2: "The WCOL bit is set if the SPI Data Register (SPDR) is
/// written during a data transfer. The WCOL bit (and the SPIF bit) are
/// cleared by first reading the SPI Status Register with WCOL set, and then
/// accessing the SPI Data Register." Section 19.2: bytes to send "cannot be
/// written to the SPI Data Register before the entire shift cycle is
/// completed".
#[test]
fn writing_spdr_during_a_byte_sets_wcol_until_spsr_then_spdr_is_read() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPE) | (1 << MSTR)
            out SPCR, r16
            ldi r16, 0xA5
            out SPDR, r16
            ldi r16, 0xFF
            out SPDR, r16
        1:  in r17, SPSR
            sbrs r17, SPIF
            rjmp 1b
            in r18, SPDR
            in r19, SPSR
        done:
            rjmp done
        "
    ));
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let (sck, mosi) = (net(&mcu, "PB5"), net(&mcu, "PB3"));
    assert_eq!(decode(&mcu, sck, mosi, SPE | MSTR), [0xA5]);
    assert_eq!(mcu.cpu.r[17], SPIF | WCOL);
    assert_eq!(mcu.cpu.r[19], 0);
}

/// A read of SPSR that finds SPIF set and then an access to SPDR clear it.
///
/// Section 19.5.2: "the SPIF bit is cleared by first reading the SPI Status
/// Register with SPIF set, then accessing the SPI Data Register (SPDR)."
#[test]
fn spif_clears_after_a_read_of_spsr_that_finds_it_and_then_of_spdr() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPE) | (1 << MSTR)
            out SPCR, r16
            out SPDR, r16
        1:  in r17, SPSR
            sbrs r17, SPIF
            rjmp 1b
            in r18, SPDR
            in r19, SPSR
        done:
            rjmp done
        "
    ));
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[17], SPIF);
    assert_eq!(mcu.cpu.r[19], 0);
}

/// An access to SPDR without a read of SPSR that found SPIF set leaves it
/// set.
///
/// Section 19.5.2, as above: the read of SPSR has to come first.
#[test]
fn spif_stays_set_after_spdr_is_read_without_spsr_first() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPE) | (1 << MSTR)
            out SPCR, r16
            out SPDR, r16
            ldi r16, 20
        1:  dec r16                 ; 60 cycles, past the 32 of the byte
            brne 1b
            in r18, SPDR
            in r19, SPSR
        done:
            rjmp done
        "
    ));
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[19], SPIF);
}

/// SPIF with SPIE set runs the STC handler, and entering it clears SPIF.
///
/// Section 19.5.2: "An interrupt is generated if SPIE in SPCR is set and
/// global interrupts are enabled. [...] SPIF is cleared by hardware when
/// executing the corresponding interrupt handling vector." Table 12-6: SPI
/// STC is vector 17.
#[test]
fn spif_with_spie_runs_the_stc_handler_which_clears_it() {
    let mut mcu = elf_load(avr_asm!(
        mcu = "atmega328p",
        "
            jmp main
            .org SPI_STC_vect_num * 4
            rjmp stc
            .org _VECTORS_SIZE, 0xff
        stc:
            in r20, SPSR
            inc r21
            reti
        main:
            ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPIE) | (1 << SPE) | (1 << MSTR)
            out SPCR, r16
            sei
            out SPDR, r16
        1:  tst r21
            breq 1b
        done:
            rjmp done
        "
    ));
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 1);
    assert_eq!(mcu.cpu.r[20] & SPIF, 0);
}

/// Changing SPIE during a byte is fine.
///
/// Section 19.5.1 has SPIE enable the interrupt, and nothing in the
/// chapter ties it to the transfer.
#[test]
fn spie_can_change_during_a_byte() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPE) | (1 << MSTR)
            out SPCR, r16
            out SPDR, r16
            ldi r16, (1 << SPIE) | (1 << SPE) | (1 << MSTR)
            out SPCR, r16
        1:  in r17, SPSR
            sbrs r17, SPIF
            rjmp 1b
        done:
            rjmp done
        "
    ));
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
}

// ---- SS ----

/// SS as an input driven low makes a master a slave: MSTR is cleared and
/// SPIF set.
///
/// Section 19.3.2: "1. The MSTR bit in SPCR is cleared and the SPI system
/// becomes a Slave. [...] 2. The SPIF Flag in SPSR is set".
#[test]
fn ss_driven_low_as_an_input_makes_a_master_a_slave() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPE) | (1 << MSTR)
            out SPCR, r16
        1:  in r17, SPSR
            sbrs r17, SPIF
            rjmp 1b
            in r18, SPCR
        done:
            rjmp done
        "
    ));
    let ss = bench(&mut mcu, "PB2", Drive::High);
    mcu.driver_schedule(ss, Drive::Low, cycle(50));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[18], SPE);
    // "As a result of the SPI becoming a Slave, the MOSI and SCK pins
    // become inputs."
    assert_eq!(mcu.nets().level(net(&mcu, "PB3")), Level::Floating);
    assert_eq!(mcu.nets().level(net(&mcu, "PB5")), Level::Floating);
}

/// A master's SS that DDRB makes an input, and that floats, is a finding.
///
/// Section 19.3.2: "If SS is configured as an input, it must be held high
/// to ensure Master SPI operation."
#[test]
fn a_masters_floating_ss_input_is_a_finding() {
    let mut mcu = chip(BYTE, MOSI | SCK, 0, SPE | MSTR, 0x00);
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(finding(&mcu.run(10_000)), FindingKind::FloatingInput);
}

/// SS as an output is a plain output that does not affect a master, even
/// driven low.
///
/// Section 19.3.2: "If SS is configured as an output, the pin is a general
/// output pin which does not affect the SPI system."
#[test]
fn ss_as_an_output_does_not_affect_a_master() {
    let spcr = SPE | MSTR;
    let mut mcu = chip(BYTE, SS | MOSI | SCK, 0, spcr, 0x5A);
    bench(&mut mcu, "PB4", Drive::Low);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(net(&mcu, "PB2")), Level::Low);
    assert_eq!(decode(&mcu, net(&mcu, "PB5"), net(&mcu, "PB3"), spcr), [0x5A]);
}

/// PB2 is OC1B and a master's SS as an output at once: the timer drives it.
///
/// Table 14-3: PB2 is SS and OC1B. Section 19.3.2, as above, has SS as an
/// output a "general output pin", and table 14-4 overrides its port value
/// with OC1B.
#[test]
fn oc1b_drives_pb2_while_it_is_a_masters_ss_output() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPE) | (1 << MSTR)
            out SPCR, r16
            ldi r16, 20
            sts OCR1BL, r16
            ldi r16, 1 << COM1B0    ; toggle OC1B on a match
            sts TCCR1A, r16
            ldi r16, 1 << CS10
            sts TCCR1B, r16
        done:
            rjmp done
        "
    ));
    mcu.run(200).unwrap();
    let toggles = mcu.nets().history(net(&mcu, "PB2")).iter().filter(|e| e.1 == Level::High);
    assert!(toggles.count() >= 1);
    assert_eq!(mcu.read(0x4C, Size::Byte), Ok(u32::from(SPE | MSTR)));
}

/// SS pulled low during a master's byte is not modelled, and a fault.
#[test]
fn ss_pulled_low_during_a_masters_byte_faults() {
    let mut mcu = chip(BYTE, MOSI | SCK, 0, SPE | MSTR | 0b11, 0x00);
    bench(&mut mcu, "PB4", Drive::Low);
    let ss = bench(&mut mcu, "PB2", Drive::High);
    mcu.driver_schedule(ss, Drive::Low, cycle(100));
    let what = "SS pulled low during a byte of the SPI as master";
    assert_eq!(mcu.run(10_000), spi_fault(PeripheralFault::Unmodelled { what }));
}

// ---- slave ----

/// The bench as a master of a slave chip: SS high, and SCK at the idle
/// level of `spcr`, from the start. Returns the drivers of SS, SCK and
/// MOSI, and the nets of SCK and MISO.
fn master_of(mcu: &mut Standalone, spcr: u8) -> ([DriverId; 3], [NetId; 2]) {
    let idle = if spcr & CPOL != 0 { Drive::High } else { Drive::Low };
    let ss = bench(mcu, "PB2", Drive::High);
    let sck = bench(mcu, "PB5", idle);
    let mosi = bench(mcu, "PB3", Drive::Low);
    ([ss, sck, mosi], [net(mcu, "PB5"), net(mcu, "PB4")])
}

/// A selected slave takes MOSI at the sampling edges of SCK, and sends SPDR
/// out on MISO at the setup edges, in each mode, with SCK at fosc/4.
///
/// Section 19.2: "When configured as a Slave, the SPI interface will
/// remain sleeping with MISO tri-stated as long as the SS pin is driven
/// high. In this state, software may update the contents of the SPI Data
/// Register, SPDR, but the data will not be shifted out by incoming clock
/// pulses on the SCK pin until the SS pin is driven low." Section 19.5.2:
/// a slave "is only ensured to work at fosc/4 or lower". Table 19-2 gives
/// the edges.
#[test]
fn a_selected_slave_takes_mosi_and_sends_spdr_in_each_mode() {
    for mode in [0, CPHA, CPOL, CPOL | CPHA] {
        let spcr = SPE | mode;
        let mut mcu = chip(BYTE, MISO, 0, spcr, 0x5A);
        let ([ss, sck, mosi], [sck_net, miso]) = master_of(&mut mcu, spcr);
        mcu.driver_schedule(ss, Drive::Low, cycle(100));
        clock_in(&mut mcu, [sck, mosi], cycle(102), cycle(2), spcr, 0xC3);
        assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[18], 0xC3, "mode {mode:#x}");
        assert_eq!(decode(&mcu, sck_net, miso, spcr), [0x5A], "mode {mode:#x}");
    }
}

/// Without a write of SPDR a slave sends back the byte that came in, which
/// the shift register holds.
///
/// Section 19.2 and figure 19-2: one shift register in each, which "are
/// interchanged" by a byte.
#[test]
fn a_slave_sends_back_what_came_in_unless_spdr_is_written() {
    let spcr = SPE;
    let mut mcu = chip(TWO_BYTES, MISO, 0, spcr, 0x5A);
    let ([ss, sck, mosi], [sck_net, miso]) = master_of(&mut mcu, spcr);
    mcu.driver_schedule(ss, Drive::Low, cycle(100));
    let end = clock_in(&mut mcu, [sck, mosi], cycle(102), cycle(8), spcr, 0xC3);
    clock_in(&mut mcu, [sck, mosi], end + cycle(100), cycle(8), spcr, 0x81);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[18], 0xC3);
    assert_eq!(mcu.cpu.r[19], 0x81);
    assert_eq!(decode(&mcu, sck_net, miso, spcr), [0x5A, 0xC3]);
}

/// A byte that comes in before the last is read replaces it.
///
/// Section 19.2: "a received character must be read from the SPI Data
/// Register before the next character has been completely shifted in.
/// Otherwise, the first byte is lost."
#[test]
fn a_byte_that_comes_in_before_the_last_is_read_replaces_it() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 1 << DDB4
            out DDRB, r16
            ldi r16, 1 << SPE
            out SPCR, r16
            out SPDR, r16
        1:  lds r16, 0x0100         ; wait for the bench to say so
            tst r16
            breq 1b
            in r18, SPDR
        done:
            rjmp done
        "
    ));
    let ([ss, sck, mosi], _) = master_of(&mut mcu, SPE);
    mcu.driver_schedule(ss, Drive::Low, cycle(100));
    let end = clock_in(&mut mcu, [sck, mosi], cycle(102), cycle(8), SPE, 0xC3);
    let end = clock_in(&mut mcu, [sck, mosi], end + cycle(50), cycle(8), SPE, 0x81);
    let end_cycle = end.as_ps() / CYCLE_PS;
    mcu.run(end_cycle + 10).unwrap();
    mcu.write(0x0100, Size::Byte, 1).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[18], 0x81);
}

/// SS going high during a byte drops it, and the next byte starts over.
///
/// Section 19.3.1: "When the SS pin is driven high, the SPI slave will
/// immediately reset the send and receive logic, and drop any partially
/// received data in the Shift Register."
#[test]
fn ss_going_high_during_a_byte_drops_it() {
    let spcr = SPE;
    let mut mcu = chip(BYTE, MISO, 0, spcr, 0x5A);
    let ([ss, sck, mosi], [sck_net, miso]) = master_of(&mut mcu, spcr);
    mcu.driver_schedule(ss, Drive::Low, cycle(100));
    // Half a byte, 4 bits of 0xF0.
    let half = cycle(8);
    for index in 0..4 {
        let at = |n: u64| cycle(102) + Time::from_ps(half.as_ps() * n);
        mcu.driver_schedule(mosi, Drive::High, at(2 * index));
        mcu.driver_schedule(sck, Drive::High, at(2 * index + 1));
        mcu.driver_schedule(sck, Drive::Low, at(2 * index + 2));
    }
    mcu.driver_schedule(ss, Drive::High, cycle(200));
    mcu.driver_schedule(ss, Drive::Low, cycle(250));
    clock_in(&mut mcu, [sck, mosi], cycle(252), half, spcr, 0x96);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[18], 0x96);
    // MISO had 0x5A's first 4 bits, 0101, and then all of it again: 12
    // bits, which decode as 0101 0101 and 1010.
    assert_eq!(decode(&mcu, sck_net, miso, spcr), [0x55, 0x0A]);
}

/// A deselected slave's MISO is at a level nobody knows, and a selected
/// one's has the first bit to go out.
///
/// Sections 19.2 and 19.3.1 have a deselected slave's MISO tri-stated, but
/// table 14-4 overrides MISO's direction only as master, which would leave
/// DDRB's output driving. No hardware test settles which.
#[test]
fn a_deselected_slaves_miso_is_at_a_level_nobody_knows() {
    let mut mcu = chip(BYTE, MISO, 0, SPE, 0x80);
    let ([ss, ..], [_, miso]) = master_of(&mut mcu, SPE);
    mcu.run(50).unwrap();
    assert_eq!(mcu.nets().level(miso), Level::Unknown);
    mcu.driver_schedule(ss, Drive::Low, cycle(60));
    mcu.run(20).unwrap();
    assert_eq!(mcu.nets().level(miso), Level::High);
}

/// A slave takes SS, SCK and MOSI as inputs whatever DDRB says, so pins
/// that DDRB and PORTB would drive low do not fight the master.
///
/// Table 19-1: as slave, SS, SCK and MOSI are "Input". Table 14-4: their
/// DDOE is SPE·!MSTR, with DDOV 0.
#[test]
fn a_slave_takes_ss_sck_and_mosi_as_inputs_whatever_ddrb_says() {
    let spcr = SPE;
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, 1 << SPE
            out SPCR, r16
            ldi r16, 0xFF
            out DDRB, r16
        1:  in r17, SPSR
            sbrs r17, SPIF
            rjmp 1b
            in r18, SPDR
        done:
            rjmp done
        "
    ));
    let ([ss, sck, mosi], _) = master_of(&mut mcu, spcr);
    mcu.driver_schedule(ss, Drive::Low, cycle(100));
    clock_in(&mut mcu, [sck, mosi], cycle(102), cycle(8), spcr, 0xFF);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[18], 0xFF);
}

/// SCK low or high for less than 2 cycles of the system clock to a slave is
/// a finding.
///
/// Section 19.2 asks for low and high periods "Longer than 2 CPU clock
/// cycles", and section 19.5.2 ensures a slave only "at fosc/4 or lower",
/// whose halves are 2 cycles. Shorter halves break both.
#[test]
fn sck_faster_than_fosc_4_to_a_slave_is_a_finding() {
    let spcr = SPE;
    let mut mcu = chip(BYTE, MISO, 0, spcr, 0x00);
    let ([ss, sck, mosi], _) = master_of(&mut mcu, spcr);
    mcu.driver_schedule(ss, Drive::Low, cycle(100));
    clock_in(&mut mcu, [sck, mosi], cycle(102), cycle(1), spcr, 0x00);
    assert_eq!(finding(&mcu.run(10_000)), FindingKind::ClockFrequency);
}

/// A selected slave sampling a floating MOSI is a finding.
#[test]
fn a_selected_slave_sampling_a_floating_mosi_is_a_finding() {
    let spcr = SPE;
    let mut mcu = chip(BYTE, MISO, 0, spcr, 0x00);
    let ss = bench(&mut mcu, "PB2", Drive::High);
    let sck = bench(&mut mcu, "PB5", Drive::Low);
    mcu.driver_schedule(ss, Drive::Low, cycle(100));
    mcu.driver_schedule(sck, Drive::High, cycle(110));
    assert_eq!(finding(&mcu.run(10_000)), FindingKind::FloatingInput);
}

// ---- what is not modelled ----

/// Section 19.5.3 gives SPDR's value after reset as undefined, so a read
/// before a byte came in faults.
#[test]
fn reading_spdr_before_a_byte_came_in_is_undefined() {
    let mut mcu = elf_load(avr_asm!("in r16, SPDR"));
    let what = "reading SPDR before a byte came in (section 19.5.3: undefined)";
    assert_eq!(mcu.run(100), spi_fault(PeripheralFault::Undefined { what }));
}

/// The chapter does not say what writing SPDR with SPE clear does.
#[test]
fn writing_spdr_with_the_spi_disabled_faults() {
    let mut mcu = elf_load(avr_asm!("out SPDR, r16"));
    let what = "writing SPDR with the SPI disabled (SPCR SPE)";
    assert_eq!(mcu.run(100), spi_fault(PeripheralFault::Unmodelled { what }));
}

/// The chapter does not say what changing the mode or rate during a byte
/// does.
#[test]
fn changing_spcr_other_than_spie_during_a_byte_faults() {
    let mut mcu = elf_load(avr_asm!(
        "
            ldi r16, (1 << DDB2) | (1 << DDB3) | (1 << DDB5)
            out DDRB, r16
            ldi r16, (1 << SPE) | (1 << MSTR)
            out SPCR, r16
            out SPDR, r16
            ldi r16, (1 << SPE) | (1 << MSTR) | (1 << CPOL)
            out SPCR, r16
        "
    ));
    bench(&mut mcu, "PB4", Drive::Low);
    let what = "changing SPCR other than SPIE during a byte of the SPI";
    assert_eq!(mcu.run(100), spi_fault(PeripheralFault::Unmodelled { what }));
}

/// The SPCR bits the tests use are where section 19.5.1 has them.
#[test]
fn spcrs_bits_are_where_section_19_5_1_has_them() {
    assert_eq!([SPIE, SPE, DORD, MSTR, CPOL, CPHA], [0x80, 0x40, 0x20, 0x10, 0x08, 0x04]);
    assert_eq!([SPIF, WCOL, SPI2X], [0x80, 0x40, 0x01]);
}

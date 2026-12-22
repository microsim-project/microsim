//! A board: an ATmega328P's TWI writes two bytes to a 24LC256 EEPROM, waits
//! out its write cycle by polling for an acknowledge, and reads them back.
//!
//! SCL is PC5 and SDA PC4 (DS40002061B table 14-6), held high by the AVR's
//! own pull-ups. The board ties A0 to A2 and WP low.

use microsim_asm::avr_asm;
use microsim_avr::atmega328p::{Config, Standalone, Stop, device};
use microsim_core::chip::oscillator::{self, add_crystal};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, Electrical};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_AVR, parse_elf};
use microsim_parts::memory::eeprom_24xx::{self, Eeprom, Pins, Size, Timing};

/// Writes 0x5A and 0xC3 at 0x0010, polls the EEPROM with SLA+W until it
/// acknowledges, counting the polls in r4, then sets the address back to
/// 0x0010 and, after a repeated START, reads two bytes into r2 and r3. SCL
/// runs at 100 kHz: TWBR 72 (DS40002061B section 22.5.2).
const FIRMWARE: &[u8] = avr_asm!(
    "
        ldi r16, 72
        sts TWBR, r16
        ldi r16, (1 << PORTC4) | (1 << PORTC5)
        out PORTC, r16

        rcall start
        ldi r18, 0xA0           ; control byte: write
        rcall send
        ldi r18, 0x00           ; address high byte
        rcall send
        ldi r18, 0x10           ; address low byte
        rcall send
        ldi r18, 0x5A
        rcall send
        ldi r18, 0xC3
        rcall send
        rcall stop

    poll:
        inc r4
        rcall start
        ldi r18, 0xA0
        rcall send
        cpi r17, 0x18           ; SLA+W acknowledged
        breq ready
        rcall stop
        rjmp poll

    ready:
        ldi r18, 0x00
        rcall send
        ldi r18, 0x10
        rcall send
        rcall start             ; repeated START
        ldi r18, 0xA1           ; control byte: read
        rcall send
        ldi r16, (1 << TWINT) | (1 << TWEA) | (1 << TWEN)
        rcall twi
        lds r2, TWDR
        ldi r16, (1 << TWINT) | (1 << TWEN)
        rcall twi
        lds r3, TWDR
        rcall stop
    done:
        rjmp done

    start:
        ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
        rjmp twi
    send:
        sts TWDR, r18
        ldi r16, (1 << TWINT) | (1 << TWEN)
    twi:
        sts TWCR, r16
    1:  lds r16, TWCR
        sbrs r16, TWINT
        rjmp 1b
        lds r17, TWSR
        andi r17, 0xF8
        ret
    stop:
        ldi r16, (1 << TWINT) | (1 << TWSTO) | (1 << TWEN)
        sts TWCR, r16
    1:  lds r16, TWCR
        sbrc r16, TWSTO
        rjmp 1b
        ret
    "
);

fn board() -> (Standalone, Eeprom) {
    let mut mcu = crystal_16mhz();
    mcu.load(&parse_elf(FIRMWARE, EM_AVR).unwrap()).unwrap();
    let [scl, sda] = ["PC5", "PC4"].map(|name| mcu.pin(name).unwrap());

    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut low = |name: &str| {
        let net = sim.add_net(name);
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
        net
    };
    let [a0, a1, a2, wp] = ["A0", "A1", "A2", "WP"].map(&mut low);
    let pins = Pins { a0, a1, a2, scl, sda, wp };
    let u2 = sim.add_component("U2", Some("24LC256"));
    sim.set_rails(u2, rails);
    let memory = vec![0xFF; Size::Kbit256.bytes()];
    let eeprom = eeprom_24xx::add(&mut sim.build(u2), pins, Size::Kbit256, Timing::VCC_2V5, memory);
    (mcu, eeprom)
}

/// The firmware writes the bytes, finds the write cycle over by polling,
/// and reads them back, with nothing found on the bus.
///
/// DS20001203W section 6.2: a page write takes the address and then the
/// data, which the chip writes after the STOP. Section 7.0: "Once the Stop
/// condition for a Write command has been issued from the master, the
/// device initiates the internally-timed write cycle and ACK polling can
/// then be initiated immediately." Section 8.2: a random read sets the
/// address with a write, and then reads after a START. DS40002061B section
/// 22.7.6 and figure 22-19 have the AVR do that with a repeated START.
#[test]
fn the_twi_writes_the_eeprom_and_reads_it_back() {
    let (mut mcu, eeprom) = board();
    assert_eq!(mcu.run_until(Time::from_ms(20)), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    assert_eq!([mcu.cpu.r[2], mcu.cpu.r[3]], [0x5A, 0xC3]);
    assert!(mcu.cpu.r[4] > 1, "the chip ignored the first poll, in its write cycle");
    assert_eq!(eeprom.memory(&mut mcu.sim)[0x10..0x12], [0x5A, 0xC3]);
}

/// An ATmega328P on a 16 MHz crystal, undivided: the full swing crystal
/// oscillator, DS40002061B table 9-5, and CKDIV8 unprogrammed. It starts
/// 14 CK and 4 ms after power-on (table 9-6).
fn crystal_16mhz() -> Standalone {
    let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8");
    let mut mcu = Standalone::new(config).unwrap();
    let [input, output] = ["PB6", "PB7"].map(|name| mcu.pin(name).unwrap());
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let pins = oscillator::Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.build_component("Y1", None);
    add_crystal(&mut y1, pins, crystal, Capacitance::from_pf(22));
    mcu
}

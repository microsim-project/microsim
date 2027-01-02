//! PicoRVD, a debugger for the CH32V003 that runs on a Raspberry Pi Pico,
//! debugs a CH32V003. Both chips are simulated.
//!
//! The RP2040's boot ROM is not part of Microsim, so the test that runs it is
//! ignored by default. It needs `RP2040_BOOTROM` to name the 16 kB image of a
//! B2 chip.

use microsim_board::file::Board;
use microsim_board::load;
use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, Electrical, Level, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_devices::usb::Host;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_proto::usb;

/// The wiring of PicoRVD's README: "Connect pin PD1 on your CH32V device to the
/// Pico's SWIO pin (defaults to pin GP28), connect CH32V ground to Pico ground,
/// and add a 1Kohm pull-up resistor from SWIO to +3.3v."
const BENCH: &str = r#"
name = "picorvd"

[component.PICO]
board = "raspberry-pi-pico"
firmware = "rp/tests/firmware/picorvd.elf"

[component.U1]
part = "CH32V003F4P6"
firmware = "ch32/tests/third_party/ch32fun-systick.elf"
pin = { VDD = "PICO.3V3", VSS = "PICO.GND", PD1 = "PICO.GP28" }

[component.R1]
resistor = "1 kohm"
pin = { 1 = "PICO.3V3", 2 = "PICO.GP28" }
"#;

/// A file of the repository.
fn file(path: &str) -> Vec<u8> {
    let path = format!("{}/../{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read(&path).unwrap_or_else(|error| panic!("{path}: {error}"))
}

fn bench(sim: &mut Sim) -> Board {
    let rom = std::env::var_os("RP2040_BOOTROM")
        .expect("RP2040_BOOTROM names an image of the RP2040's boot ROM");
    load(BENCH)
        .unwrap()
        .files(|path| Ok(file(path)))
        .memory("PICO.U1", "rom", std::fs::read(rom).unwrap())
        .build(sim)
        .unwrap_or_else(|error| panic!("{error}"))
}

/// What the flash holds of ch32fun's blink, in whole pages of 64 bytes.
fn blink() -> Vec<u8> {
    let mut image = Vec::new();
    for segment in elf_parse(&file("ch32/tests/third_party/ch32fun-blink.elf"), EM_RISCV).unwrap() {
        let end = segment.addr as usize + segment.data.len();
        image.resize(image.len().max(end), 0xFF);
        image[segment.addr as usize..end].copy_from_slice(&segment.data);
    }
    image.resize(image.len().next_multiple_of(64), 0xFF);
    image
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02X}")).collect()
}

/// GDB's end of its remote serial protocol, which appendix E of "Debugging with
/// GDB" has: a packet is `$`, its data, `#` and the sum of the data in two
/// hexadecimal digits. The other side acknowledges it with `+`.
struct Gdb {
    port: AcmPort,
}

impl Gdb {
    async fn send(&mut self, data: &[u8]) {
        let sum = data.iter().fold(0u8, |sum, &byte| sum.wrapping_add(byte));
        self.port.send(&[b"$", data, format!("#{sum:02x}").as_bytes()].concat()).await;
        assert_eq!(self.port.receive().await, b'+', "{}", data.escape_ascii());
    }

    async fn answer(&mut self) -> String {
        assert_eq!(self.port.receive().await, b'$');
        let mut data = Vec::new();
        loop {
            match self.port.receive().await {
                b'#' => break,
                byte => data.push(byte),
            }
        }
        let sum = data.iter().fold(0u8, |sum, &byte| sum.wrapping_add(byte));
        assert_eq!(self.port.bytes_receive(2).await, format!("{sum:02X}").as_bytes());
        self.port.send(b"+").await;
        String::from_utf8(data).unwrap()
    }

    async fn ask(&mut self, data: &str) -> String {
        self.send(data.as_bytes()).await;
        self.answer().await
    }

    async fn order(&mut self, data: &str) {
        assert_eq!(self.ask(data).await, "OK", "{data}");
    }

    /// Have the command `data` run the core until it stops. Returns where it
    /// did: the PC is register 16 of an RV32E, little-endian.
    async fn run(&mut self, data: &str) -> u32 {
        assert_eq!(self.ask(data).await, "T05", "{data}");
        self.pc().await
    }

    async fn pc(&mut self) -> u32 {
        u32::from_str_radix(&self.ask("p10").await, 16).unwrap().swap_bytes()
    }

    /// The monitor command `reset`, in hexadecimal digits.
    async fn reset(&mut self) {
        self.order("qRcmd,7265736574").await;
    }

    /// What GDB's `load` does for an image at address 0. In `vFlashWrite`, `#`,
    /// `$`, `*` and `}` are sent as a `}` and the byte with its bit 5 inverted.
    async fn flash(&mut self, image: &[u8]) {
        self.order(&format!("vFlashErase:0,{:x}", image.len())).await;
        for (chunk, data) in (0..).zip(image.chunks(256)) {
            let mut packet = format!("vFlashWrite:{:x}:", chunk * 256).into_bytes();
            for &byte in data {
                match byte {
                    b'#' | b'$' | b'*' | b'}' => packet.extend([b'}', byte ^ 0x20]),
                    _ => packet.push(byte),
                }
            }
            self.send(&packet).await;
            assert_eq!(self.answer().await, "OK");
        }
        self.order("vFlashDone").await;
    }
}

/// PicoRVD, unchanged, debugs the chip for GDB over its USB serial port, and
/// over SWIO with the program of its PIO block: it resets the chip, programs
/// ch32fun's blink, sets breakpoints, steps, and reads and writes registers and
/// memory. Without hardware breakpoints, it writes `c.ebreak` into the flash
/// whenever the core runs, and takes it out again once that stops.
///
/// In the program, main is at 0x172. The loop from 0x1D4 to 0x210 begins with
/// setting PD0 and waits in 0x1E6 to 0x1EE for 250 ms.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn picorvd_debugs_a_ch32v003_for_gdb() {
    let mut sim = Sim::new();
    let board = bench(&mut sim);
    let net = |name: &str| board.net(name).unwrap_or_else(|| panic!("the board has no {name}"));
    let [dp, dm, pd0] = ["PICO.U1.USB_DP", "PICO.U1.USB_DM", "U1.PD0"].map(net);
    let rails = Rails { vcc: net("PICO.3V3"), gnd: net("PICO.GND") };
    let mut j1 = sim.component_build("J1", None).on(rails);
    // The model's levels take no side between two pulls, so the host has only
    // the pull-down of DM.
    let pull_down = j1.driver_add(dm, Electrical::PLACEHOLDER);
    j1.drive(pull_down, Drive::PullDown);
    let mut host = Host::new(&mut j1, usb::Pins { dp, dm }, "a USB host");
    let mut port = AcmPort::new(&mut j1, &host);
    let session = j1.spawn(|cx| async move {
        while cx.level(dp) != Level::High {
            cx.changed(dp).await;
        }
        let device = host.enumerate(5).await.unwrap();
        port.open(&device, LineCoding::new(115_200)).await.unwrap();
        // It halts the core once DTR is set.
        port.control_lines_set(true, true).await.unwrap();
        let mut gdb = Gdb { port };
        assert!(gdb.ask("qSupported").await.contains("qXfer:memory-map:read+"));
        gdb.reset().await;
        assert_eq!(gdb.pc().await, 0);

        let image = blink();
        gdb.flash(&image).await;
        let read = format!("m0,{:x}", image.len());
        assert!(gdb.ask(&read).await == hex(&image), "the program reads back");

        gdb.reset().await;
        gdb.order("Z0,172,2").await;
        assert_eq!(gdb.run("c").await, 0x172);
        assert_eq!(gdb.run("s").await, 0x174);
        gdb.order("z0,172,2").await;
        gdb.order("Z0,1d4,4").await;
        assert_eq!(gdb.run("c").await, 0x1D4);
        assert_eq!(cx.level(pd0), Level::Low);
        assert_eq!(gdb.run("s").await, 0x1D8);
        assert_eq!(cx.level(pd0), Level::High);
        gdb.order("z0,1d4,4").await;

        // a5 is the address of port D.
        assert_eq!(gdb.ask("pf").await, "00140140");
        gdb.order("Pf=12345678").await;
        assert_eq!(gdb.ask("pf").await, "78563412");
        gdb.order("Pf=40011400").await;
        gdb.order("M20000401,2:abcd").await;
        assert_eq!(&gdb.ask("m20000400,4").await[2..6], "ABCD");

        // GDB's Ctrl-C.
        gdb.send(b"c").await;
        cx.delay(Time::from_ms(1)).await;
        gdb.port.send(&[0x03]).await;
        assert_eq!(gdb.answer().await, "T05");
        let pc = gdb.pc().await;
        assert!((0x1E6..=0x1EE).contains(&pc), "{pc:#x}");
        assert!(gdb.ask(&read).await == hex(&image), "no breakpoint is left");

        // It lets the core run once the port is closed.
        gdb.port.close().await.unwrap();
        cx.changed(pd0).await;
        cx.stop();
    });
    assert_eq!(sim.run_until(Time::from_ms(2_000)), Ok(Stop::Requested));
    sim.result_take(&session).expect("GDB is done");
    assert_eq!(sim.nets().level(pd0), Level::Low);
    // Nothing but the reads of floating pins that the Pico allows.
    assert!(sim.findings().iter().all(|finding| finding.kind == FindingKind::FloatingInput));
}

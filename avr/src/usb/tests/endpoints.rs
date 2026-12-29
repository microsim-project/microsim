//! The endpoints at their registers, from Atmel-7766J sections 21.9 and 22.3
//! to 22.18.

use super::*;
use crate::usb::endpoints::*;

/// EPTYPE of a bulk endpoint, section 22.18.2.
const BULK: u8 = 0b10 << 6;
/// EPDIR of an IN endpoint.
const IN: u8 = 1;
/// EPBK of two banks.
const DOUBLE: u8 = 0b01 << 2;
/// TXINE of UEIENX.
const TXINE: u8 = 1;
/// EPRST1 of UERST.
const EPRST1: u8 = 1 << 1;

/// EPSIZE of a bank of `bytes`, from 8 bytes at 000b to 512 at 110b.
fn epsize(bytes: u16) -> u8 {
    ((bytes / 8).trailing_zeros() as u8) << 4
}

impl Bench {
    /// Select endpoint `n` and activate it as the flow of section 22.6 has
    /// it: set EPEN, write UECFG0X with `uecfg0`, then UECFG1X with
    /// `uecfg1` and ALLOC, at `cycle`.
    fn activate(
        &mut self,
        n: u8,
        uecfg0: u8,
        uecfg1: u8,
        cycle: u64,
    ) -> Result<(), PeripheralFault> {
        self.write(UENUM, n, cycle)?;
        self.write(UECONX, UECONX_EPEN, cycle)?;
        self.write(UECFG0X, uecfg0, cycle)?;
        self.write(UECFG1X, uecfg1 | UECFG1X_ALLOC, cycle)
    }

    /// The controller enabled, with endpoint `n` a bulk IN endpoint of 64
    /// bytes in `banks` and selected.
    fn with_in_endpoint(n: u8, banks: u8) -> Bench {
        let mut bench = Bench::enabled();
        let uecfg1 = epsize(64) | if banks == 2 { DOUBLE } else { 0 };
        bench.activate(n, BULK | IN, uecfg1, 0).unwrap();
        bench
    }

    fn ueintx(&mut self) -> u8 {
        self.read(UEINTX, 0).unwrap()
    }

    /// NBUSYBK of UESTA0X.
    fn nbusybk(&mut self) -> u8 {
        self.read(UESTA0X, 0).unwrap() & 0b11
    }

    /// The byte count, BYCT of UEBCHX and UEBCLX.
    fn byte_count(&mut self) -> u16 {
        let low = self.read(UEBCLX, 0).unwrap();
        let high = self.read(UEBCHX, 0).unwrap();
        u16::from_le_bytes([low, high])
    }

    /// Write `bytes` bytes to UEDATX.
    fn fill(&mut self, bytes: usize) {
        for byte in 0..bytes {
            self.write(UEDATX, byte as u8, 0).unwrap();
        }
    }

    /// Clear TXINI and then FIFOCON in one write, leaving the other bits as
    /// read, as section 22.14.1 has the CPU do once it has written a bank.
    fn send(&mut self) -> Result<(), PeripheralFault> {
        let ueintx = self.ueintx();
        self.write(UEINTX, ueintx & !(UEINTX_TXINI | UEINTX_FIFOCON), 0)
    }
}

const OVERWRITING: &str =
    "overwriting the data of a USB endpoint whose memory overlaps another's (UECFG1X ALLOC)";

fn undefined(what: &'static str) -> Result<(), PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// Section 22.18.2 gives each endpoint register as 0 after reset. UEDATX
/// is the FIFO of an endpoint, which has none until it is configured.
#[test]
fn the_endpoint_registers_reset_to_0() {
    let mut bench = Bench::enabled();
    for n in 0..7 {
        bench.write(UENUM, n, 0).unwrap();
        for addr in (UEINTX..=UEINT).filter(|&addr| addr != UEDATX) {
            let expected = if addr == UENUM { n } else { 0 };
            assert_eq!(bench.read(addr, 0), Ok(expected), "endpoint {n}, {addr:#x}");
        }
    }
}

/// Section 22.5: EPNUM of UENUM selects "the endpoint which will be managed
/// by the CPU", whose registers the CPU then accesses.
#[test]
fn uenum_selects_the_endpoint_whose_registers_are_accessed() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.write(UENUM, 2, 0).unwrap();
    assert_eq!(bench.read(UECONX, 0), Ok(0));
    assert_eq!(bench.read(UECFG0X, 0), Ok(0));
    bench.write(UENUM, 1, 0).unwrap();
    assert_eq!(bench.read(UECONX, 0), Ok(UECONX_EPEN));
    assert_eq!(bench.read(UECFG0X, 0), Ok(BULK | IN));
    assert_eq!(bench.read(UECFG1X, 0), Ok(epsize(64) | UECFG1X_ALLOC));
}

/// Section 22.18.2: "EPNUM = 111b is forbidden". Section 22.1: the
/// controller has endpoints 0 to 6.
#[test]
fn selecting_endpoint_7_faults() {
    let mut bench = Bench::enabled();
    let fault = undefined("selecting a USB endpoint the controller does not have (UENUM)");
    assert_eq!(bench.write(UENUM, 7, 0), fault);
    assert_eq!(bench.read(UENUM, 0), Ok(0));
}

/// Section 22.18.2: CFGOK is "Set by hardware when the endpoint X size
/// parameter (EPSIZE) and the bank parametrization (EPBK) are correct
/// compared to the maximum FIFO capacity and the maximum number of allowed
/// bank". Section 22.1: endpoint 0 takes up to 64 bytes, endpoint 1 up to
/// 256 bytes "in ping-pong mode", and endpoints 2 to 6 up to 64 bytes in
/// ping-pong mode.
#[test]
fn an_endpoint_within_its_limits_is_configured() {
    let mut bench = Bench::enabled();
    bench.activate(0, 0, epsize(64), 0).unwrap();
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
    bench.activate(1, BULK | IN, epsize(256) | DOUBLE, 0).unwrap();
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
    bench.activate(2, BULK, epsize(64) | DOUBLE, 0).unwrap();
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
}

/// Section 22.18.2: "If this bit is cleared, the user should reprogram the
/// UECFG1X register with correct EPSIZE and EPBK values." Section 22.1:
/// endpoint 0 has one bank of up to 64 bytes, and endpoints 2 to 6 banks
/// of up to 64 bytes.
#[test]
fn an_endpoint_beyond_its_limits_is_not_configured() {
    for (n, uecfg1) in [(0, epsize(128)), (0, epsize(64) | DOUBLE), (2, epsize(128))] {
        let mut bench = Bench::enabled();
        bench.activate(n, 0, uecfg1, 0).unwrap();
        assert_eq!(bench.read(UESTA0X, 0), Ok(0), "endpoint {n}, {uecfg1:#x}");
        assert_eq!(bench.read(UECFG1X, 0), Ok(uecfg1 | UECFG1X_ALLOC));
    }
}

/// Section 22.18.2: EPSIZE 111b and EPBK 1xb are "Reserved. Do not use this
/// configuration." Using one faults.
#[test]
fn reserved_sizes_and_bank_counts_fault() {
    let mut bench = Bench::enabled();
    let size = undefined("a reserved USB endpoint size (UECFG1X EPSIZE)");
    assert_eq!(bench.activate(1, BULK, 0b111 << 4, 0), size);
    let banks = undefined("a reserved USB endpoint bank count (UECFG1X EPBK)");
    assert_eq!(bench.activate(1, BULK, 0b10 << 2, 0), banks);
    assert_eq!(bench.activate(1, BULK, 0b11 << 2, 0), banks);
    assert_eq!(bench.read(UECFG1X, 0), Ok(0));
}

/// Section 22.6: "The following flow must be respected in order to
/// activate an endpoint", which sets EPEN before ALLOC. Setting ALLOC with
/// EPEN clear faults.
#[test]
fn allocating_a_disabled_endpoint_faults() {
    let mut bench = Bench::enabled();
    bench.write(UENUM, 1, 0).unwrap();
    bench.write(UECFG0X, BULK, 0).unwrap();
    let fault =
        undefined("allocating the memory of a disabled USB endpoint (UECFG1X ALLOC, UECONX EPEN)");
    assert_eq!(bench.write(UECFG1X, epsize(64) | UECFG1X_ALLOC, 0), fault);
}

/// Section 22.14: "The TXINI bit is set by hardware when the current bank
/// becomes free", and "The FIFOCON bit is set at the same time." RWAL "is
/// set if the firmware can write data to the bank". A configured IN
/// endpoint's banks are free, and the model has them become free as it is
/// configured.
#[test]
fn an_in_endpoint_offers_a_free_bank_once_configured() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL | UEINTX_TXINI);
    assert_eq!(bench.nbusybk(), 0);
    assert_eq!(bench.byte_count(), 0);
}

/// Section 22.13: an OUT endpoint's RXOUTI, FIFOCON and RWAL are set as the
/// host fills a bank. Until then UEINTX is clear and there is nothing to
/// read. The datasheet does not say what reading UEDATX does then. On an
/// ATmega32U4 on a Pro Micro board it gives values that mean nothing: a
/// finding. Section 22.18.2: TXINI "is inactive (cleared) if the endpoint is an
/// OUT endpoint".
#[test]
fn an_out_endpoint_has_no_data_until_the_host_sends_some() {
    let mut bench = Bench::enabled();
    bench.activate(2, BULK, epsize(64), 0).unwrap();
    assert_eq!(bench.ueintx(), 0);
    assert_eq!(bench.byte_count(), 0);
    assert_eq!(bench.read(UEDATX, 0), Ok(0));
    let by = "reading UEDATX with no data in the USB endpoint's bank (UEINTX RWAL)";
    assert_eq!(bench.findings, [Finding::undefined_register(bench.findings[0].time, by)]);
    assert_eq!(bench.write(UEDATX, 0, 0), undefined("writing UEDATX of a USB OUT endpoint"));
}

/// Section 22.18.2: UEDATX reads and writes the FIFO of the endpoint EPNUM
/// selects, which needs it enabled, allocated and configured (section
/// 22.6), and not held in reset (section 22.3). The datasheet does not say
/// what accessing it otherwise does, nor what reading an IN endpoint's
/// does: each faults.
#[test]
fn uedatx_of_an_endpoint_that_cannot_be_used_faults() {
    let mut bench = Bench::enabled();
    let inactive = undefined(INACTIVE);
    bench.write(UENUM, 1, 0).unwrap();
    assert_eq!(bench.write(UEDATX, 0, 0), inactive);
    bench.write(UECONX, UECONX_EPEN, 0).unwrap();
    bench.write(UECFG0X, BULK | IN, 0).unwrap();
    assert_eq!(bench.write(UEDATX, 0, 0), inactive);
    bench.write(UENUM, 2, 0).unwrap();
    bench.activate(2, BULK | IN, epsize(128), 0).unwrap();
    assert_eq!(bench.write(UEDATX, 0, 0), inactive);
    let mut bench = Bench::with_in_endpoint(1, 1);
    let fault = PeripheralFault::Undefined { what: "reading UEDATX of a USB IN endpoint" };
    assert_eq!(bench.read(UEDATX, 0), Err(fault));
}

/// Section 22.18.2: the byte count "(for IN endpoint) increased after each
/// writing into the endpoint", in BYCT10:8 of UEBCHX and BYCT7:0 of UEBCLX.
/// RWAL is cleared "when the bank is full". The datasheet does not say what
/// writing a full bank does: it faults.
#[test]
fn writing_uedatx_fills_the_bank_and_counts_its_bytes() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.fill(3);
    assert_eq!(bench.byte_count(), 3);
    bench.fill(61);
    assert_eq!(bench.byte_count(), 64);
    assert_eq!(bench.ueintx() & UEINTX_RWAL, 0);
    let fault =
        undefined("writing UEDATX while the USB endpoint's bank cannot be written (UEINTX RWAL)");
    assert_eq!(bench.write(UEDATX, 0, 0), fault);
    let mut bench = Bench::enabled();
    bench.activate(1, BULK | IN, epsize(256), 0).unwrap();
    bench.fill(256);
    assert_eq!(bench.byte_count(), 0x100);
    assert_eq!(bench.read(UEBCHX, 0), Ok(1));
}

/// Section 22.14: the CPU "clears the FIFOCON bit to allow the USB
/// controller to send the data". With one bank there is no free bank until
/// it is sent: TXINI, FIFOCON and RWAL stay clear, and NBUSYBK counts one
/// busy bank (section 22.18.2).
#[test]
fn clearing_fifocon_hands_a_single_bank_over() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.fill(8);
    bench.send().unwrap();
    assert_eq!(bench.ueintx(), 0);
    assert_eq!(bench.nbusybk(), 1);
    assert_eq!(bench.byte_count(), 0);
}

/// Section 22.14: with two banks, clearing FIFOCON "also switches to the
/// next data bank", and where that is free "TXINI is set immediately".
/// Section 22.18.2: CURRBK of UESTA1X gives the current bank, and NBUSYBK
/// the busy ones.
#[test]
fn with_two_banks_the_next_bank_is_free_at_once() {
    let mut bench = Bench::with_in_endpoint(2, 2);
    bench.fill(8);
    bench.send().unwrap();
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL | UEINTX_TXINI);
    assert_eq!(bench.nbusybk(), 1);
    assert_eq!(bench.read(UESTA1X, 0), Ok(1));
    bench.fill(4);
    bench.send().unwrap();
    assert_eq!(bench.ueintx(), 0);
    assert_eq!(bench.nbusybk(), 2);
    assert_eq!(bench.read(UESTA1X, 0), Ok(0));
}

/// Section 22.14: "TXINI shall always be cleared before clearing FIFOCON."
/// Clearing FIFOCON while TXINI stays set faults.
#[test]
fn clearing_fifocon_before_txini_faults() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.fill(1);
    let fault = undefined("clearing FIFOCON before TXINI (UEINTX)");
    assert_eq!(bench.write(UEINTX, UEINTX_TXINI, 0), fault);
    assert_eq!(bench.nbusybk(), 0);
    bench.write(UEINTX, UEINTX_FIFOCON, 0).unwrap();
    bench.write(UEINTX, 0, 0).unwrap();
    assert_eq!(bench.nbusybk(), 1);
}

/// Section 22.18.2: the interrupt flags "Shall be cleared by software.
/// Setting by software has no effect", and neither has setting FIFOCON.
#[test]
fn ueintxs_flags_cannot_be_set_by_software() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.write(UEINTX, UEINTX_FIFOCON | UEINTX_RWAL, 0).unwrap();
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL);
    bench.write(UEINTX, !UEINTX_KILLBK, 0).unwrap();
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL);
    let mut bench = Bench::enabled();
    bench.activate(2, BULK, epsize(64), 0).unwrap();
    bench.write(UEINTX, 0xFF, 0).unwrap();
    assert_eq!(bench.ueintx(), 0);
}

/// Section 22.18.2: KILLBK is set "to kill the last written bank", and
/// "Cleared by hardware when the bank is killed". The killed bank is free
/// again, which sets TXINI (section 22.14), and with two banks becomes the
/// current one.
#[test]
fn killbk_kills_the_last_bank_handed_over() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.fill(8);
    bench.send().unwrap();
    bench.write(UEINTX, UEINTX_KILLBK, 0).unwrap();
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL | UEINTX_TXINI);
    assert_eq!(bench.nbusybk(), 0);
    assert_eq!(bench.byte_count(), 0);
    let mut bench = Bench::with_in_endpoint(2, 2);
    for _ in 0..2 {
        bench.fill(8);
        bench.send().unwrap();
    }
    bench.write(UEINTX, UEINTX_KILLBK, 0).unwrap();
    assert_eq!(bench.nbusybk(), 1);
    assert_eq!(bench.read(UESTA1X, 0), Ok(1));
    assert_eq!(bench.ueintx() & UEINTX_TXINI, UEINTX_TXINI);
}

/// Section 22.18.2: CURRBK is the current bank. The datasheet does not say
/// which that is after KILLBK, if the CPU has not written to its own. An
/// ATmega32U4 on a Pro Micro board goes back to the killed one.
#[test]
fn killbk_goes_back_to_the_killed_bank() {
    let mut bench = Bench::with_in_endpoint(2, 2);
    bench.fill(3);
    bench.send().unwrap();
    assert_eq!(bench.read(UESTA1X, 0), Ok(1));
    bench.write(UEINTX, !0, 0).unwrap();
    assert_eq!(bench.read(UESTA1X, 0), Ok(0));
    assert_eq!((bench.nbusybk(), bench.byte_count()), (0, 0));
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL | UEINTX_TXINI);
}

/// The abort flow of section 22.14.1.1 kills banks only while NBUSYBK is
/// not 0. The datasheet does not say what KILLBK does to bytes that the CPU
/// has written but not handed over, with no busy bank. An ATmega32U4 on a Pro
/// Micro board keeps them.
#[test]
fn killbk_with_only_the_cpus_bank_written_does_nothing() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.write(UEDATX, 0x55, 0).unwrap();
    let before = bench.ueintx();
    bench.write(UEINTX, UEINTX_FIFOCON | UEINTX_KILLBK | UEINTX_TXINI, 0).unwrap();
    assert_eq!((bench.ueintx(), bench.byte_count()), (before, 1));
}

/// Section 22.18.2: KILLBK is set "to kill the last written bank". With none
/// written there is nothing to kill. The USB core of the Arduino Leonardo
/// writes 0xFE to UEINTX of such an endpoint each time the device is
/// configured, and sends from it on hardware.
#[test]
fn killbk_with_nothing_written_does_nothing() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.write(UEINTX, !UEINTX_TXINI, 0).unwrap();
    assert_eq!((bench.nbusybk(), bench.byte_count()), (0, 0));
    bench.write(UEDATX, 0x55, 0).unwrap();
    bench.write(UEINTX, !UEINTX_FIFOCON & !UEINTX_KILLBK, 0).unwrap();
    assert_eq!(bench.nbusybk(), 1);
}

/// Section 22.3: setting EPRSTx resets the endpoint's state machine, clears
/// its banks and restores UEINTX, UESTA0X and UESTA1X, and "The endpoint
/// configuration remains active and the endpoint is still enabled".
/// Section 22.18.2: clearing EPRSTx completes the reset "and start using
/// the endpoint".
///
/// Restoring UESTA0X would clear CFGOK, with which section 22.6 has the
/// endpoint not acknowledge packets, against the configuration remaining
/// active. No hardware test settles which: the model keeps CFGOK.
#[test]
fn uerst_resets_the_endpoint_and_holds_it_until_cleared() {
    let mut bench = Bench::with_in_endpoint(1, 2);
    bench.fill(8);
    bench.send().unwrap();
    bench.fill(2);
    bench.write(UERST, EPRST1, 0).unwrap();
    assert_eq!(bench.ueintx(), 0);
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
    assert_eq!(bench.read(UESTA1X, 0), Ok(0));
    assert_eq!(bench.write(UEDATX, 0, 0), undefined(INACTIVE));
    assert_eq!(bench.read(UECONX, 0), Ok(UECONX_EPEN));
    assert_eq!(bench.read(UECFG1X, 0), Ok(epsize(64) | DOUBLE | UECFG1X_ALLOC));
    bench.write(UERST, 0, 0).unwrap();
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL | UEINTX_TXINI);
    assert_eq!(bench.byte_count(), 0);
}

/// Section 22.6: "A clear of EPEN acts as an endpoint reset", and "The
/// configuration of the endpoint is kept (EPSIZE, EPBK, ALLOC kept)" and
/// its memory "is still reserved". Setting EPEN again makes it usable.
#[test]
fn clearing_epen_resets_the_endpoint_but_keeps_its_configuration() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.fill(8);
    bench.send().unwrap();
    bench.write(UECONX, 0, 0).unwrap();
    assert_eq!(bench.ueintx(), 0);
    assert_eq!(bench.nbusybk(), 0);
    assert_eq!(bench.read(UECFG0X, 0), Ok(BULK | IN));
    assert_eq!(bench.read(UECFG1X, 0), Ok(epsize(64) | UECFG1X_ALLOC));
    bench.write(UECONX, UECONX_EPEN, 0).unwrap();
    assert_eq!(bench.ueintx(), UEINTX_FIFOCON | UEINTX_RWAL | UEINTX_TXINI);
}

/// Section 22.11: STALLRQ is set to answer with STALL, and "Setting
/// STALLRQC automatically clears the STALLRQ bit. The STALLRQC bit is also
/// immediately cleared by hardware". RSTDT too is "Cleared by hardware
/// instantaneously" (section 22.18.2). RWAL "is never set if STALLRQ is
/// set".
#[test]
fn stallrq_is_set_and_stallrqc_clears_it() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.write(UECONX, UECONX_EPEN | UECONX_STALLRQ, 0).unwrap();
    assert_eq!(bench.read(UECONX, 0), Ok(UECONX_EPEN | UECONX_STALLRQ));
    assert_eq!(bench.ueintx() & UEINTX_RWAL, 0);
    bench.write(UECONX, UECONX_EPEN, 0).unwrap();
    assert_eq!(bench.read(UECONX, 0), Ok(UECONX_EPEN | UECONX_STALLRQ));
    let clear = UECONX_EPEN | UECONX_STALLRQ | UECONX_STALLRQC | UECONX_RSTDT;
    bench.write(UECONX, clear, 0).unwrap();
    assert_eq!(bench.read(UECONX, 0), Ok(UECONX_EPEN));
    assert_eq!(bench.ueintx() & UEINTX_RWAL, UEINTX_RWAL);
}

/// Figure 22-5: a flag of UEINTX with its enable in UEIENX sets the
/// endpoint's EPINTx, which requests the USB Endpoint interrupt. Section
/// 22.18.2: EPINTx "Cleared by hardware when the interrupt source is
/// served". The flag is seen from the clock edge after it is raised.
#[test]
fn an_enabled_flag_requests_the_endpoint_interrupt() {
    let mut bench = Bench::enabled();
    bench.write(UENUM, 1, 0).unwrap();
    bench.write(UEIENX, TXINE, 0).unwrap();
    bench.activate(1, BULK | IN, epsize(64), 10).unwrap();
    let endpoint = 1 << Vectors::as_on_the_atmega32u4().endpoint;
    assert_eq!(bench.usb.interrupts(10), 0);
    assert_eq!(bench.usb.interrupts(11), endpoint);
    assert_eq!(bench.read(UEINT, 11), Ok(0b10));
    bench.write(UEINTX, !(UEINTX_TXINI | UEINTX_KILLBK), 12).unwrap();
    assert_eq!(bench.usb.interrupts(13), 0);
    assert_eq!(bench.read(UEINT, 13), Ok(0));
}

/// Section 21.9 and table 21-1: endpoints 0 to 5 are allocated in order.
/// Freeing endpoint 3's memory slides endpoint 4 down, and allocating it
/// again bigger slides endpoint 4 up, but "The Endpoint 5 does not move and
/// a memory conflict appear, in that both Endpoint 4 and 5 use a common
/// area. The data of those endpoints are potentially lost." "CFGOK is set
/// by hardware even in the case where there is a "conflict"". Overwriting the
/// data of the other faults.
#[test]
fn freeing_and_allocating_bigger_slides_the_next_endpoint_into_a_conflict() {
    let mut bench = Bench::enabled();
    bench.activate(0, 0, epsize(64), 0).unwrap();
    for n in 1..6 {
        bench.activate(n, BULK | IN, epsize(64), 0).unwrap();
    }
    bench.write(UENUM, 3, 0).unwrap();
    bench.write(UECFG1X, epsize(64), 0).unwrap();
    bench.write(UECFG1X, epsize(64) | DOUBLE | UECFG1X_ALLOC, 0).unwrap();
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
    for n in 2..=4 {
        bench.write(UENUM, n, 0).unwrap();
        assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
        assert_eq!(bench.write(UEDATX, 0, 0), Ok(()), "endpoint {n}");
    }
    bench.write(UENUM, 5, 0).unwrap();
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
    assert_eq!(bench.write(UEDATX, 0, 0), undefined(OVERWRITING));
}

/// Atmel-7799E section 20.6: endpoints 0, 3, 4 and then 2, as LUFA 100807
/// allocates them, against "The firmware shall thus configure them in the same
/// order". Endpoint 2 slides endpoint 3 by its 8 bytes and "the ki+2 and upper
/// Endpoint memory does not slide", so that the last 8 bytes of endpoint 3 are
/// the first of endpoint 4. A packet of up to 56 bytes does not reach them.
#[test]
fn endpoints_that_overlap_work_until_one_overwrites_the_data_of_the_other() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    bench.activate(0, 0, epsize(8), 0).unwrap();
    bench.activate(3, BULK | IN, epsize(64), 0).unwrap();
    bench.activate(4, BULK | IN, epsize(64), 0).unwrap();
    bench.activate(2, BULK | IN, epsize(8), 0).unwrap();
    bench.write(UENUM, 4, 0).unwrap();
    bench.fill(1);
    bench.write(UENUM, 3, 0).unwrap();
    bench.fill(56);
    assert_eq!(bench.write(UEDATX, 0, 0), undefined(OVERWRITING));
    assert_eq!(bench.byte_count(), 56);
}

/// Section 21.9: "Deactivate and reactivate the same Endpoint with the same
/// parameters does not lead to a "slide" of the higher endpoints. For those
/// endpoints, the data are preserved." Table 21-1 deactivates with EPEN.
#[test]
fn reactivating_an_endpoint_with_the_same_parameters_keeps_the_next_ones_data() {
    let mut bench = Bench::enabled();
    for n in 3..5 {
        bench.activate(n, BULK | IN, epsize(64), 0).unwrap();
    }
    bench.fill(1);
    bench.activate(3, BULK | IN, epsize(64), 0).unwrap();
    bench.write(UECONX, 0, 0).unwrap();
    bench.activate(3, BULK | IN, epsize(64), 0).unwrap();
    bench.write(UENUM, 4, 0).unwrap();
    assert_eq!(bench.byte_count(), 1);
    assert_eq!(bench.write(UEDATX, 0, 0), Ok(()));
}

/// Section 21.9: an endpoint's memory that slides "its data is lost". The
/// datasheet does not say what becomes of its banks: sliding an endpoint
/// that holds data faults, and changes nothing.
#[test]
fn sliding_an_endpoint_that_holds_data_faults() {
    let mut bench = Bench::enabled();
    for n in 3..5 {
        bench.activate(n, BULK | IN, epsize(64), 0).unwrap();
    }
    bench.fill(1);
    bench.write(UENUM, 3, 0).unwrap();
    let fault = undefined("moving the memory of a USB endpoint that holds data (UECFG1X ALLOC)");
    assert_eq!(bench.write(UECFG1X, epsize(64), 0), fault);
    assert_eq!(bench.read(UECFG1X, 0), Ok(epsize(64) | UECFG1X_ALLOC));
    bench.write(UENUM, 4, 0).unwrap();
    assert_eq!(bench.byte_count(), 1);
}

/// Section 21.1: the DPRAM has 832 bytes. Section 22.6: "CFGOK is will not
/// be sent if the Endpoint size parameter is bigger than the DPRAM size",
/// but the datasheet does not say what allocating more than is left does:
/// it faults.
#[test]
fn allocating_past_the_end_of_the_dpram_faults() {
    let mut bench = Bench::enabled();
    bench.activate(0, 0, epsize(64), 0).unwrap();
    bench.activate(1, BULK | IN, epsize(256) | DOUBLE, 0).unwrap();
    bench.activate(2, BULK | IN, epsize(64) | DOUBLE, 0).unwrap();
    bench.activate(3, BULK | IN, epsize(64) | DOUBLE, 0).unwrap();
    let fault =
        undefined("allocating USB endpoint memory past the end of the DPRAM (UECFG1X ALLOC)");
    assert_eq!(bench.activate(4, BULK | IN, epsize(8), 0), fault);
    assert_eq!(bench.read(UECFG1X, 0), Ok(0));
}

/// The flow of section 22.6 configures an endpoint before allocating it,
/// and section 21.9 frees the memory before configuring it again. The
/// datasheet does not say what changing an allocated endpoint's
/// configuration does: it faults. Writing the same configuration again
/// changes nothing.
#[test]
fn changing_an_allocated_endpoints_configuration_faults() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    let uecfg0 = undefined("changing the type or direction of an allocated USB endpoint (UECFG0X)");
    assert_eq!(bench.write(UECFG0X, BULK, 0), uecfg0);
    let uecfg1 = undefined("changing the size or banks of an allocated USB endpoint (UECFG1X)");
    assert_eq!(bench.write(UECFG1X, epsize(32) | UECFG1X_ALLOC, 0), uecfg1);
    bench.activate(1, BULK | IN, epsize(64), 0).unwrap();
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
}

/// Section 22.18.2: EPDIR sets "an IN direction for bulk, interrupt or
/// isochronous endpoints", and control endpoints are OUT. The datasheet
/// does not say what an IN control endpoint is: configuring one faults.
#[test]
fn an_in_control_endpoint_faults() {
    let mut bench = Bench::enabled();
    let fault = undefined("setting the IN direction of a USB control endpoint (UECFG0X EPDIR)");
    assert_eq!(bench.activate(0, IN, epsize(64), 0), fault);
}

/// An isochronous endpoint has no handshake (USB 2.0 section 8.5.5), so the
/// datasheet's STALLRQ, which sends a STALL (section 22.11), has no meaning
/// there: it faults.
#[test]
fn requesting_a_stall_of_an_isochronous_endpoint_faults() {
    let fault = undefined("requesting a STALL of a USB isochronous endpoint (UECONX STALLRQ)");
    let mut bench = Bench::enabled();
    bench.activate(1, EPTYPE_ISOCHRONOUS, epsize(64), 0).unwrap();
    assert_eq!(bench.write(UECONX, UECONX_EPEN | UECONX_STALLRQ, 0), fault);
    assert_eq!(bench.write(UECONX, UECONX_EPEN | UECONX_STALLRQC, 0), Ok(()));

    let mut bench = Bench::enabled();
    bench.write(UENUM, 1, 0).unwrap();
    bench.write(UECONX, UECONX_EPEN | UECONX_STALLRQ, 0).unwrap();
    assert_eq!(bench.write(UECFG0X, EPTYPE_ISOCHRONOUS, 0), fault);
}

/// Section 22.12: TXINI "is set when the bank is ready to accept a new IN
/// packet", and FIFOCON and RWAL of a control endpoint are "always 0". The
/// datasheet does not say when the bank is ready first: the model has it so
/// once the endpoint is configured.
#[test]
fn a_control_endpoint_offers_its_bank_without_fifocon_and_rwal() {
    let mut bench = Bench::enabled();
    bench.activate(0, 0, epsize(8), 0).unwrap();
    assert_eq!(bench.ueintx(), UEINTX_TXINI);
    bench.fill(3);
    assert_eq!(bench.byte_count(), 3);
    assert_eq!(bench.read(UEDATX, 0), Ok(0));
    assert_eq!(bench.findings.len(), 1, "there is nothing to read");
    // Clearing FIFOCON, which is 0, does nothing.
    bench.write(UEINTX, !UEINTX_FIFOCON, 0).unwrap();
    assert_eq!((bench.ueintx(), bench.nbusybk()), (UEINTX_TXINI, 0));
    bench.write(UEINTX, !UEINTX_TXINI, 0).unwrap();
    assert_eq!((bench.ueintx(), bench.nbusybk()), (0, 1));
}

/// Atmel-7799E section 21.18.14: a "control endpoint can not be configured in
/// dual bank mode". The datasheets do not say what trying to does: it faults.
#[test]
fn a_control_endpoint_with_two_banks_faults() {
    for kind in [Kind::WithVbus, Kind::WithoutVbus] {
        let mut bench = Bench::enabled_of(kind);
        let fault = undefined("a USB control endpoint with two banks (UECFG1X EPBK)");
        assert_eq!(bench.activate(3, 0, epsize(8) | DOUBLE, 0), fault);
    }
}

/// Section 22.2: clearing USBE resets the controller, its registers and
/// "the endpoint banks".
#[test]
fn clearing_usbe_resets_the_endpoints() {
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.fill(8);
    bench.write(USBCON, USBCON_FRZCLK, 0).unwrap();
    bench.write(USBCON, USBCON_USBE, 0).unwrap();
    assert_eq!(bench.read(UENUM, 0), Ok(0));
    bench.write(UENUM, 1, 0).unwrap();
    for addr in (UEINTX..=UEINT).filter(|&addr| addr != UEDATX) {
        let expected = if addr == UENUM { 1 } else { 0 };
        assert_eq!(bench.read(addr, 0), Ok(expected), "{addr:#x}");
    }
    assert_eq!(bench.write(UEDATX, 0, 0), undefined(INACTIVE));
}

/// Section 22.18.2: the reserved bits are "always 0. Do not set these
/// bits." Setting one faults. UESTA1X, the byte count and UEINT are
/// read-only, and writing them does nothing.
#[test]
fn setting_a_reserved_endpoint_bit_faults_and_read_only_registers_stay() {
    let mut bench = Bench::enabled();
    let reserved = [
        (UENUM, "setting a reserved bit of UENUM", 0b1111_1000),
        (UERST, "setting a reserved bit of UERST", 0b1000_0000),
        (UECONX, "setting a reserved bit of UECONX", 0b1100_0110),
        (UECFG0X, "setting a reserved bit of UECFG0X", 0b0011_1110),
        (UECFG1X, "setting a reserved bit of UECFG1X", 0b1000_0001),
        (UESTA0X, "setting a reserved bit of UESTA0X", 0b0001_0000),
        (UEIENX, "setting a reserved bit of UEIENX", 0b0010_0000),
    ];
    for (addr, what, bits) in reserved {
        for bit in (0..8).filter(|bit| bits & 1 << bit != 0) {
            assert_eq!(bench.write(addr, 1 << bit, 0), undefined(what), "{addr:#x}, bit {bit}");
        }
    }
    let mut bench = Bench::with_in_endpoint(1, 1);
    bench.fill(3);
    for addr in [UESTA1X, UEBCLX, UEBCHX, UEINT] {
        bench.write(addr, 0xFF, 0).unwrap();
    }
    assert_eq!(bench.read(UESTA1X, 0), Ok(0));
    assert_eq!(bench.byte_count(), 3);
    assert_eq!(bench.read(UEINT, 0), Ok(0));
}

/// Atmel-7799E section 21.1: endpoint 0 takes up to 64 bytes, endpoints 1
/// and 2 up to 64 bytes, and endpoints 3 and 4 up to 64 bytes "with
/// ping-pong mode". Endpoints 1 and 2 have one bank only. The sizes here
/// fit the 176 bytes of section 20.1.
#[test]
fn without_vbus_the_endpoints_have_atmel_7799es_limits() {
    let within = [(0, epsize(64)), (1, epsize(32)), (2, epsize(32)), (3, epsize(16) | DOUBLE)];
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    for (n, uecfg1) in within {
        bench.activate(n, if n == 0 { 0 } else { BULK }, uecfg1, 0).unwrap();
        assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK), "endpoint {n}, {uecfg1:#x}");
    }
    for (n, uecfg1) in [(1, epsize(8) | DOUBLE), (2, epsize(8) | DOUBLE)] {
        let mut bench = Bench::enabled_of(Kind::WithoutVbus);
        bench.activate(n, BULK, uecfg1, 0).unwrap();
        assert_eq!(bench.read(UESTA0X, 0), Ok(0), "endpoint {n}, {uecfg1:#x}");
    }
}

/// Atmel-7799E section 20.1: 176 bytes of DPRAM. Endpoints 0 to 2 of 64
/// bytes take 192, so endpoint 2 runs past the end.
#[test]
fn without_vbus_the_dpram_is_176_bytes() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    bench.activate(0, 0, epsize(64), 0).unwrap();
    bench.activate(1, BULK | IN, epsize(64), 0).unwrap();
    assert_eq!(bench.read(UESTA0X, 0), Ok(UESTA0X_CFGOK));
    let past = bench.activate(2, BULK | IN, epsize(64), 0);
    assert!(past.is_err(), "{past:?}");
}

/// Atmel-7799E table 21-3: EPSIZE 011 is 64 bytes, and 100 to 111 are
/// "Reserved". Using one faults.
#[test]
fn without_vbus_sizes_above_64_bytes_are_reserved() {
    for epsize in 0b100..=0b111 {
        let mut bench = Bench::enabled_of(Kind::WithoutVbus);
        let fault = undefined("a reserved USB endpoint size (UECFG1X EPSIZE)");
        assert_eq!(bench.activate(1, BULK, epsize << 4, 0), fault, "{epsize:03b}");
    }
}

/// Atmel-7799E section 21.1: "four other endpoints", besides endpoint 0.
/// Section 21.18.8: EPNUM selects "the hardware endpoint number", so
/// selecting endpoint 5 to 7 faults. Section 21.18.9: UERST has EPRST4 to
/// EPRST0, and bits 7 to 5 are reserved.
#[test]
fn without_vbus_there_are_five_endpoints() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    bench.write(UENUM, 4, 0).unwrap();
    let fault = undefined("selecting a USB endpoint the controller does not have (UENUM)");
    for n in 5..8 {
        assert_eq!(bench.write(UENUM, n, 0), fault, "endpoint {n}");
    }
    assert_eq!(bench.read(UENUM, 0), Ok(4));
    bench.write(UERST, 0b1_1111, 0).unwrap();
    bench.write(UERST, 0, 0).unwrap();
    for bit in 5..8 {
        let fault = undefined("setting a reserved bit of UERST");
        assert_eq!(bench.write(UERST, 1 << bit, 0), fault, "bit {bit}");
    }
}

/// Atmel-7799E section 21.18.19: UEINT's EPINT4 to EPINT0 flag the
/// endpoint whose interrupt is requested. Table 11-1: the USB Endpoint
/// interrupt is vector 13, counted from 1.
#[test]
fn without_vbus_an_enabled_flag_requests_the_endpoint_interrupt() {
    let mut bench = Bench::enabled_of(Kind::WithoutVbus);
    bench.write(UENUM, 4, 0).unwrap();
    bench.write(UEIENX, TXINE, 0).unwrap();
    bench.activate(4, BULK | IN, epsize(16), 10).unwrap();
    assert_eq!(bench.usb.interrupts(11), 1 << 12);
    assert_eq!(bench.read(UEINT, 11), Ok(0b1_0000));
}

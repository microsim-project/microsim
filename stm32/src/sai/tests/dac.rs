//! Tests of the SAI with a real DAC on its bus, the PCM5102A of
//! `microsim-parts`.

use microsim_core::sim::net::Rails;
use microsim_parts::audio::pcm5102a;

use super::*;

/// The bench with the DAC on block A, whose system clock is MCLK or at ground.
/// Returns its outputs.
fn with_dac(has_mclk: bool) -> (Bench, [NetId; 2]) {
    let mut b = bench();
    b.mcu.volts_set(3.3);
    let Rails { vcc, gnd } = b.mcu.rails;
    // XSMT, FMT, FLT and DEMP are tied to the rails, which need a level for
    // that.
    let mut supply = b.part();
    for (rail, drive) in [(vcc, Drive::High), (gnd, Drive::Low)] {
        let driver = supply.driver_add(rail, Electrical::PLACEHOLDER);
        supply.drive(driver, drive);
    }
    let bus = b.pins(A);
    let mclk = b.mcu.pad(PADS[A][0]).unwrap();
    let [outl, outr] = ["OUTL", "OUTR"].map(|name| b.mcu.sim.net_add(name));
    pcm5102a::add(
        &mut b.part(),
        pcm5102a::Pins {
            bck: bus.sck,
            lrck: bus.ws,
            din: bus.sd,
            sck: if has_mclk { mclk } else { gnd },
            fmt: gnd,
            flt: gnd,
            demp: gnd,
            xsmt: vcc,
            cpvdd: vcc,
            cpgnd: gnd,
            dgnd: gnd,
            outl,
            outr,
        },
    );
    (b, [outl, outr])
}

/// I2S at 31.25 kHz, which is 32 kHz within the DAC's 4 %, without MCLK and
/// with one of 256 times that.
#[test]
fn a_dac_plays_what_the_sai_sends() {
    for (cr1, has_mclk) in [(SENDS, false), (BITS_16 | CKSTR | MCKEN | 2 << 20, true)] {
        let (mut b, out) = with_dac(has_mclk);
        let samples = [0x4000, 0xE000];
        b.setup(A, cr1, I2S, STEREO).fill(A, &samples).fill(A, &samples).enable(A);
        for _ in 0..50 {
            b.fill(A, &samples).pass(32);
        }
        let volts = out.map(|net| b.mcu.nets().voltage(net, b.mcu.rails.gnd).unwrap());
        // 2.1 V RMS is full scale (SLAS859C section 8.5).
        for (volts, part) in volts.into_iter().zip([0.5, -0.25]) {
            assert!((volts / (2.1 * 2f64.sqrt()) - part).abs() < 1e-4, "{volts} V");
        }
        assert_eq!(b.mcu.sim.findings(), []);
    }
}

//! The clocks of the peripherals that can go on in Stop mode: PCLK, the LSI or
//! the LSE, as RCC_CCIPR selects for each.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_stm32::Shared;
use microsim_stm32::oscillator::Oscillator;

/// A peripheral's kernel clock, whose edges count what happens.
#[derive(Clone, Copy)]
pub(crate) enum Kernel {
    /// PCLK: its edge 0 at an HCLK cycle, and the HCLK cycles between two.
    Pclk {
        from: u64,
        divider: u64,
    },
    Lsi,
    Lse,
}

impl Kernel {
    /// PCLK, with its edge 0 at the cycle being processed.
    pub fn pclk(cx: &BusCx) -> Kernel {
        Kernel::Pclk { from: cx.cycle, divider: cx.shared::<Shared>().clocks.apb_divider() }
    }

    fn oscillator<'a>(self, cx: &'a BusCx) -> Option<&'a Oscillator> {
        let shared = cx.shared::<Shared>();
        match self {
            Kernel::Pclk { .. } => None,
            Kernel::Lsi => Some(&shared.lsi),
            Kernel::Lse => shared.lse.as_ref(),
        }
    }

    /// Whether it is PCLK or an oscillator that is on.
    pub fn is_running(self, cx: &BusCx) -> bool {
        matches!(self, Kernel::Pclk { .. })
            || self.oscillator(cx).is_some_and(|oscillator| oscillator.started().is_some())
    }

    /// The last edge at or before the cycle being processed. An oscillator
    /// that starts up has had none.
    pub fn now(self, cx: &BusCx) -> Option<u64> {
        match self {
            Kernel::Pclk { from, divider } => Some((cx.cycle - from) / divider),
            // Not the time of the edge `cx.cycle`, which is an old one while
            // RCC has only just opened the peripheral's gate.
            _ => self.oscillator(cx)?.edge_at_or_before(cx.time()),
        }
    }

    /// The `n`th edge after the cycle being processed.
    pub fn after(self, n: u64, cx: &BusCx) -> u64 {
        self.now(cx).map_or(n - 1, |now| now + n)
    }

    /// The first edge at or after `time`.
    pub fn at_or_after(self, time: Time, cx: &BusCx) -> u64 {
        if let Kernel::Pclk { from, divider } = self {
            return cx.clock.edge_at_or_after(time).saturating_sub(from).div_ceil(divider);
        }
        let edge = self.oscillator(cx).and_then(|oscillator| oscillator.edge_at_or_after(time));
        edge.expect("RCC keeps the kernel clock running")
    }

    /// The HCLK cycle at which the chip sees an edge.
    pub fn cycle_of(self, edge: u64, cx: &BusCx) -> u64 {
        if let Kernel::Pclk { from, divider } = self {
            return from + edge * divider;
        }
        let time = self.oscillator(cx).and_then(|oscillator| oscillator.edge(edge));
        cx.clock.edge_at_or_after(time.expect("RCC keeps the kernel clock running"))
    }

    /// Tell RCC that a peripheral runs from this clock, or stops, so that it
    /// keeps PCLK as it is meanwhile, if that is the clock.
    pub fn hold(self, running: bool, cx: &mut BusCx) {
        if matches!(self, Kernel::Pclk { .. }) {
            cx.shared_mut::<Shared>().clocks.pclk_hold(running);
        }
    }
}

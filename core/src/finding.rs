//! Findings: things the simulation noticed that are probably mistakes,
//! though not certainly.
//!
//! A [`Fault`](crate::Fault) is something the emulator refuses to guess its
//! way past. A finding is softer: firmware or a board doing something that
//! works by luck on hardware, if at all, such as reading an input that
//! nothing drives. A finding stops the run as a fault does, unless the
//! simulation was told to allow that kind with
//! [`Sim::allow`](crate::sim::Sim::allow). Allowed findings are still
//! recorded, in [`Sim::findings`](crate::sim::Sim::findings).

use std::fmt;

use crate::sim::Time;
use crate::sim::net::NetId;

/// The kinds of finding.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FindingKind {
    /// An input that matters was read while its net was floating: nothing
    /// drove it and no pull held it. On hardware it reads as noise.
    FloatingInput,
}

impl fmt::Display for FindingKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            FindingKind::FloatingInput => "read a floating input",
        })
    }
}

/// One finding: what, on which net, when, and who noticed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Finding {
    pub kind: FindingKind,
    pub net: NetId,
    pub time: Time,
    /// What noticed it, such as "a GPIO input register".
    pub by: &'static str,
}

impl Finding {
    /// `by` read `net` at `time`, and it was floating.
    pub fn floating_input(net: NetId, time: Time, by: &'static str) -> Finding {
        Finding { kind: FindingKind::FloatingInput, net, time, by }
    }
}

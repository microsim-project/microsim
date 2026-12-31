//! What an access says of who makes it, and the memories that go by it.

/// What an access says of who makes it, for a chip whose bus carries that, as
/// HNONSEC and HPROT of an AHB do.
///
/// Only an ARMv8-M core tells, and a bus master that is asked to. All other
/// accesses have [`Rights::ALL`], whatever the core is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rights {
    /// A Secure access, and not a Non-secure one.
    pub secure: bool,
    /// An access of privileged code, or of a bus master that acts for it.
    pub privileged: bool,
}

impl Rights {
    /// Secure and privileged.
    pub const ALL: Rights = Rights { secure: true, privileged: true };

    /// The place of these rights in an [`Allowed`].
    const fn bit(self) -> u8 {
        1 << (self.secure as u8 | (self.privileged as u8) << 1)
    }
}

/// Which accesses something takes, by their [`Rights`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Allowed(u8);

impl Allowed {
    /// Those with the rights for which `takes` is true. One need not follow
    /// from another: some hardware refuses a Secure access to what is
    /// Non-secure.
    pub fn by(takes: impl Fn(Rights) -> bool) -> Self {
        let mut allowed = Allowed(0);
        for secure in [false, true] {
            for privileged in [false, true] {
                let rights = Rights { secure, privileged };
                if takes(rights) {
                    allowed.0 |= rights.bit();
                }
            }
        }
        allowed
    }

    /// Whether an access with `rights` is among them.
    pub const fn takes(self, rights: Rights) -> bool {
        self.0 & rights.bit() != 0
    }
}

/// A memory in blocks of one size, of which each has its own rules on who
/// reaches it: see [`MemoryRequest::Partition`].
///
/// [`MemoryRequest::Partition`]: super::MemoryRequest::Partition
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Partition {
    /// The bytes of a block.
    pub size: u32,
    /// The rules of each block, from the start of the memory. What is after the
    /// last is open to all.
    pub blocks: Vec<Block>,
}

/// Which accesses a block of a [`Partition`] takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block {
    /// Reads and writes of data, by the core and by bus masters.
    pub data: Allowed,
    /// The core's fetches.
    pub code: Allowed,
}

impl Partition {
    /// Whether each block that the `bytes` bytes from `offset` on touch takes
    /// an access with `rights`, by the rule that `rule` picks.
    pub(crate) fn takes(
        &self,
        offset: usize,
        bytes: u32,
        rights: Rights,
        rule: impl Fn(&Block) -> Allowed,
    ) -> bool {
        // An access is of a word at most, so that it touches two blocks at
        // most.
        [offset, offset + bytes as usize - 1].iter().all(|offset| {
            let block = self.blocks.get(offset / self.size as usize);
            block.is_none_or(|block| rule(block).takes(rights))
        })
    }
}

//! A hash map that hashes the same in every run.

use std::collections;
use std::hash::{BuildHasherDefault, DefaultHasher};

/// The standard library's map with a hasher that has no random seed.
///
/// With a seed for each process, how many keys collide differs from run to run,
/// and so does the work of the same simulation: by 0.2% of the STM32C031's
/// toggle benchmark's instructions.
pub(crate) type HashMap<K, V> = collections::HashMap<K, V, BuildHasherDefault<DefaultHasher>>;

#[cfg(test)]
mod tests {
    use std::hash::BuildHasher;

    use super::HashMap;

    #[test]
    fn two_maps_hash_a_key_alike() {
        let [one, other] = [(); 2].map(|()| HashMap::<u32, ()>::default());
        assert_eq!(one.hasher().hash_one(7), other.hasher().hash_one(7));
    }
}

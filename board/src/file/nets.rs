//! The checks of a file's nets.

use std::collections::BTreeMap;

use super::{Error, File, On, invalid};

/// Refuse a net with only one connection, and supplies that form a loop.
pub fn check(file: &File) -> Result<(), Error> {
    check_connections(file)?;
    check_loops(file)
}

/// A pin on a net is a connection of it, and so is each end of a supply.
fn check_connections(file: &File) -> Result<(), Error> {
    let mut connections: BTreeMap<&str, Vec<String>> = BTreeMap::new();
    for (net, supply) in &file.supplies {
        connections.entry(net).or_default().push(format!("power.{net}"));
        connections.entry(&supply.reference).or_default().push(format!("power.{net}.reference"));
    }
    for (key, on) in file.wires() {
        if let On::Net(net) = on {
            connections.entry(net).or_default().push(key);
        }
    }
    match connections.iter().find(|(_, keys)| keys.len() == 1) {
        Some((net, keys)) => {
            invalid(&keys[0][..], format!("nothing else is on the net {net}. Is it misspelt?"))
        }
        None => Ok(()),
    }
}

/// Go through the supplies, and refuse the one whose nets those before it
/// connect already.
fn check_loops(file: &File) -> Result<(), Error> {
    // Each net with one that it is connected to by a supply, towards the one
    // that stands for all of them.
    let mut towards: BTreeMap<&str, &str> = BTreeMap::new();
    for (net, supply) in &file.supplies {
        let [one, other] = [&net[..], &supply.reference[..]].map(|mut net| {
            while let Some(next) = towards.get(net) {
                net = next;
            }
            net
        });
        if one == other {
            return invalid(format!("power.{net}"), "the supply is in a loop of supplies");
        }
        towards.insert(one, other);
    }
    Ok(())
}

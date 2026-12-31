//! A board file with the files that it names: the boards inside it, its parts
//! and their firmware.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use microsim_registry::registry::{self, Listing};

use super::join::Point;
use super::{Component, Error, File, Kind, On, Part, Source, invalid};
use crate::boards;

/// Reads the file at a path, for a board file that names it.
pub type Read<'a> = dyn Fn(&str) -> Result<Vec<u8>, String> + 'a;

/// A board, with the boards inside it.
pub struct Tree {
    /// The board's reference, such as `"UNO"`, or `"A.B"` for one inside
    /// another. Empty for the board that is loaded.
    pub scope: String,
    pub file: File,
    pub boards: BTreeMap<String, Tree>,
    pub parts: BTreeMap<String, Placement>,
}

/// A part, with the files that it names.
pub struct Placement {
    pub listing: &'static Listing,
    pub firmware: Option<Firmware>,
    pub contents: Option<Vec<u8>>,
    pub memories: BTreeMap<String, Vec<u8>>,
}

/// Firmware for a part: an ELF file or Intel HEX.
pub struct Firmware {
    pub file: Vec<u8>,
    /// The address at which the chip that runs it sees the part.
    pub address: Option<u32>,
}

/// `name` in the board `scope`, such as `"UNO.U1"`.
pub fn within(scope: &str, name: &str) -> String {
    if scope.is_empty() { name.to_owned() } else { format!("{scope}.{name}") }
}

/// `error` of the board `scope`, which its key says.
pub fn in_scope(scope: &str, error: Error) -> Error {
    match scope {
        "" => error,
        _ => Error { key: format!("{scope}: {}", error.key), message: error.message },
    }
}

/// What reading a tree of boards needs.
pub struct Reader<'a> {
    pub read: Option<&'a Read<'a>>,
}

/// Where a board is among the boards around it.
struct Place<'a> {
    scope: String,
    /// The folder of its file, which its paths start from.
    folder: PathBuf,
    /// The texts of the boards around it and its own.
    texts: Vec<&'a str>,
}

impl Reader<'_> {
    /// The board of `file`, which was read from `text`, with `firmware` for it.
    pub fn tree(&self, file: File, text: &str, firmware: Option<Vec<u8>>) -> Result<Tree, Error> {
        let place = Place { scope: String::new(), folder: PathBuf::new(), texts: vec![text] };
        self.board(file, &place, firmware)
    }

    fn board(
        &self,
        file: File,
        place: &Place<'_>,
        mut given: Option<Vec<u8>>,
    ) -> Result<Tree, Error> {
        let slot = file.firmware.clone();
        if given.is_some() && slot.is_none() {
            let error = invalid("firmware", "the board takes no firmware: nothing says where to");
            return error.map_err(|error| in_scope(&place.scope, error));
        }
        let (mut boards, mut parts) = (BTreeMap::new(), BTreeMap::new());
        for (reference, component) in &file.components {
            let slot = slot.as_ref().filter(|slot| slot.component == *reference);
            let given = slot.and_then(|_| given.take());
            let key = format!("component.{reference}");
            match &component.kind {
                Kind::Part(part) => {
                    let address = slot.and_then(|slot| slot.address);
                    let placement = self.part(&key, part, &place.folder, given, address);
                    let placement = placement.map_err(|error| in_scope(&place.scope, error))?;
                    parts.insert(reference.clone(), placement);
                }
                Kind::Board { source, firmware } => {
                    let own = || {
                        let path = firmware.as_ref()?;
                        Some(self.file(&format!("{key}.firmware"), &place.folder, path))
                    };
                    let firmware = given.map(Ok).or_else(own).transpose();
                    let firmware = firmware.map_err(|error| in_scope(&place.scope, error))?;
                    let board = self.inside(reference, source, place, firmware)?;
                    boards.insert(reference.clone(), board);
                }
                Kind::Resistor { .. }
                | Kind::Capacitor(_)
                | Kind::Crystal(_)
                | Kind::Resonator { .. }
                | Kind::Transistor(_) => {}
            }
        }
        Ok(Tree { scope: place.scope.clone(), file, boards, parts })
    }

    /// The board `reference` inside the one at `place`.
    fn inside(
        &self,
        reference: &str,
        source: &Source,
        place: &Place<'_>,
        firmware: Option<Vec<u8>>,
    ) -> Result<Tree, Error> {
        let key = format!("component.{reference}.board");
        let refused = |message: String| in_scope(&place.scope, Error { key: key.clone(), message });
        let (name, text) = match source {
            Source::Path(path) => {
                let text = self.file(&key, &place.folder, path);
                let text = text.map_err(|error| in_scope(&place.scope, error))?;
                let text = String::from_utf8(text);
                (path, text.map_err(|_| refused(format!("{path} is no text")))?)
            }
            Source::Name(name) => match boards::find(name) {
                Some(text) => (name, text.to_owned()),
                None => {
                    let names: Vec<_> = boards::ALL.iter().map(|&(name, _)| name).collect();
                    let names = names.join(", ");
                    return Err(refused(format!("Microsim has no board {name}. It has {names}")));
                }
            },
        };
        // A chain of boards without an end repeats one, as there are only so
        // many files.
        if place.texts.contains(&&text[..]) {
            return Err(refused(format!("the board {name} contains itself")));
        }
        let scope = within(&place.scope, reference);
        let file = File::parse(&text).map_err(|error| in_scope(&scope, error))?;
        // A board of Microsim's names no files, so any folder does.
        let folder = place.folder.join(name);
        let folder = folder.parent().map(Path::to_owned).unwrap_or_default();
        let texts = place.texts.iter().copied().chain([&text[..]]).collect();
        self.board(file, &Place { scope, folder, texts }, firmware)
    }

    /// The part of the component at `key`, with `given` in place of its own
    /// firmware.
    fn part(
        &self,
        key: &str,
        part: &Part,
        folder: &Path,
        given: Option<Vec<u8>>,
        address: Option<u32>,
    ) -> Result<Placement, Error> {
        let refused = |message| Error { key: format!("{key}.part"), message };
        let listing = registry::find(&part.name).map_err(|error| refused(error.to_string()))?;
        let read = |of: &str, path: &String| self.file(&format!("{key}.{of}"), folder, path);
        let own = || Some(read("firmware", part.firmware.as_ref()?));
        let firmware = given.map(Ok).or_else(own).transpose()?;
        let contents = part.contents.as_ref().map(|path| read("contents", path)).transpose()?;
        let mut memories = BTreeMap::new();
        for (memory, path) in &part.memories {
            memories.insert(memory.clone(), read(&format!("memory.{memory}"), path)?);
        }
        let firmware = firmware.map(|file| Firmware { file, address });
        Ok(Placement { listing, firmware, contents, memories })
    }

    /// The file at `path` in `folder`, which `key` names.
    fn file(&self, key: &str, folder: &Path, path: &str) -> Result<Vec<u8>, Error> {
        let path = folder.join(path);
        let path = path.to_str().expect("a path made of text");
        let Some(read) = self.read else {
            return invalid(key, format!("nothing reads {path}: give the loader its files"));
        };
        read(path).or_else(|why| invalid(key, format!("cannot read {path}: {why}")))
    }
}

impl Tree {
    /// This board and those inside it.
    pub fn all(&self) -> Vec<&Tree> {
        let mut all = vec![self];
        all.extend(self.boards.values().flat_map(Tree::all));
        all
    }

    /// The part `reference`, such as `"UNO.U1"`.
    pub fn part_mut(&mut self, reference: &str) -> Option<&mut Placement> {
        match reference.split_once('.') {
            None => self.parts.get_mut(reference),
            Some((board, inner)) => self.boards.get_mut(board)?.part_mut(inner),
        }
    }

    /// The points that a pin of this board is on, where `on` says it is.
    pub fn on(&self, on: &On) -> Result<Vec<Point>, String> {
        match on {
            On::Net(net) => Ok(vec![Point::net(&self.scope, net)]),
            On::Pin { component, pin } => self.pin(component, pin),
        }
    }

    /// The points that the pin `pin` of `component` is: one for each pin of
    /// the package that carries it, as a supply is on several.
    pub fn pin(&self, component: &str, pin: &str) -> Result<Vec<Point>, String> {
        let none = || format!("{component} has no pin {pin}");
        if let Some(Placement { listing, .. }) = self.parts.get(component) {
            let reference = within(&self.scope, component);
            let pins = package_pins(listing, pin).map_err(|why| format!("{component}: {why}"))?;
            return Ok(pins.into_iter().map(|pin| Point::pin(&reference, pin)).collect());
        }
        let Some(board) = self.boards.get(component) else {
            // The file has checked the pins of the kinds that have fixed ones.
            return Ok(vec![Point::pin(&within(&self.scope, component), pin)]);
        };
        match pin.split_once('.') {
            None if board.file.pins.contains_key(pin) => Ok(vec![Point::own(&board.scope, pin)]),
            None => Err(none()),
            Some((inner, _)) if !board.file.components.contains_key(inner) => {
                Err(format!("{component} has no component {inner}"))
            }
            Some((inner, pin)) => {
                let Component { kind, .. } = &board.file.components[inner];
                match kind.pins() {
                    Some(pins) if !pins.contains(&pin) => {
                        Err(format!("{component}.{inner} has no pin {pin}"))
                    }
                    _ => board.pin(inner, pin).map_err(|why| format!("{component}.{why}")),
                }
            }
        }
    }
}

/// The pins of the package of `listing` that `name` is: one by its number, or
/// each one that carries the pad or the supply of that name.
fn package_pins(listing: &'static Listing, name: &str) -> Result<Vec<&'static str>, String> {
    let package = listing.pinout;
    let all = || package.pins.iter().chain(&package.supplies);
    let numbers = all().map(|(number, _)| number).chain(&package.unconnected);
    let number = numbers.map(String::as_str).find(|&number| number == name);
    let carrying: Vec<_> = all()
        .filter(|(_, carries)| carries.iter().any(|other| other == name))
        .map(|(number, _)| &number[..])
        .collect();
    match (number, &carrying[..]) {
        (Some(number), []) => Ok(vec![number]),
        (Some(number), &[one]) if one == number => Ok(vec![number]),
        (Some(_), _) => {
            Err(format!("pin {name} of its package is not the one that carries {name}"))
        }
        (None, []) => {
            let names = all().flat_map(|(_, carries)| carries);
            let mut names: Vec<_> = names.map(String::as_str).collect();
            names.sort_unstable();
            names.dedup();
            Err(format!("the {} has no pin {name}. It has {}", listing.name(), names.join(", ")))
        }
        (None, _) => Ok(carrying),
    }
}

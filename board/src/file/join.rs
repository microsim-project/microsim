//! Which points of a board and of the boards inside it are connected.

use std::collections::BTreeMap;

use super::tree::{Tree, in_scope, within};
use super::{Error, invalid};

/// A point that can be connected to others.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Point {
    /// A net of a file, by its name through the boards around it, such as
    /// `"UNO.SCK"`.
    Net { depth: usize, name: String },
    /// A pin of a board, whose scope is empty for the one that is loaded.
    Own { depth: usize, name: String },
    /// A pin of a component.
    Pin { depth: usize, reference: String, pin: String },
}

/// How many boards the name `name` goes through.
fn depth(name: &str) -> usize {
    name.matches('.').count()
}

impl Point {
    pub fn net(scope: &str, name: &str) -> Point {
        let name = within(scope, name);
        Point::Net { depth: depth(&name), name }
    }

    pub fn own(scope: &str, pin: &str) -> Point {
        let name = within(scope, pin);
        Point::Own { depth: depth(&name), name }
    }

    pub fn pin(reference: &str, pin: &str) -> Point {
        let (reference, pin) = (reference.to_owned(), pin.to_owned());
        Point::Pin { depth: depth(&reference), reference, pin }
    }
}

/// The points, each with what it is connected to.
#[derive(Default)]
pub struct Joined {
    index: BTreeMap<Point, usize>,
    /// For each point, by its index, one that it is connected to, towards the
    /// one that stands for all of them, which has itself.
    towards: Vec<usize>,
}

impl Joined {
    /// What stands for everything that `point` is connected to.
    pub fn group(&mut self, point: &Point) -> usize {
        let new = self.towards.len();
        let at = *self.index.entry(point.clone()).or_insert(new);
        if at == new {
            self.towards.push(new);
        }
        self.root(at)
    }

    /// What stands for everything that `point` is connected to, if it is
    /// connected to anything.
    pub fn find(&self, point: &Point) -> Option<usize> {
        self.index.get(point).map(|&at| self.root(at))
    }

    fn root(&self, mut at: usize) -> usize {
        while self.towards[at] != at {
            at = self.towards[at];
        }
        at
    }

    fn connect(&mut self, points: &[Point]) {
        for pair in points.windows(2) {
            let (one, other) = (self.group(&pair[0]), self.group(&pair[1]));
            self.towards[one.max(other)] = one.min(other);
        }
    }

    /// The points in their order: the nets, the pins of boards and then those
    /// of components, with those of the outer boards before those of the inner
    /// ones.
    pub fn points(&self) -> impl Iterator<Item = (&Point, usize)> {
        self.index.iter().map(|(point, &at)| (point, self.root(at)))
    }

    /// Connect what the files of `tree` say is connected.
    pub fn of(tree: &Tree) -> Result<Joined, Error> {
        let mut joined = Joined::default();
        for board in tree.all() {
            joined.board(board).map_err(|error| in_scope(&board.scope, error))?;
        }
        for board in tree.all() {
            joined.check_pins(board).map_err(|error| in_scope(&board.scope, error))?;
        }
        Ok(joined)
    }

    fn board(&mut self, board: &Tree) -> Result<(), Error> {
        for (net, supply) in &board.file.supplies {
            self.group(&Point::net(&board.scope, net));
            self.group(&Point::net(&board.scope, &supply.reference));
        }
        for (pin, on) in &board.file.pins {
            let mut points = vec![Point::own(&board.scope, pin)];
            points.extend(board.on(on).or_else(|why| invalid(format!("pins.{pin}"), why))?);
            self.connect(&points);
        }
        for (reference, component) in &board.file.components {
            let mut given: BTreeMap<Point, &str> = BTreeMap::new();
            for (pin, on) in &component.pins {
                let refused =
                    |message| Error { key: format!("component.{reference}.pins.{pin}"), message };
                let mut points = board.pin(reference, pin).map_err(refused)?;
                for point in &points {
                    if let Some(other) = given.insert(point.clone(), pin) {
                        return Err(refused(format!("the pin is given as {other} already")));
                    }
                }
                points.extend(board.on(on).map_err(refused)?);
                self.connect(&points);
            }
        }
        Ok(())
    }

    /// Refuse a pin of the board with the name of a net that it is not on, as
    /// the name would stand for both.
    fn check_pins(&self, board: &Tree) -> Result<(), Error> {
        for pin in board.file.pins.keys() {
            let net = self.find(&Point::net(&board.scope, pin));
            if net.is_some() && net != self.find(&Point::own(&board.scope, pin)) {
                let why = format!("the board has a net {pin} that this pin is not on");
                return invalid(format!("pins.{pin}"), why);
            }
        }
        Ok(())
    }
}

//! Displays, whose picture a test reads through the part's handle.

use std::fmt;

pub mod nhd_480272ef;

/// A colour: red, green and blue.
pub type Rgb = [u8; 3];

/// A picture as a display shows it.
#[derive(Clone, PartialEq, Eq)]
pub struct Image {
    width: usize,
    /// Row by row, from the top left. `None` is a colour that nobody knows.
    pixels: Vec<Option<Rgb>>,
}

impl Image {
    fn new(width: usize, height: usize) -> Image {
        Image { width, pixels: vec![None; width * height] }
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.pixels.len() / self.width
    }

    /// The colour at column `x` and row `y`, from the top left, or `None` if
    /// nobody knows it.
    ///
    /// # Panics
    ///
    /// If the display has no such pixel.
    pub fn pixel(&self, x: usize, y: usize) -> Option<Rgb> {
        assert!(x < self.width, "a display of {} columns has no column {x}", self.width);
        self.pixels[y * self.width + x]
    }

    /// The rows from the top, each from the left.
    pub fn rows(&self) -> impl Iterator<Item = &[Option<Rgb>]> {
        self.pixels.chunks(self.width)
    }

    fn row_mut(&mut self, y: usize) -> &mut [Option<Rgb>] {
        &mut self.pixels[y * self.width..][..self.width]
    }
}

impl fmt::Debug for Image {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "a picture of {} by {} pixels", self.width(), self.height())
    }
}

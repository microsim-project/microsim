//! The arithmetic of the curves y² = x³ + ax + b over a prime field, which the
//! PKA calculates with.
//!
//! The points are in Jacobian coordinates, in which (X, Y, Z) is the point
//! (X / Z², Y / Z³), and the point at infinity has Z = 0.

use num_bigint::BigUint;

/// A prime field and the coefficient a of a curve over it.
#[derive(Clone, Debug)]
pub struct Curve {
    pub p: BigUint,
    /// a mod p.
    pub a: BigUint,
}

/// A point in Jacobian coordinates, each smaller than p.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Point {
    pub x: BigUint,
    pub y: BigUint,
    pub z: BigUint,
}

impl Point {
    pub fn affine(x: BigUint, y: BigUint) -> Point {
        Point { x, y, z: BigUint::from(1_u32) }
    }

    pub fn infinity() -> Point {
        let one = || BigUint::from(1_u32);
        Point { x: one(), y: one(), z: BigUint::ZERO }
    }

    pub fn is_infinity(&self) -> bool {
        self.z == BigUint::ZERO
    }
}

impl Curve {
    fn product(&self, a: &BigUint, b: &BigUint) -> BigUint {
        a * b % &self.p
    }

    fn square(&self, a: &BigUint) -> BigUint {
        self.product(a, a)
    }

    fn times(&self, factor: u32, a: &BigUint) -> BigUint {
        a * factor % &self.p
    }

    /// a - b, both smaller than p.
    fn difference(&self, a: &BigUint, b: &BigUint) -> BigUint {
        (a + &self.p - b) % &self.p
    }

    /// Whether the point (x, y) is on the curve with the coefficient `b`.
    pub fn is_on(&self, b: &BigUint, x: &BigUint, y: &BigUint) -> bool {
        let right = self.square(x) * x + &self.a * x + b;
        self.square(y) == right % &self.p
    }

    fn doubled(&self, point: &Point) -> Point {
        let Point { x, y, z } = point;
        if point.is_infinity() {
            return Point::infinity();
        }
        let yy = self.square(y);
        let s = self.times(4, &self.product(x, &yy));
        let zz = self.square(z);
        let m = (self.times(3, &self.square(x)) + &self.a * self.square(&zz)) % &self.p;
        let x3 = self.difference(&self.square(&m), &self.times(2, &s));
        let eight = self.times(8, &self.square(&yy));
        let y3 = self.difference(&self.product(&m, &self.difference(&s, &x3)), &eight);
        Point { x: x3, y: y3, z: self.times(2, &self.product(y, z)) }
    }

    pub fn sum(&self, p: &Point, q: &Point) -> Point {
        if p.is_infinity() {
            return q.clone();
        }
        if q.is_infinity() {
            return p.clone();
        }
        let (pzz, qzz) = (self.square(&p.z), self.square(&q.z));
        let (u1, u2) = (self.product(&p.x, &qzz), self.product(&q.x, &pzz));
        let s1 = self.product(&p.y, &self.product(&qzz, &q.z));
        let s2 = self.product(&q.y, &self.product(&pzz, &p.z));
        if u1 == u2 {
            return if s1 == s2 { self.doubled(p) } else { Point::infinity() };
        }
        let (h, r) = (self.difference(&u2, &u1), self.difference(&s2, &s1));
        let hh = self.square(&h);
        let hhh = self.product(&hh, &h);
        let v = self.product(&u1, &hh);
        let x = self.difference(&self.square(&r), &((&hhh + &v + &v) % &self.p));
        let y = self.product(&r, &self.difference(&v, &x));
        let y = self.difference(&y, &self.product(&s1, &hhh));
        Point { x, y, z: self.product(&h, &self.product(&p.z, &q.z)) }
    }

    /// `factor` times `point`.
    pub fn multiple(&self, factor: &BigUint, point: &Point) -> Point {
        (0..factor.bits()).rev().fold(Point::infinity(), |sum, bit| {
            let doubled = self.doubled(&sum);
            if factor.bit(bit) { self.sum(&doubled, point) } else { doubled }
        })
    }

    /// The affine coordinates of a point that is not at infinity, or None if
    /// its Z has no inverse, as p is not a prime.
    pub fn to_affine(&self, point: &Point) -> Option<[BigUint; 2]> {
        let inverse = point.z.modinv(&self.p)?;
        let square = self.square(&inverse);
        let y = self.product(&point.y, &self.product(&square, &inverse));
        Some([self.product(&point.x, &square), y])
    }
}

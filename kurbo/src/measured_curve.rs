// Copyright 2026 the Kurbo Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Curves parametrized by arc length.

#![expect(
    clippy::neg_cmp_op_on_partial_ord,
    reason = "We use this ordering for its NaN semantics."
)]

use alloc::vec;
use alloc::vec::Vec;

use crate::common::GAUSS_LEGENDRE_COEFFS_8_HALF;
use crate::{
    Affine, Circle, CubicBez, Line, ParamCurve, ParamCurveDeriv, PathEl, PathSeg, Point, QuadBez,
    Vec2,
};

#[cfg(not(feature = "std"))]
use crate::common::FloatFuncs;

/// The minimum depth to which we bisect a cubic's parameter range to build [`CubicSpan::knots`].
///
/// Every cubic gets at least `2^TABLE_MIN_DEPTH` intervals. This trades off build time against
/// query speed.
const TABLE_MIN_DEPTH: usize = 3;

/// The maximum depth to which we bisect a cubic's parameter range to build [`CubicSpan::knots`].
const TABLE_MAX_DEPTH: usize = 27;

/// The tightest arc length tolerance of a cubic, relative to the length of the cubic's control
/// polygon.
///
/// If a user requests a tighter tolerance, we replace it by this. Higher accuracy starts to get
/// into f64 rounding errors.
const ARCLEN_FLOOR: f64 = 1e-12;

/// A curve parametrized by arc length.
///
/// [`Self::frame`] gives the point on the curve at a distance `s` along it (the arc length), and
/// the direction of the curve at that point.
///
/// In the following, `G(s)` is the point at an arc length `s`, `T(s)` is the unit tangent at that
/// point, and `N(s)` the unit normal (`T(s)` rotated by a quarter turn from the x-axis towards
/// positive y).
///
/// - [`CurveFrame::to_affine`] is the rigid transform that takes the origin to `G(s)` and the
///   x-axis to the tangent at that point. I.e., it moves a shape at the origin onto the curve.
/// - [`CurveFrame::offset`] maps `(s, d) => G(s) + d N(s)`, which bends a shape along the curve.
///   Lengths along the curve are preserved (i..e, where `d = 0`), and are otherwise stretched or
///   compressed away from it.
///
/// Creating this is expensive, but it is then cheap to query. If you intend to perform only a few
/// queries, consider using [`ParamCurveArclen`](crate::ParamCurveArclen), though note that trait is
/// defined only for individual parametric curves.
///
/// # Before the start and beyond the end
///
/// This assumes an open curve continues straight along its tangent before its start and beyond its
/// end. Closed curves are traversed again.
///
/// # Corners
///
/// Where two segments of a curve meet at an angle, the tangent is that of the second segment.
/// Tangents are not continuous at such corners.
///
/// # Examples
///
/// ```
/// # use kurbo::{MeasuredCurve, BezPath, Point, Rect, Shape, Vec2};
/// #
/// let mut path = BezPath::new();
/// path.move_to((0.0, 0.0));
/// path.curve_to((30.0, -20.0), (60.0, 20.0), (100.0, 0.0));
/// path.line_to((150.0, 0.0));
/// let curve = MeasuredCurve::from_path(&path, 0.01).next().unwrap();
///
/// // 25 units before the end of the path, which is on the line.
/// let frame = curve.frame(curve.length() - 25.0);
/// assert!(frame.point.distance(Point::new(125.0, 0.0)) < 1e-9);
/// assert_eq!(frame.tangent, Vec2::new(1.0, 0.0));
///
/// // A shape at the origin moved onto the path.
/// let marker = Rect::new(-2.0, -2.0, 2.0, 2.0).to_path(0.1);
/// let placed_marker = frame.to_affine() * &marker;
/// ```
#[derive(Clone, Debug)]
pub struct MeasuredCurve {
    /// The spans in order.
    spans: Vec<Span>,
    /// The arc length knots of all cubic spans. See [`CubicSpan::knots`].
    knots: Vec<ArclenKnot>,
    /// The total arc length of the curve.
    length: f64,
    closed: bool,
}

impl MeasuredCurve {
    /// Create a curve for each subpath of `path`, in the order of the path.
    ///
    /// `tolerance` is the accuracy of the arc length: the point returned for an arc length is
    /// within `tolerance` of the point of the subpath at that arc length, and its
    /// [`MeasuredCurve::length`] is within `tolerance` of the length of the subpath.
    ///
    /// Zero-length or non-finite segments are skipped, and zero-length subpaths are also skipped.
    pub fn from_path(
        path: impl IntoIterator<Item = PathEl>,
        tolerance: f64,
    ) -> impl Iterator<Item = Self> {
        let mut elements = path.into_iter().fuse().peekable();
        // A tuple of the current subpath's start and the current point.
        let mut current: Option<(Point, Point)> = None;
        core::iter::from_fn(move || {
            while elements.peek().is_some() {
                let mut segments = Vec::new();
                let mut closed = false;
                for el in &mut elements {
                    let Some((start, last)) = current else {
                        current = el.end_point().map(|p| (p, p));
                        continue;
                    };
                    let (seg, end) = match el {
                        PathEl::MoveTo(p) => {
                            current = Some((p, p));
                            if segments.is_empty() {
                                continue;
                            }
                            break;
                        }
                        PathEl::LineTo(p) => (Line::new(last, p).into(), p),
                        PathEl::QuadTo(p1, p) => (QuadBez::new(last, p1, p).into(), p),
                        PathEl::CurveTo(p1, p2, p) => (CubicBez::new(last, p1, p2, p).into(), p),
                        PathEl::ClosePath => (Line::new(last, start).into(), start),
                    };
                    segments.push(seg);
                    current = Some((start, end));
                    if el == PathEl::ClosePath {
                        closed = true;
                        break;
                    }
                }
                // Skip subpaths without length.
                let curve = Self::from_segments(&segments, closed, tolerance);
                if curve.is_some() {
                    return curve;
                }
            }
            None
        })
    }

    /// The curve of the subpath with the given segments. `None` if the subpath has no length.
    fn from_segments(segments: &[PathSeg], closed: bool, tolerance: f64) -> Option<Self> {
        let curves = segments
            .iter()
            // The arc length of a line is exact, so it doesn't take any of our tolerance budget.
            .filter(|seg| !matches!(seg, PathSeg::Line(_)))
            .count();
        let accuracy = tolerance / curves.max(1) as f64;
        let mut spans = Vec::with_capacity(segments.len());
        let mut knots = Vec::with_capacity(((1 << TABLE_MIN_DEPTH) + 1) * curves);
        let mut length = 0.0;
        for seg in segments {
            let (kind, len) = match *seg {
                PathSeg::Line(line) => SpanKind::line(line.p0, line.p1),
                PathSeg::Quad(quad) => SpanKind::cubic(quad.raise(), accuracy, &mut knots),
                PathSeg::Cubic(cubic) => SpanKind::cubic(cubic, accuracy, &mut knots),
            };
            if len > 0.0 && len.is_finite() {
                spans.push(Span {
                    kind,
                    start: length,
                    len,
                });
                length += len;
            }
        }
        (!spans.is_empty() && length.is_finite()).then_some(Self {
            spans,
            knots,
            length,
            closed,
        })
    }

    /// Create a curve for `circle`, starting at the point at `start_angle` and traveling in the
    /// direction of increasing angle.
    ///
    /// Angles are measured in radians from the positive x-axis toward the positive y-axis. The
    /// normal points to the center, so that `curve.frame(s).offset(y)` maps points with negative
    /// `y` to the outside of the circle.
    ///
    /// Use [`Self::reversed`] for the reverse direction.
    pub fn from_circle(circle: Circle, start_angle: f64) -> Self {
        let radius = circle.radius.abs();
        let length = core::f64::consts::TAU * radius;
        let kind = SpanKind::Arc {
            center: circle.center,
            radius,
            start_angle,
            direction: 1.0,
        };
        Self {
            spans: vec![Span {
                kind,
                start: 0.0,
                len: length,
            }],
            knots: Vec::new(),
            length,
            closed: true,
        }
    }

    /// Travel the curve in the other direction.
    ///
    /// The point at arc length `s` of the result is the point at `self.length() - s` of `self`, and
    /// the normal points to the other side.
    #[must_use]
    pub fn reversed(&self) -> Self {
        let mut spans = self.spans.clone();
        spans.reverse();
        let mut knots = Vec::with_capacity(self.knots.len());
        let mut start = 0.0;
        for span in &mut spans {
            span.start = start;
            start += span.len;
            match &mut span.kind {
                SpanKind::Line { p0, p1, tangent } => {
                    core::mem::swap(p0, p1);
                    *tangent = -*tangent;
                }
                SpanKind::Arc { direction, .. } => *direction = -*direction,
                SpanKind::Cubic(cubic) => {
                    let c = cubic.c;
                    cubic.c = CubicBez::new(c.p3, c.p2, c.p1, c.p0);
                    cubic.q = cubic.c.deriv();
                    let table = &self.knots[cubic.knots.clone()];
                    cubic.knots.start = knots.len();
                    knots.extend(table.iter().rev().map(|knot| ArclenKnot {
                        u: 1.0 - knot.u,
                        s: span.len - knot.s,
                        ..*knot
                    }));
                    cubic.knots.end = knots.len();
                }
            }
        }
        Self {
            spans,
            knots,
            length: self.length,
            closed: self.closed,
        }
    }

    /// The arc length of the curve.
    #[inline]
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Whether the curve is closed.
    #[inline]
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// The point on the curve at arc length `s`, and the unit tangent at that point.
    ///
    /// See the docs on [Self] about arc lengths outside of the subpath and tangents at a corner.
    pub fn frame(&self, s: f64) -> CurveFrame {
        if self.closed {
            let s = s.rem_euclid(self.length);
            // Written so that NaN yields the start.
            self.frame_within(if s < self.length { s } else { 0.0 })
        } else if !(s >= 0.0) {
            let mut frame = self.spans[0].frame(0.0, &self.knots);
            frame.point += s * frame.tangent;
            frame
        } else if s >= self.length {
            let last = &self.spans[self.spans.len() - 1];
            let mut frame = last.frame(last.len, &self.knots);
            frame.point += (s - self.length) * frame.tangent;
            frame
        } else {
            self.frame_within(s)
        }
    }

    /// The point and the unit tangent at arc length `s`.
    ///
    /// `s` must be between 0 and [`Self::length`], inclusive.
    fn frame_within(&self, s: f64) -> CurveFrame {
        let after = self.spans.partition_point(|span| span.start <= s);
        let span = &self.spans[after.saturating_sub(1)];
        span.frame(s - span.start, &self.knots)
    }
}

/// A point on a curve and the direction of the curve at that point.
///
/// Note, this type is very similar to [`CurveFitSample`][crate::CurveFitSample], but `CurveFrame`
/// has slightly more guarantees. In particular, the tangent here must be unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveFrame {
    /// The point on the curve.
    pub point: Point,
    /// The unit tangent of the curve at the point in the direction of increasing arc length.
    pub tangent: Vec2,
}

impl CurveFrame {
    /// The unit normal of the curve at the point.
    ///
    /// This is the tangent rotated by a quarter turn from the x-axis towards positive y.
    #[inline]
    pub fn normal(self) -> Vec2 {
        self.tangent.turn_90()
    }

    /// The rigid transform that takes the origin to the point and the x-axis to the tangent.
    ///
    /// This moves a shape with its own origin onto the curve without distorting it.
    #[inline]
    pub fn to_affine(self) -> Affine {
        let normal = self.normal();
        Affine::new([
            self.tangent.x,
            self.tangent.y,
            normal.x,
            normal.y,
            self.point.x,
            self.point.y,
        ])
    }

    /// The point at signed distance `d` from the curve along the normal.
    #[inline]
    pub fn offset(self, d: f64) -> Point {
        self.point + d * self.normal()
    }
}

/// One span of a curve.
#[derive(Clone, Debug)]
struct Span {
    kind: SpanKind,
    /// The arc length of the curve at the start of the span.
    start: f64,
    /// The arc length of the span.
    len: f64,
}

#[derive(Clone, Debug)]
enum SpanKind {
    /// The line from `p0` to `p1`.
    Line {
        p0: Point,
        p1: Point,
        /// The unit vector from `p0` to `p1`.
        tangent: Vec2,
    },
    /// A whole circle.
    Arc {
        center: Point,
        /// The radius (positive).
        radius: f64,
        /// The angle of the point at which the span starts.
        start_angle: f64,
        /// The direction of travel: 1 for increasing angles, -1 for decreasing.
        direction: f64,
    },
    Cubic(CubicSpan),
}

/// A knot of the arc length table [`CubicSpan::knots`].
#[derive(Clone, Copy, Debug)]
struct ArclenKnot {
    /// The parameter of the cubic.
    u: f64,
    /// The arc length from `u = 0`.
    s: f64,
    /// The speed at `u`, which is the derivative of the arc length by the parameter.
    ///
    /// Equivalently, it's the magnitude of the derivative of the cubic.
    speed: f64,
}

/// One cubic Bézier segment of a path, with a table of [`ArclenKnot`]s.
///
/// Within the interval between two consecutive knots, the arc length from the first knot to some
/// parameter is measured by [`gauss_arclen`]. Each knot stores the arc length calculated that way
/// up to the knot itself, i.e., the arc length of the knot before it, plus that quadrature over the
/// whole interval.
///
/// The table is refined until the estimated error of the span's arc length is within the accuracy
/// asked for.
///
/// The parameter at an arc length is found by solving for it with the same quadrature. Because
/// knots store the value of that quadrature, the parameter then doesn't jump at a knot.
#[derive(Clone, Debug)]
struct CubicSpan {
    c: CubicBez,
    /// The first derivative of `c`.
    q: QuadBez,
    /// The knots of the arc length table, indexing into [`MeasuredCurve::knots`].
    knots: core::ops::Range<usize>,
}

impl CubicSpan {
    /// The span of `c` and its arc length, which is within `accuracy`.
    fn new(c: CubicBez, accuracy: f64, knots: &mut Vec<ArclenKnot>) -> (Self, f64) {
        let q = c.deriv();
        let scale = (c.p1 - c.p0).hypot() + (c.p2 - c.p1).hypot() + (c.p3 - c.p2).hypot();
        let floor = ARCLEN_FLOOR * scale;
        // Written so that an accuracy that is not a positive number yields `floor`.
        let eps = if accuracy > floor { accuracy } else { floor };
        let first = knots.len();
        knots.push(ArclenKnot {
            u: 0.0,
            s: 0.0,
            speed: q.p0.to_vec2().hypot(),
        });
        push_knots(&q, 0.0, 1.0, eps, 0, knots);
        let len = knots[knots.len() - 1].s;
        let knots = first..knots.len();
        (Self { c, q, knots }, len)
    }

    /// The parameter of the cubic at arc length `s`.
    ///
    /// `s` must be strictly between `0` and the arc length of the span.
    fn inv_arclen(&self, s: f64, table: &[ArclenKnot]) -> f64 {
        let knots = &table[self.knots.clone()];
        // The first knot beyond `s`, i.e., the interval that contains it.
        let i = knots
            .partition_point(|knot| knot.s <= s)
            .clamp(1, knots.len() - 1);
        let (a, b) = (knots[i - 1], knots[i]);
        let ds = b.s - a.s;
        let du = b.u - a.u;
        if !(ds > 0.0) {
            return a.u;
        }
        let tau = (s - a.s) / ds;
        // The initial guess is the cubic Hermite interpolant of the parameter as a function of the
        // arc length, whose derivative is the reciprocal of the speed.
        let linear = a.u + tau * du;
        let (m0, m1) = (ds / a.speed, ds / b.speed);
        let tau2 = tau * tau;
        let tau3 = tau2 * tau;
        let guess = a.u
            + (tau3 - 2.0 * tau2 + tau) * m0
            + (3.0 * tau2 - 2.0 * tau3) * du
            + (tau3 - tau2) * m1;
        // Written so that a guess that is not finite is replaced.
        let mut t = if guess >= a.u && guess <= b.u {
            guess
        } else {
            linear
        };
        // The largest number of iterations. We only get close to this near a point where the
        // derivative of the cubic vanishes and we fall back to bisection.
        const INVERSION_MAX_ITER: usize = 32;
        // Step size as a fraction of the interval of the table, after which we take the iteration
        // to have converged.
        const INVERSION_STEP_TOLERANCE: f64 = 1e-7;
        // Newton's method on the arc length from the knot. If the speed vanishes we fall back to
        // bisection.
        let (mut lo, mut hi) = (a.u, b.u);
        for _ in 0..INVERSION_MAX_ITER {
            let g = a.s + gauss_arclen(&self.q, a.u, t).0 - s;
            if g == 0.0 {
                break;
            }
            if g > 0.0 {
                hi = t;
            } else {
                lo = t;
            }
            let mut next = t - g / self.q.eval(t).to_vec2().hypot();
            // Written so that NaN also results in bisection.
            if !(next >= lo && next <= hi) {
                next = 0.5 * (lo + hi);
            }
            let step = next - t;
            t = next;
            if step.abs() <= INVERSION_STEP_TOLERANCE * du {
                break;
            }
        }
        t
    }

    /// The point and the unit tangent at arc length `s`.
    ///
    /// `len` must be the span's total arc length. (Having this as parameter saves indexing into
    /// `self.knots`.)
    fn frame(&self, s: f64, len: f64, table: &[ArclenKnot]) -> CurveFrame {
        // Written so that NaN yields the start.
        let u = if !(s > 0.0) {
            0.0
        } else if !(s < len) {
            1.0
        } else {
            self.inv_arclen(s, table)
        };
        // The size of a derivative of a cubic as a fraction of its arc length, below which we take
        // that derivative to vanish. This is a problem for the speed because we use its reciprocal,
        // which becomes ill-behaved.
        const VANISHING_DERIV: f64 = 1e-12;
        let vanishing = VANISHING_DERIV * len;
        // Written so that NaN or a size that is not finite yields `None`.
        let unit = |v: Vec2| {
            let size = v.hypot();
            (size > vanishing && size.is_finite()).then(|| v / size)
        };
        let tangent = unit(self.q.eval(u).to_vec2()).unwrap_or_else(|| {
            // The derivative vanishes here (zero length handle or a cusp).
            //
            // At a parameter offset `h` from this point, the derivative is roughly
            // `h * second + h^2 / 2 * third`. I.e., the tangent is along `second` after this point,
            // and against it before this point, or along `third` on both sides if `second` also
            // vanishes.
            //
            // We take the tangent to be the direction in which the curve leaves the point, except
            // at the end of the span because nothing follows there, where we take the direction how
            // the curve arrives at the point.
            let dd = self.q.deriv();
            let second = dd.eval(u).to_vec2();
            let third = dd.p1 - dd.p0;
            unit(if u < 1.0 { second } else { -second })
                .or_else(|| unit(third))
                .unwrap_or(Vec2::new(1.0, 0.0))
        });
        CurveFrame {
            point: self.c.eval(u),
            tangent,
        }
    }
}

/// The derivative `q` over the parameter range from `t0` to `t1`, as the coefficients
/// `[d0, d1, d2]` of the polynomial `d0 + d1 x + d2 x^2`, with `x` from -1 to 1.
fn deriv_coeffs(q: &QuadBez, t0: f64, t1: f64) -> [Vec2; 3] {
    let mid = 0.5 * (t0 + t1);
    let half = 0.5 * (t1 - t0);
    [
        q.eval(mid).to_vec2(),
        half * q.deriv().eval(mid).to_vec2(),
        (half * half) * ((q.p0 - q.p1) + (q.p2 - q.p1)),
    ]
}

/// The arc length of the curve with the derivative `q` over the parameter range from `t0` to `t1`,
/// and the estimated error.
///
/// Uses Gauss-Legendre quadrature.
///
/// The estimated error is similar as in `CubicBez::arclen`, written in terms of the derivative
/// about the middle of the range (which the quadrature evaluates anyway).
///
/// Inlined so that if the estimate is not needed, the compiler can remove it.
#[inline(always)]
fn gauss_arclen(q: &QuadBez, t0: f64, t1: f64) -> (f64, f64) {
    let [d0, d1, d2] = deriv_coeffs(q, t0, t1);
    let (mut sum, mut est) = (0.0, 0.0);
    for &(w, x) in GAUSS_LEGENDRE_COEFFS_8_HALF {
        let even = d0 + (x * x) * d2;
        let odd = x * d1;
        let (plus, minus) = ((even + odd).hypot2(), (even - odd).hypot2());
        sum += w * (plus.sqrt() + minus.sqrt());
        // The derivative of the above by `x`.
        let (dd_plus, dd_minus) = (d1 + (2.0 * x) * d2, d1 - (2.0 * x) * d2);
        est += w * (dd_plus.hypot2() / plus + dd_minus.hypot2() / minus);
    }
    let half = 0.5 * (t1 - t0);
    // The length of the control polygon of the range, minus that of its chord.
    let lp_lc = (2.0 / 3.0 * half)
        * ((d0 - d1 + d2).hypot() + (d0 - d2).hypot() + (d0 + d1 + d2).hypot()
            - (3.0 * d0 + d2).hypot());
    (sum * half, (est.powi(3) * 2.5e-6).min(3e-2) * lp_lc)
}

/// Appends arc length table knots of the cubic with derivative `q` to `knots`, for the parameter
/// range from `a` to `b`. This bisects until [`gauss_arclen`] is within `eps` over the range.
///
/// See also [`CubicSpan`].
fn push_knots(q: &QuadBez, a: f64, b: f64, eps: f64, depth: usize, knots: &mut Vec<ArclenKnot>) {
    let (len, error) = gauss_arclen(q, a, b);
    // Written so that degenerate cases also end the recursion (NaN, or an error of zero at an `eps`
    // of zero).
    if depth >= TABLE_MIN_DEPTH && (depth >= TABLE_MAX_DEPTH || !(error > eps)) {
        let start = knots[knots.len() - 1].s;
        knots.push(ArclenKnot {
            u: b,
            s: start + len,
            speed: q.eval(b).to_vec2().hypot(),
        });
    } else {
        let mid = 0.5 * (a + b);
        push_knots(q, a, mid, 0.5 * eps, depth + 1, knots);
        push_knots(q, mid, b, 0.5 * eps, depth + 1, knots);
    }
}

/// Whether `c` is a line. `true` for cubics with co-linear control points unless there's an
/// interior cusp.
fn is_straight(c: &CubicBez) -> bool {
    // We consider the cubic to be a line if the largest distance of its inner control points to the
    // chord, as a fraction of the length of the chord, is less than or equal to this.
    const STRAIGHT_EPSILON: f64 = 1e-12;
    let chord = c.p3 - c.p0;
    let limit = STRAIGHT_EPSILON * chord.hypot2();
    let (d01, d12, d23) = (c.p1 - c.p0, c.p2 - c.p1, c.p3 - c.p2);
    // How far each side of the control polygon advances along the chord (times the chord's length).
    let (along01, along12, along23) = (d01.dot(chord), d12.dot(chord), d23.dot(chord));
    limit > 0.0
        && d01.cross(chord).abs() <= limit
        && d23.cross(chord).abs() <= limit
        && along01 >= 0.0
        && along23 >= 0.0
        // The middle side may point backwards, as long as there isn't a cusp in the cubic itself.
        // The velocity of the cubic is a blend of the three sides, so the middle one pointing
        // backwards doesn't necessarily mean the cubic has a cusp.
        && (along12 >= 0.0 || along12 * along12 <= along01 * along23)
}

impl SpanKind {
    /// The line from `p0` to `p1` and its length.
    fn line(p0: Point, p1: Point) -> (Self, f64) {
        let d = p1 - p0;
        let len = d.hypot();
        let tangent = d / len;
        (Self::Line { p0, p1, tangent }, len)
    }

    /// The span of `c`, with arc length within `accuracy`, and its length.
    fn cubic(c: CubicBez, accuracy: f64, knots: &mut Vec<ArclenKnot>) -> (Self, f64) {
        if is_straight(&c) {
            Self::line(c.p0, c.p3)
        } else {
            let (cubic, len) = CubicSpan::new(c, accuracy, knots);
            (Self::Cubic(cubic), len)
        }
    }
}

impl Span {
    /// The point and the unit tangent at arc length `s` from the start of the span.
    ///
    /// `s` should be between `0` and the arc length of the span. `s` may be outside that range by a
    /// rounding error, but the result becomes increasingly inaccurate.
    fn frame(&self, s: f64, table: &[ArclenKnot]) -> CurveFrame {
        match self.kind {
            SpanKind::Line { p0, tangent, .. } => CurveFrame {
                point: p0 + s * tangent,
                tangent,
            },
            SpanKind::Arc {
                center,
                radius,
                start_angle,
                direction,
            } => {
                // A circle without a radius is just a point.
                let turned = if radius > 0.0 {
                    direction * s / radius
                } else {
                    0.0
                };
                let (sin, cos) = (start_angle + turned).sin_cos();
                CurveFrame {
                    point: center + radius * Vec2::new(cos, sin),
                    tangent: direction * Vec2::new(-sin, cos),
                }
            }
            SpanKind::Cubic(ref cubic) => cubic.frame(s, self.len, table),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BezPath, ParamCurveArclen, Rect, Shape};

    fn assert_near(a: Point, b: Point, epsilon: f64) {
        assert!((a - b).hypot() <= epsilon, "{a:?} != {b:?}");
    }

    fn assert_frame_near(a: CurveFrame, b: CurveFrame, epsilon: f64) {
        assert_near(a.point, b.point, epsilon);
        assert!((a.tangent - b.tangent).hypot() <= epsilon, "{a:?} != {b:?}");
    }

    fn frame(point: (f64, f64), tangent: (f64, f64)) -> CurveFrame {
        CurveFrame {
            point: point.into(),
            tangent: tangent.into(),
        }
    }

    /// An open path of a cubic, a line, a quadratic and a cubic, with corners (i.e. non-continuous
    /// tangents).
    fn mixed_path() -> BezPath {
        let mut path = BezPath::new();
        path.move_to((0.0, 0.0));
        path.curve_to((30.0, -40.0), (70.0, 50.0), (100.0, 0.0));
        path.line_to((140.0, 30.0));
        path.quad_to((180.0, 60.0), (200.0, -10.0));
        path.curve_to((210.0, -60.0), (120.0, -80.0), (150.0, -120.0));
        path
    }

    fn curve_of(path: &BezPath, tolerance: f64) -> MeasuredCurve {
        let mut curves = MeasuredCurve::from_path(path, tolerance);
        let curve = curves.next().expect("the path has a subpath with length");
        assert!(curves.next().is_none());
        curve
    }

    /// The point and the unit tangent of `path` at arc length `s`, by the arc length methods of its
    /// segments.
    fn reference(path: &BezPath, s: f64) -> (Point, Vec2) {
        let mut start = 0.0;
        let mut last = None;
        for seg in path.segments() {
            let len = seg.arclen(1e-13);
            last = Some(seg);
            if s <= start + len {
                break;
            }
            start += len;
        }
        let seg = last.unwrap();
        let t = seg.inv_arclen((s - start).max(0.0), 1e-13);
        let d = match seg {
            PathSeg::Line(line) => line.p1 - line.p0,
            PathSeg::Quad(quad) => quad.deriv().eval(t).to_vec2(),
            PathSeg::Cubic(cubic) => cubic.deriv().eval(t).to_vec2(),
        };
        (seg.eval(t), d.normalize())
    }

    #[test]
    fn one_curve_for_each_subpath_with_length() {
        let mut path = BezPath::new();
        // A point, and a subpath whose segments have no length.
        path.move_to((5.0, 5.0));
        path.move_to((1.0, 2.0));
        path.line_to((1.0, 2.0));
        path.curve_to((1.0, 2.0), (1.0, 2.0), (1.0, 2.0));
        path.close_path();
        // An open subpath.
        path.move_to((0.0, 0.0));
        path.line_to((30.0, 40.0));
        path.line_to((30.0, 40.0));
        // A closed one, whose closing line has length.
        path.move_to((10.0, 0.0));
        path.line_to((20.0, 0.0));
        path.line_to((20.0, 10.0));
        path.close_path();
        // One that begins where the last one did.
        path.line_to((10.0, -7.0));
        // A point at the end.
        path.move_to((3.0, 3.0));

        let curves: Vec<MeasuredCurve> = MeasuredCurve::from_path(&path, 1e-9).collect();
        assert_eq!(curves.len(), 3);
        assert_eq!(curves[0].length(), 50.0);
        assert!(!curves[0].is_closed());
        assert!((curves[1].length() - (20.0 + 200.0_f64.sqrt())).abs() < 1e-12);
        assert!(curves[1].is_closed());
        assert_eq!(curves[2].length(), 7.0);
        assert!(!curves[2].is_closed());
        assert_near(curves[2].frame(7.0).point, Point::new(10.0, -7.0), 1e-12);

        assert_eq!(MeasuredCurve::from_path(BezPath::new(), 0.1).count(), 0);
        assert_eq!(
            MeasuredCurve::from_path([PathEl::ClosePath], 0.1).count(),
            0
        );
        // A path that does not begin with a `MoveTo` begins at the end of its first element.
        let els = [
            PathEl::LineTo((1.0, 1.0).into()),
            PathEl::LineTo((4.0, 5.0).into()),
        ];
        let curves: Vec<MeasuredCurve> = MeasuredCurve::from_path(els, 0.1).collect();
        assert_eq!(curves.len(), 1);
        assert_eq!(curves[0].length(), 5.0);

        // Segments that are not finite are left out.
        let mut path = BezPath::new();
        path.move_to((0.0, 0.0));
        path.line_to((10.0, 0.0));
        path.curve_to((20.0, f64::NAN), (30.0, 0.0), (40.0, 0.0));
        path.line_to((f64::INFINITY, 0.0));
        path.quad_to((50.0, f64::INFINITY), (60.0, 0.0));
        path.line_to((60.0, 5.0));
        assert_eq!(curve_of(&path, 0.1).length(), 15.0);
        let mut nan = BezPath::new();
        nan.move_to((0.0, 0.0));
        nan.line_to((f64::NAN, 0.0));
        assert_eq!(MeasuredCurve::from_path(&nan, 0.1).count(), 0);
    }

    #[test]
    fn curve_is_parametrized_by_arc_length() {
        let mut wiggle = BezPath::new();
        wiggle.move_to((0.0, 0.0));
        wiggle.curve_to((300.0, 200.0), (-200.0, 200.0), (100.0, 0.0));
        // A cubic with a cusp, and one with a sharp turn.
        wiggle.curve_to((300.0, -200.0), (100.0, -200.0), (300.0, 0.0));
        wiggle.curve_to((499.0, 200.0), (301.0, 200.0), (500.0, 0.0));
        wiggle.quad_to((600.0, -300.0), (610.0, 0.0));
        for path in [mixed_path(), wiggle] {
            let expected: f64 = path.segments().map(|seg| seg.arclen(1e-13)).sum();
            for tolerance in [10.0, 0.1, 1e-3, 1e-6, 1e-9] {
                let curve = curve_of(&path, tolerance);
                let error = (curve.length() - expected).abs();
                assert!(error <= tolerance, "{error} > {tolerance}");
                for i in 0..=100 {
                    let s = i as f64 / 100.0 * expected;
                    let (point, _) = reference(&path, s);
                    assert_near(curve.frame(s).point, point, tolerance);
                }
            }
        }

        // The tangent is the direction of the path.
        let path = mixed_path();
        let curve = curve_of(&path, 1e-9);
        for i in 0..=400 {
            // Offset from the corners, where the tangent is that of one side.
            let s = (i as f64 + 0.37) / 401.0 * curve.length();
            let (_, direction) = reference(&path, s);
            assert!((curve.frame(s).tangent - direction).hypot() < 1e-7, "{s}");
        }
    }

    #[test]
    fn frame_follows_the_conventions() {
        // The transform takes the origin to the point, the x axis to the tangent and the y axis to
        // the normal.
        let turned = frame((3.0, 4.0), (0.6, 0.8));
        assert_eq!(turned.normal(), Vec2::new(-0.8, 0.6));
        assert_near(turned.offset(-5.0), Point::new(7.0, 1.0), 1e-15);
        let transform = turned.to_affine();
        assert_eq!(transform * Point::ORIGIN, turned.point);
        assert_near(
            transform * Point::new(1.0, 0.0),
            Point::new(3.6, 4.8),
            1e-15,
        );
        assert_near(
            transform * Point::new(0.0, 1.0),
            Point::new(2.2, 4.6),
            1e-15,
        );
    }

    #[test]
    fn open_curve_continues_straight() {
        let mut path = BezPath::new();
        path.move_to((0.0, 0.0));
        path.curve_to((0.0, 50.0), (50.0, 100.0), (100.0, 100.0));
        let curve = curve_of(&path, 1e-9);
        let len = curve.length();
        // Before the start along the tangent there, which points along the positive y axis, and
        // beyond the end along the positive x axis.
        assert_frame_near(curve.frame(-30.0), frame((0.0, -30.0), (0.0, 1.0)), 1e-9);
        assert_frame_near(
            curve.frame(len + 30.0),
            frame((130.0, 100.0), (1.0, 0.0)),
            1e-9,
        );
    }

    #[test]
    fn corner_has_the_tangent_that_follows() {
        let mut path = BezPath::new();
        path.move_to((0.0, 0.0));
        path.line_to((100.0, 0.0));
        path.line_to((100.0, 100.0));
        let curve = curve_of(&path, 1e-9);
        assert_eq!(curve.frame(100.0 - 1e-9).tangent, Vec2::new(1.0, 0.0));
        assert_eq!(curve.frame(100.0), frame((100.0, 0.0), (0.0, 1.0)));
        // The end of an open curve has the tangent of its last segment.
        assert_eq!(curve.frame(200.0), frame((100.0, 100.0), (0.0, 1.0)));
    }

    #[test]
    fn circle_is_exact() {
        let circle = Circle::new((30.0, -20.0), 80.0);
        let curve = MeasuredCurve::from_circle(circle, 0.5);
        assert!(curve.is_closed());
        assert_eq!(curve.length(), core::f64::consts::TAU * 80.0);
        // Arc lengths before the start and beyond the end as well.
        for i in -50..150 {
            let s = i as f64 * 7.3;
            let angle = 0.5 + s / 80.0;
            let outward = Vec2::from_angle(angle);
            let frame = curve.frame(s);
            assert_near(frame.point, circle.center + 80.0 * outward, 1e-9);
            assert!((frame.tangent - outward.turn_90()).hypot() < 1e-12);
            // The normal points to the center.
            assert_near(frame.offset(-15.0), circle.center + 95.0 * outward, 1e-9);
        }

        // Traveling the other way, the normal points away from the center.
        let reversed = curve.reversed();
        assert!(reversed.is_closed());
        assert_eq!(reversed.length(), curve.length());
        for s in [-40.0, 0.0, 12.0, 300.0] {
            let expected = circle.center + 95.0 * Vec2::from_angle(0.5 - s / 80.0);
            assert_near(reversed.frame(s).offset(15.0), expected, 1e-9);
        }

        // A circle without a radius is a point.
        let point = MeasuredCurve::from_circle(Circle::new((3.0, 4.0), 0.0), 0.0);
        assert_eq!(point.length(), 0.0);
        for s in [-1.0, 0.0, 5.0] {
            assert_frame_near(point.frame(s), frame((3.0, 4.0), (0.0, 1.0)), 1e-12);
        }
        // A negative radius is that of a circle with its absolute value.
        let negative = MeasuredCurve::from_circle(Circle::new((0.0, 0.0), -10.0), 0.0);
        assert_near(negative.frame(0.0).point, Point::new(10.0, 0.0), 1e-12);
    }

    #[test]
    fn reversed_is_the_same_curve() {
        let open = mixed_path();
        let mut closed = mixed_path();
        closed.close_path();
        for path in [open, closed] {
            let curve = curve_of(&path, 1e-9);
            let reversed = curve.reversed();
            assert_eq!(reversed.length(), curve.length());
            assert_eq!(reversed.is_closed(), curve.is_closed());
            let len = curve.length();
            // Arc lengths before the start and beyond the end as well.
            for i in -10..60 {
                let s = (i as f64 + 0.29) / 50.0 * len;
                let CurveFrame { point, tangent } = curve.frame(len - s);
                let expected = CurveFrame {
                    point,
                    tangent: -tangent,
                };
                assert_frame_near(reversed.frame(s), expected, 1e-7);
            }
        }
    }

    #[test]
    fn degenerate_input_is_survived() {
        // Cubics whose handles have zero length, so that the derivative vanishes at an end, and
        // cubics with a cusp, where it vanishes in between. The last one is straight and turns back
        // on itself twice, at parameters that are not on a knot of the table.
        let cubics = [
            CubicBez::new((0.0, 0.0), (0.0, 0.0), (100.0, 0.0), (100.0, 50.0)),
            CubicBez::new((0.0, 0.0), (100.0, 0.0), (100.0, 50.0), (100.0, 50.0)),
            CubicBez::new((0.0, 0.0), (0.0, 0.0), (0.0, 0.0), (100.0, 50.0)),
            CubicBez::new((0.0, 0.0), (0.0, 0.0), (100.0, 50.0), (100.0, 50.0)),
            CubicBez::new((0.0, 0.0), (200.0, 200.0), (0.0, 200.0), (200.0, 0.0)),
            CubicBez::new((0.0, 0.0), (100.0, 100.0), (100.0, 100.0), (0.0, 0.0)),
            CubicBez::new((0.0, 0.0), (60.0, 0.0), (-30.0, 0.0), (30.0, 0.0)),
        ];
        for c in cubics {
            let mut path = BezPath::new();
            path.move_to(c.p0);
            path.curve_to(c.p1, c.p2, c.p3);
            let expected = c.arclen(1e-12);
            for tolerance in [1e-3, 0.0, -1.0, f64::NAN, f64::INFINITY] {
                let curve = curve_of(&path, tolerance);
                let bound = if tolerance > 0.0 { tolerance } else { 1e-9 };
                if bound.is_finite() {
                    let error = (curve.length() - expected).abs();
                    assert!(error <= bound, "{error} for {c:?} at {tolerance}");
                }
                for i in -5..=25 {
                    let s = i as f64 / 20.0 * curve.length();
                    let frame = curve.frame(s);
                    assert!(frame.point.is_finite(), "{c:?} at {s}");
                    let speed = frame.tangent.hypot();
                    assert!((speed - 1.0).abs() < 1e-12, "{c:?} at {s}");
                    if bound.is_finite() && (0..=20).contains(&i) {
                        let t = c.inv_arclen(s.min(expected), 1e-12);
                        assert_near(frame.point, c.eval(t), bound.max(1e-6));
                    }
                }
            }
        }

        // A cubic without length does not take forever at a tolerance of zero.
        let mut point = BezPath::new();
        point.move_to((1.0, 2.0));
        point.curve_to((1.0, 2.0), (1.0, 2.0), (1.0, 2.0));
        assert_eq!(MeasuredCurve::from_path(&point, 0.0).count(), 0);

        // Arc lengths that are not finite do not panic.
        let open = curve_of(&mixed_path(), 0.1);
        let closed =
            MeasuredCurve::from_path(Rect::new(0.0, 0.0, 1.0, 1.0).path_elements(0.1), 0.1)
                .next()
                .unwrap();
        for curve in [&open, &closed] {
            for s in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300] {
                let _ = curve.frame(s);
            }
        }
    }
}

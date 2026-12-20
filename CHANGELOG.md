<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

The latest published Kurbo release is [0.13.2](#0132-2026-12-17) which was released on 2026-12-17.
You can find its changes [documented below](#0132-2026-12-17).

## [0.13.2][] (2026-12-17)

This release has an [MSRV][] of 1.85.

## Added

- `serde` and `schemars` support for `Axis`. ([#591][] by [@waywardmonkeys][])
- `offset::offset_cubic_pair`, for the offsets on both sides of a cubic at once. ([#628][] by [@raphlinus][])
- `MeasuredCurve`, for performant inverse arc length calculations along paths, and transforming points based on that. ([#633][] by [@tomcur][])

## Changed

- A new algorithm for `offset::offset_cubic`, and so for stroking: 2.8 times as fast on the strokes of the Ghostscript tiger at a tolerance of 1/32, with fewer misses near cusps. ([#628][] by [@raphlinus][], [@tomcur][] and [@LaurenzV][])
- Faster path flattening, winding queries, bounding boxes, and arc length for nearly straight cubics. Adaptive cubic flattening can emit different polyline vertices, including at turns in collinear cubics.

## Fixed

- `stroke` now emits cap geometry for zero-length subpaths when round or square caps are selected. ([#597][] by [@waywardmonkeys][])
- `dash` no longer emits spurious zero-length segments at exact dash boundaries and preserves intentional zero-length dashes. ([#597][] by [@waywardmonkeys][])
- `common::solve_itp` no longer overflows or loops forever when the requested `epsilon` is below floating point resolution. Fixes hangs in `fit_to_bezpath_opt` and `ParamCurveArclen::inv_arclen` on some inputs. ([#609][] by [@raphlinus][])
- Fixed a stack overflow in `CubicBez::approx_spline` and `cubics_to_quadratic_splines` when the approximation error equals the requested tolerance. Both functions now compute the number of quadratic segments before building a multi-segment spline. ([#625][] by [@behdad][])
- `dash` and `stroke` no longer hang when a dash length is negative. Negative lengths are currently treated as zero. ([#634][] by [@LaurenzV][])

## [0.13.1][] (2026-05-13)

This release has an [MSRV][] of 1.85.

## Added

- `Stroke::is_finite` and `Stroke::is_nan`. ([#545][] by [@waywardmonkeys][])
- Component-wise `Insets::min/max` methods. ([#548][] by [@xStrom][])
- Ability to add and subtract `Insets` from other `Insets`. ([#549][] by [@xStrom][])
- `Arc` now implements `ParamCurve`. ([#378][] by [@waywardmonkeys][])
- `Affine::{pre,then}_skew` and `Affine::{pre,then}_reflect` fluent composition helpers. ([#563][] by [@waywardmonkeys][])
- Three transform matrix norms: `Affine::{nuclear_norm_squared,frobenius_norm_squared,spectral_norm}`. ([#569][] by [@tomcur][])
- `StrokeOpts::stable_dash_order` to keep dashes at fixed path-relative positions instead of merging the first/last dash across. ([#550][] by [@RobertBrewitz][])
- `expand_path` anisotropic path expansion. ([#575][] by [@raphlinus][])

## Changed

- Improved performance of `RoundedRect::winding` and `RoundedRect::contains`. ([#534][] by [@tomcur][])
- `Axis`, `Ellipse::from_affine`, `Insets`, `Line::reversed`, `Rect::min_x/max_x/min_y/max_y`, `RoundedRectRadii::abs/clamp/as_single_radius`, `RoundedRect::width/height/radii/rect/origin/center`, `Size::aspect_ratio`, `Stroke::new/with_join/with_miter_limit/with_start_cap/with_end_cap/with_caps` are all now `const`. ([#536][] by [@xStrom], [#539][] and [#561][] by [@tomcur][])
- Improved performance of `Ellipse::area`. Note: for non-finite ellipses, this method may now return `f64::INFINITY` where it returned `f64::NAN` before. ([#559][] by [@tomcur][])
- Improved numerical robustness of winding numbers for paths. ([#537][] by [@jneem][])

## Fixed

- `Affine::pre_rotate_about` calculation. ([#567][] by [@dannymcgee][])
- Now closing subpaths when computing area for expansion. ([#580][] by [@raphlinus][])
- Odd-length dash patterns no longer swap dashes and gaps when `dash_offset` increases. ([#585][] by [@Keavon][])

## [0.13.0][] (2025-11-27)

This release has an [MSRV][] of 1.85.

## Added

- `BezPath::into_elements` method which allows getting all path elements as a `Vec` without allocating, consuming the original path. This is the counterpart of `BezPath::from_vec`. ([#504][] by [@cmyr][])
- A derive `Hash` to the `Axis` type. ([#527][] by [@jrmoulton][])

## Changed

- Sped up methods like `Ellipse::radii` by reworking the singular value decomposition expression. ([#499][] by [@tomcur][])
- `Line::nearest` method to calculate the projection of a point onto a line segment has been made more performant. ([#505][] by [@tomcur][])
- `QuadBez::arclen` calculation has been made more numerically stable ([#503][] by [@jneem][]).
- `SvgParseError` now implements `core::error:Error`.
  It previously implemented `std::error::Error` in `std`-enabled builds. ([#517][] by [@Bombaninha][])
- The behavior of open versus closed shapes when using `BezPath::extend` (extending Bezier paths using an iterator over `PathEl`) has been clarified. ([#523][] by [@DJMcNab][])
- More methods are marked `inline`. ([#506][] by [@LaurenzV][], [#509][] by [@tomcur][])

The following functions are now callable from `const` contexts. ([#510][], [#512][], [#521][], [#522][], [#524][], [#525][], [#526][] by [@tomcur][])

- `Affine::{skew, then_translate, map_unit_square, as_coeffs, determinant, inverse, translation, with_translation}`
- `Point::midpoint`
- `Rect::{width, height, origin, size, area, is_zero_area, center, aspect_ratio_width, overlap, contains_rect, union, intersect, inscribed_rect_with_aspect_ratio, inflate, scale_from_origin, abs}`
- `Size::{max_side, min_side, area, is_zero_area, min, max, clamp, aspect_ratio_width}`
- In addition, the `is_finite` and `is_nan` methods on the following types are now `const`: `Affine`, `Circle`, `ConstPoint`, `CubicBez`, `Ellipse`, `Insets`, `Line`, `Point`, `QuadBez`, `Rect`, `RoundedRect`, `RoundedRectRadii`, `Size`, `Triangle`, `Vec2`.

## [0.12.0][] (2025-09-04)

This release has an [MSRV][] of 1.82.
It was increased to support floating point math in const functions.

### Added

- Newly public `StrokeCtx` allows for reusing allocations when stroking multiple paths. ([#475][] by [@LaurenzV][])
- `Axis` type. ([#476][] by [@PoignardAzur][])
- `Ellipse::major_radius` and `Ellipse::minor_radius` methods. ([#497][] by [@tomcur][])

### Changed

- The implementation of stroking is much faster. ([#427][] by [@raphlinus][])
- More `Vec2` methods can now be called in `const` contexts. ([#479][] by [@tomcur][])
- `aspect_ratio` on `Rect` and `Size` has been deprecated and replaced with `aspect_ratio_width`.
  This is because the implementation of `aspect_ratio` used the ratio of height to width, whereas
  aspect rations are otherwise always ratios of width to height. ([#486][] by [@ErisianArchitect][] and [@DJMcNab][])
- Deprecated `contained_rect_with_aspect_ratio`, replaced with `inscribed_rect_with_aspect_ratio`, which
  incidentally also uses the usual definition of aspect ratio (where the old name didn't). ([#486][] by [@DJMcNab][])
- Breaking change: The deprecated `offset::CubicOffset` has been removed, and replaced by
  `offset::offset_cubic`. ([#489][] by [@jneem][])
- Several methods marked `#[inline]`. ([#472][], [#480][], [#496][] by [@tomcur][])

### Fixed

- Improved cubic to quadratic conversion handling for degenerate cubic curves with 3-4 consecutive equal control points. The approximation now correctly handles edge cases where cubics degenerate to lines or single points, matching fonttools' cu2qu behavior. ([#485][] by [@anthrotype][])
- Miter join in dashed strokes. ([#490][] by [@gemberg][])

### Removed

- Breaking change: `DashIterator` has been removed. Replace `DashIterator::new` with `dash`. ([#488][] by [@DJMcNab][])
- Breaking change: The previously deprecated `BezPath::flatten`, `Ellipse::[with_]x_rotation`, `{Rect, Size}::is_empty`, `Shape::[in]to_bez_path`,
  and `TranslateScale::as_tuple` have been removed. ([#487][] by [@DJMcNab][])

## [0.11.3][] (2025-07-21)

This release has an [MSRV][] of 1.65.

### Added

- `current_position` method to `BezPath`. ([#462][] by [@sagudev][])
- `From` conversions between `euclid` and `kurbo` types behind the `euclid` feature. ([#463][] by [@sagudev][])
- Green's theorem moments. ([#452][] by [@simoncozens][])
- Made `Vec2::splat` public. ([#469][] by [@xorgy][])

### Changed

- Let more methods take `Into<Point>` instead of `Point`. ([#466][] by [@sagudev][])

  **Note**: this can impact type inference.
- Inline the `Mul<PathEl>` implementation for `Affine`. ([#461][] by [@LaurenzV][])
- Inline the `next` method of the `ToQuads` iterator. ([#460][] by [@LaurenzV][])
- Avoid calling `f64::hypot`, as it calls a slow library function. ([#448][] by [@beholdnec][], [#451][] by [@raphlinus][])

### Fixed

- Documentation of `RoundedRect` no longer incorrectly specifies the corner radii are equal. ([#447][] by [@tomcur][])
- Negative dash offset by normalization. ([#454][] by [@sagudev][])
- Now using exact endpoints for `PathSeg`. ([#465][] by [@jneem])

## [0.11.2][] (2025-04-28)

This release has an [MSRV][] of 1.65.

### Added

- `Stroke` is now `PartialEq`, `StrokeOpts` is now `Clone`, `Copy`, `Debug`, `Eq`, `PartialEq`. ([#379][] by [@waywardmonkeys][])
- Implemented `Sum` for `Vec2`. ([#399][] by [@Philipp-M][])
- Triangle shape. ([#350][] by [@juliapaci][], [#387][] by [@tomcur][])
- Implemented `Div<f64>` and `Mul<f64>` for `Insets`. ([#384][] by [@liferooter][])
- `Vec2::turn_90` and `Vec2::rotate_scale` methods ([#409][] by [@raphlinus][])
- `min` and `max` methods to `Size`. ([#412][] by [@nils-mathieu][])
- `INFNITY` constant to `Size`. ([#413][] by [@nils-mathieu][])
- `BezPath::with_capacity` method ([#418][] by [@LaurenzV][])
- `Affine::scale_about` and `Affine::then_scale_about`. ([#429][] by [@xorgy][])

### Changed

- Reduced number of operations in `Triangle::circumscribed_circle`. ([#390][] by [@tomcur][])
- Numerically approximate ellipse perimeter. ([#383][], [#407][] by [@tomcur][])
- Always inline trivial casts, splats, and swizzles. ([#428][] by [@xorgy][])

### Fixed

- Documentation of `Affine::svd`. ([#388][] by [@tomcur][])
- Documentation of cross product. ([#409][] by [@raphlinus][])

## [0.11.1][] (2024-09-12)

This release has an [MSRV][] of 1.65.

### Added

- `From (f32, f32)` for `Point`. ([#339][] by [@rsheeter][])
- `Rect::overlaps` and `Rect::contains_rect`. ([#347][] by [@nils-mathieu][])
- `CubicBez::tangents` ([#288][] by [@raphlinus][])
- `Arc::reversed`. ([#367][] by [@waywardmonkeys][])
- `CircleSegment::inner_arc` and `CircleSegment::outer_arc` ([#368][] by [@waywardmonkeys][])
- `Rect::is_zero_area` and `Size::is_zero_area` and deprecate their `is_empty` methods. ([#370][] by [@waywardmonkeys][])
- `Line::reversed` and `Line::midpoint`. ([#375][] by [@waywardmonkeys][])
- Allowing construction of `Line` from `(Point, Point)` and `(Point, Vec2)`. ([#376][] by [@waywardmonkeys][])

### Changed

- Moved `Self: Sized` bound from `Shape` to methods. ([#340][] by [@waywardmonkeys][])
- Enabled partial SVG path support in `no_std` builds. ([#356][] by [@waywardmonkeys][])
- Deprecated `BezPath::flatten`, prefer `flatten`. ([#361][] by [@waywardmonkeys][])

### Fixed

- An edge case in `mindist` was fixed. ([#334][] by [@platlas][])
- Allow lines in simplify input. ([#343][] by [@raphlinus][])
- Don't skip first dash in dash pattern. ([#353][] by [@dominikh][])
- Documentation for `Arc.perimeter` was corrected. ([#354][] by [@simoncozens][])
- Parsing scientific notation in an SVG path was fixed. ([#365][] by [@GabrielDertoni][])

## [0.11.0][] (2024-02-14)

This release has an [MSRV][] of 1.65.

Note: A changelog was not kept for or before this release

[@anthrotype]: https://github.com/anthrotype
[@behdad]: https://github.com/behdad
[@beholdnec]: https://github.com/beholdnec
[@Bombaninha]: https://github.com/Bombaninha
[@cmyr]: https://github.com/cmyr
[@dannymcgee]: https://github.com/dannymcgee
[@DJMcNab]: https://github.com/DJMcNab
[@dominikh]: https://github.com/dominikh
[@ErisianArchitect]: https://github.com/ErisianArchitect
[@GabrielDertoni]: https://github.com/GabrielDertoni
[@gemberg]: https://github.com/gemberg
[@jneem]: https://github.com/jneem
[@jrmoulton]: https://github.com/jrmoulton
[@juliapaci]: https://github.com/juliapaci
[@Keavon]: https://github.com/Keavon
[@LaurenzV]: https://github.com/LaurenzV
[@liferooter]: https://github.com/liferooter
[@nils-mathieu]: https://github.com/nils-mathieu
[@Philipp-M]: https://github.com/Philipp-M
[@platlas]: https://github.com/platlas
[@PoignardAzur]: https://github.com/PoignardAzur
[@raphlinus]: https://github.com/raphlinus
[@RobertBrewitz]: https://github.com/RobertBrewitz
[@rsheeter]: https://github.com/rsheeter
[@sagudev]: https://github.com/sagudev
[@simoncozens]: https://github.com/simoncozens
[@tomcur]: https://github.com/tomcur
[@waywardmonkeys]: https://github.com/waywardmonkeys
[@xorgy]: https://github.com/xorgy
[@xStrom]: https://github.com/xStrom

[#288]: https://github.com/linebender/kurbo/pull/288
[#334]: https://github.com/linebender/kurbo/pull/334
[#339]: https://github.com/linebender/kurbo/pull/339
[#340]: https://github.com/linebender/kurbo/pull/340
[#343]: https://github.com/linebender/kurbo/pull/343
[#347]: https://github.com/linebender/kurbo/pull/347
[#350]: https://github.com/linebender/kurbo/pull/350
[#353]: https://github.com/linebender/kurbo/pull/353
[#354]: https://github.com/linebender/kurbo/pull/354
[#356]: https://github.com/linebender/kurbo/pull/356
[#361]: https://github.com/linebender/kurbo/pull/361
[#365]: https://github.com/linebender/kurbo/pull/365
[#367]: https://github.com/linebender/kurbo/pull/367
[#368]: https://github.com/linebender/kurbo/pull/368
[#370]: https://github.com/linebender/kurbo/pull/370
[#375]: https://github.com/linebender/kurbo/pull/375
[#376]: https://github.com/linebender/kurbo/pull/376
[#378]: https://github.com/linebender/kurbo/pull/378
[#379]: https://github.com/linebender/kurbo/pull/379
[#383]: https://github.com/linebender/kurbo/pull/383
[#384]: https://github.com/linebender/kurbo/pull/384
[#387]: https://github.com/linebender/kurbo/pull/387
[#388]: https://github.com/linebender/kurbo/pull/388
[#390]: https://github.com/linebender/kurbo/pull/390
[#399]: https://github.com/linebender/kurbo/pull/399
[#407]: https://github.com/linebender/kurbo/pull/407
[#409]: https://github.com/linebender/kurbo/pull/409
[#412]: https://github.com/linebender/kurbo/pull/412
[#413]: https://github.com/linebender/kurbo/pull/413
[#418]: https://github.com/linebender/kurbo/pull/418
[#427]: https://github.com/linebender/kurbo/pull/427
[#428]: https://github.com/linebender/kurbo/pull/428
[#429]: https://github.com/linebender/kurbo/pull/429
[#447]: https://github.com/linebender/kurbo/pull/447
[#448]: https://github.com/linebender/kurbo/pull/448
[#451]: https://github.com/linebender/kurbo/pull/451
[#452]: https://github.com/linebender/kurbo/pull/452
[#454]: https://github.com/linebender/kurbo/pull/454
[#460]: https://github.com/linebender/kurbo/pull/460
[#461]: https://github.com/linebender/kurbo/pull/461
[#462]: https://github.com/linebender/kurbo/pull/462
[#463]: https://github.com/linebender/kurbo/pull/463
[#465]: https://github.com/linebender/kurbo/pull/465
[#466]: https://github.com/linebender/kurbo/pull/466
[#469]: https://github.com/linebender/kurbo/pull/469
[#472]: https://github.com/linebender/kurbo/pull/472
[#475]: https://github.com/linebender/kurbo/pull/475
[#476]: https://github.com/linebender/kurbo/pull/476
[#479]: https://github.com/linebender/kurbo/pull/479
[#480]: https://github.com/linebender/kurbo/pull/480
[#485]: https://github.com/linebender/kurbo/pull/485
[#486]: https://github.com/linebender/kurbo/pull/486
[#487]: https://github.com/linebender/kurbo/pull/487
[#488]: https://github.com/linebender/kurbo/pull/488
[#489]: https://github.com/linebender/kurbo/pull/489
[#490]: https://github.com/linebender/kurbo/pull/490
[#496]: https://github.com/linebender/kurbo/pull/496
[#497]: https://github.com/linebender/kurbo/pull/497
[#499]: https://github.com/linebender/kurbo/pull/499
[#503]: https://github.com/linebender/kurbo/pull/503
[#504]: https://github.com/linebender/kurbo/pull/504
[#505]: https://github.com/linebender/kurbo/pull/505
[#506]: https://github.com/linebender/kurbo/pull/506
[#509]: https://github.com/linebender/kurbo/pull/509
[#510]: https://github.com/linebender/kurbo/pull/510
[#512]: https://github.com/linebender/kurbo/pull/512
[#517]: https://github.com/linebender/kurbo/pull/517
[#521]: https://github.com/linebender/kurbo/pull/521
[#522]: https://github.com/linebender/kurbo/pull/522
[#523]: https://github.com/linebender/kurbo/pull/523
[#524]: https://github.com/linebender/kurbo/pull/524
[#525]: https://github.com/linebender/kurbo/pull/525
[#526]: https://github.com/linebender/kurbo/pull/526
[#527]: https://github.com/linebender/kurbo/pull/527
[#534]: https://github.com/linebender/kurbo/pull/534
[#536]: https://github.com/linebender/kurbo/pull/536
[#537]: https://github.com/linebender/kurbo/pull/537
[#539]: https://github.com/linebender/kurbo/pull/539
[#545]: https://github.com/linebender/kurbo/pull/545
[#548]: https://github.com/linebender/kurbo/pull/548
[#549]: https://github.com/linebender/kurbo/pull/549
[#550]: https://github.com/linebender/kurbo/pull/550
[#559]: https://github.com/linebender/kurbo/pull/559
[#561]: https://github.com/linebender/kurbo/pull/561
[#563]: https://github.com/linebender/kurbo/pull/563
[#567]: https://github.com/linebender/kurbo/pull/567
[#569]: https://github.com/linebender/kurbo/pull/569
[#575]: https://github.com/linebender/kurbo/pull/575
[#580]: https://github.com/linebender/kurbo/pull/580
[#585]: https://github.com/linebender/kurbo/pull/585
[#591]: https://github.com/linebender/kurbo/pull/591
[#597]: https://github.com/linebender/kurbo/pull/597
[#609]: https://github.com/linebender/kurbo/pull/609
[#625]: https://github.com/linebender/kurbo/pull/625
[#628]: https://github.com/linebender/kurbo/pull/628
[#633]: https://github.com/linebender/kurbo/pull/633
[#634]: https://github.com/linebender/kurbo/pull/634

[Unreleased]: https://github.com/linebender/kurbo/compare/v0.13.2...HEAD
[0.13.2]: https://github.com/linebender/kurbo/releases/tag/v0.13.2
[0.13.1]: https://github.com/linebender/kurbo/releases/tag/v0.13.1
[0.13.0]: https://github.com/linebender/kurbo/releases/tag/v0.13.0
[0.12.0]: https://github.com/linebender/kurbo/releases/tag/v0.12.0
[0.11.3]: https://github.com/linebender/kurbo/releases/tag/v0.11.3
[0.11.2]: https://github.com/linebender/kurbo/releases/tag/v0.11.2
[0.11.1]: https://github.com/linebender/kurbo/releases/tag/v0.11.1
[0.11.0]: https://github.com/linebender/kurbo/releases/tag/v0.11.0

[MSRV]: README.md#minimum-supported-rust-version-msrv

// Copyright 2026 the Kurbo Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Benchmarks of path flattening with the output buffer reused.
//!
//! Set `KURBO_TIGER` to the path to the 200-by-200 Ghostscript tiger SVG from
//! Vello's assets to benchmark its paths and report the number of output lines.
//! Run with `cargo bench -p kurbo --bench flatten`.

#![allow(missing_docs, reason = "criterion emits undocumented functions")]

use std::hint::black_box;

use criterion::{BenchmarkId, Criterion, criterion_group, criterion_main};
use kurbo::{BezPath, CubicBez, PathEl, Rect, Shape, flatten};

fn bench_paths(c: &mut Criterion, name: &str, paths: &[BezPath], tolerances: &[f64]) {
    let mut group = c.benchmark_group(name);
    let mut output = Vec::new();
    for &tolerance in tolerances {
        group.bench_with_input(
            BenchmarkId::from_parameter(tolerance),
            &tolerance,
            |b, &tolerance| {
                b.iter(|| {
                    for path in black_box(paths) {
                        output.clear();
                        flatten(path, black_box(tolerance), |el| output.push(el));
                        black_box(output.as_slice());
                    }
                });
            },
        );
    }
    group.finish();
}

#[allow(
    clippy::print_stderr,
    reason = "the benchmark reports output line counts"
)]
fn bench_flatten(c: &mut Criterion) {
    let lines: Vec<_> = (0..128)
        .map(|i| {
            let size = f64::from(i);
            Rect::new(0.0, 0.0, 20.0 + size, 10.0 + size).to_path(0.0)
        })
        .collect();
    bench_paths(c, "flatten/lines", &lines, &[0.25]);

    let cubics = [
        CubicBez::new((0.0, 0.0), (16.0, 8.0), (32.0, 8.0), (48.0, 0.0)),
        CubicBez::new((0.0, 0.0), (48.0, 32.0), (-48.0, -32.0), (48.0, -16.0)),
        CubicBez::new((0.0, 10.0), (-10.0, 10.0), (180.0, 10.0), (60.0, 10.0)),
    ]
    .map(|curve| curve.to_path(0.0));
    let tolerances = [1.0 / 4.0, 1.0 / 32.0, 1.0 / 256.0];
    bench_paths(c, "flatten/cubics", &cubics, &tolerances);

    if let Some(file) = std::env::var_os("KURBO_TIGER") {
        let svg = std::fs::read_to_string(file).expect("read the KURBO_TIGER fixture");
        // This only extracts path data from the known fixture.
        let paths: Vec<_> = svg
            .split("<path")
            .skip(1)
            .filter_map(|element| {
                let element = element.split_once('>')?.0;
                let (_, data) = element.split_once(" d=\"")?;
                let (data, _) = data.split_once('"')?;
                Some(BezPath::from_svg(data).expect("parse the Tiger path data"))
            })
            .collect();
        assert!(!paths.is_empty(), "KURBO_TIGER contains no path data");
        for tolerance in tolerances {
            let mut lines = 0;
            for path in &paths {
                flatten(path, tolerance, |el| {
                    lines += usize::from(matches!(el, PathEl::LineTo(_)));
                });
            }
            eprintln!("Tiger at tolerance {tolerance}: {lines} emitted lines");
        }
        bench_paths(c, "flatten/tiger", &paths, &tolerances);
    }
}

criterion_group!(benches, bench_flatten);
criterion_main!(benches);

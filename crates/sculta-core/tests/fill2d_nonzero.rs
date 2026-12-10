//! Exact NONZERO fill resolution of overlapping, nested and self-intersecting contours.
#![cfg(feature = "text-font")]
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::fill2d::{resolve_nonzero_2d, winding_number_2d, Region2d};
use sculta_core::invariants::MeshInvariants;

const GRID: f64 = 1e-6;

fn area(r: &[(f64, f64)]) -> f64 {
    let n = r.len();
    (0..n)
        .map(|i| r[i].0 * r[(i + 1) % n].1 - r[(i + 1) % n].0 * r[i].1)
        .sum::<f64>()
        * 0.5
}

fn sq(x0: f64, y0: f64, x1: f64, y1: f64, ccw: bool) -> Vec<(f64, f64)> {
    let mut v = vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    if !ccw {
        v.reverse();
    }
    v
}

fn net_area(regions: &[Region2d]) -> f64 {
    regions
        .iter()
        .map(|r| area(&r.outer) + r.holes.iter().map(|h| area(h)).sum::<f64>())
        .sum()
}

fn assert_extrudes_watertight(regions: &[Region2d]) {
    for r in regions {
        assert!(area(&r.outer) > 0.0, "outer must be CCW");
        for h in &r.holes {
            assert!(area(h) < 0.0, "holes must be CW");
        }
        let m = make_extrude_2d_with_holes(&r.outer, &r.holes, 0.0, 1.0, 1).expect("extrude");
        let inv = MeshInvariants::compute(&m);
        assert!(
            inv.watertight && inv.non_manifold_edges == 0 && inv.volume > 0.0,
            "{inv:?}"
        );
    }
}

#[test]
fn overlapping_squares_union() {
    let r = resolve_nonzero_2d(
        &[sq(0.0, 0.0, 2.0, 2.0, true), sq(1.0, 1.0, 3.0, 3.0, true)],
        GRID,
    )
    .unwrap();
    assert_eq!(r.len(), 1);
    assert!(r[0].holes.is_empty());
    assert!((net_area(&r) - 7.0).abs() < 1e-9, "{}", net_area(&r));
    assert_extrudes_watertight(&r);
}

#[test]
fn nested_same_winding_stays_filled() {
    // Even-odd would punch a hole here; nonzero must not.
    let r = resolve_nonzero_2d(
        &[sq(0.0, 0.0, 4.0, 4.0, true), sq(1.0, 1.0, 3.0, 3.0, true)],
        GRID,
    )
    .unwrap();
    assert_eq!(r.len(), 1);
    assert!(r[0].holes.is_empty());
    assert!((net_area(&r) - 16.0).abs() < 1e-9);
    assert_extrudes_watertight(&r);
}

#[test]
fn nested_opposite_winding_is_a_hole() {
    let r = resolve_nonzero_2d(
        &[sq(0.0, 0.0, 4.0, 4.0, true), sq(1.0, 1.0, 3.0, 3.0, false)],
        GRID,
    )
    .unwrap();
    assert_eq!(r.len(), 1);
    assert_eq!(r[0].holes.len(), 1);
    assert!((net_area(&r) - 12.0).abs() < 1e-9);
    assert_extrudes_watertight(&r);
    // Clockwise input (TrueType style) gives the same fill.
    let r2 = resolve_nonzero_2d(
        &[sq(0.0, 0.0, 4.0, 4.0, false), sq(1.0, 1.0, 3.0, 3.0, true)],
        GRID,
    )
    .unwrap();
    assert_eq!(r2.len(), 1);
    assert_eq!(r2[0].holes.len(), 1);
}

#[test]
fn pentagram_center_filled() {
    let star: Vec<(f64, f64)> = (0..5)
        .map(|i| {
            let a = std::f64::consts::FRAC_PI_2 + (i as f64) * 4.0 * std::f64::consts::PI / 5.0;
            (a.cos(), a.sin())
        })
        .collect();
    assert_eq!(winding_number_2d(&star, (0.0, 0.0)).abs(), 2);
    let r = resolve_nonzero_2d(&[star], GRID).unwrap();
    assert_eq!(r.len(), 1, "{r:?}");
    assert!(r[0].holes.is_empty());
    assert_eq!(r[0].outer.len(), 10);
    assert_extrudes_watertight(&r);
}

#[test]
fn shared_edge_merges() {
    let r = resolve_nonzero_2d(
        &[sq(0.0, 0.0, 1.0, 1.0, true), sq(1.0, 0.0, 2.0, 1.0, true)],
        GRID,
    )
    .unwrap();
    assert_eq!(r.len(), 1);
    assert_eq!(r[0].outer.len(), 4, "{:?}", r[0].outer);
    assert!((net_area(&r) - 2.0).abs() < 1e-9);
    // T-junction: a short square against a long edge.
    let t = resolve_nonzero_2d(
        &[sq(0.0, 0.0, 3.0, 1.0, true), sq(1.0, 1.0, 2.0, 2.0, true)],
        GRID,
    )
    .unwrap();
    assert_eq!(t.len(), 1);
    assert!((net_area(&t) - 4.0).abs() < 1e-9);
    assert_extrudes_watertight(&t);
}

#[test]
fn bowtie_splits_into_two() {
    let bow = vec![(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (0.0, 2.0)];
    let r = resolve_nonzero_2d(&[bow], GRID).unwrap();
    assert_eq!(r.len(), 2, "{r:?}");
    // The shared pinch vertex is pulled apart (by 100 lattice units) so the solids do not touch.
    assert!((net_area(&r) - 2.0).abs() < 1e-3, "{}", net_area(&r));
    assert!(
        r[0].outer.iter().all(|p| !r[1].outer.contains(p)),
        "pinch not separated: {r:?}"
    );
    assert_extrudes_watertight(&r);
}

#[test]
fn cancelling_contours_vanish() {
    let r = resolve_nonzero_2d(
        &[sq(0.0, 0.0, 1.0, 1.0, true), sq(0.0, 0.0, 1.0, 1.0, false)],
        GRID,
    )
    .unwrap();
    assert!(r.is_empty(), "{r:?}");
}

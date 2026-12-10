//! `text3d(font=...)`: real TTF outlines (Hack Regular fixture) with holes, German text,
//! multi-line layout, nonzero overlap resolution, and strict watertight output.
#![cfg(feature = "text-font")]
use sculta_core::boolean::{check_overlapping_components, OverlapCheck};
use sculta_core::fill2d::Region2d;
use sculta_core::invariants::MeshInvariants;
use sculta_core::mesh::PolyMesh;
use sculta_core::text_font::{layout_text_regions, make_text_3d_font, FontTextOpts, TextAlign};

const HACK: &[u8] = include_bytes!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/tests/fixtures/fonts/Hack-Regular.ttf"
));
const LABEL: &str = "Hack-Regular.ttf";

fn opts(height: f64, depth: f64) -> FontTextOpts {
    FontTextOpts {
        height,
        depth,
        ..FontTextOpts::default()
    }
}

fn regions(text: &str) -> Vec<Region2d> {
    layout_text_regions(HACK, LABEL, text, &opts(10.0, 2.0)).expect("layout")
}

fn holes(r: &[Region2d]) -> usize {
    r.iter().map(|x| x.holes.len()).sum()
}

fn digest(m: &PolyMesh) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for v in &m.verts {
        for c in [v.x, v.y, v.z] {
            for b in c.to_bits().to_le_bytes() {
                h = (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
            }
        }
    }
    for f in &m.faces {
        for &vi in &f.verts {
            h = (h ^ vi as u64).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
    h
}

fn assert_solid(m: &PolyMesh, depth: f64) -> MeshInvariants {
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight, "not watertight: {inv:?}");
    assert!(inv.consistent_winding, "inconsistent winding: {inv:?}");
    assert_eq!(inv.non_manifold_edges, 0, "{inv:?}");
    assert_eq!(inv.nan_verts, 0);
    assert!(inv.volume > 0.0 && inv.signed_volume > 0.0, "{inv:?}");
    assert!(
        inv.bbox_min[2].abs() < 1e-9 && (inv.bbox_max[2] - depth).abs() < 1e-9,
        "{inv:?}"
    );
    assert_eq!(check_overlapping_components(m), OverlapCheck::Clear);
    inv
}

#[test]
fn glyph_holes_and_islands() {
    let b = regions("B");
    assert_eq!((b.len(), holes(&b)), (1, 2), "B");
    let o = regions("o");
    assert_eq!((o.len(), holes(&o)), (1, 1), "o");
    let ae = regions("ä");
    assert_eq!((ae.len(), holes(&ae)), (3, 1), "ä");
    let i = regions("i");
    assert_eq!((i.len(), holes(&i)), (2, 0), "i");
    assert!(holes(&regions("@")) >= 1, "@");
    assert!(holes(&regions("0")) >= 1, "0");
    // ß has no enclosed counter; it must simply render.
    assert!(!regions("ß").is_empty());
}

#[test]
fn german_multiline_watertight() {
    let text = "Grüße aus Köln,\nÄÖÜ äöü ß!\n(\"Zoë\"; 'x')?";
    let m = make_text_3d_font(HACK, LABEL, text, &opts(10.0, 2.0), 1).unwrap();
    let inv = assert_solid(&m, 2.0);
    assert!(inv.components > 20, "{inv:?}");
    assert!(m.faces.iter().all(|f| f.tags.iter().any(|t| t == "text")));
}

#[test]
fn cap_height_scaling() {
    let m = make_text_3d_font(HACK, LABEL, "H", &opts(10.0, 1.0), 1).unwrap();
    let inv = assert_solid(&m, 1.0);
    assert!((inv.size[1] - 10.0).abs() < 0.1, "{inv:?}");
    assert!((inv.bbox_min[1] + inv.bbox_max[1]).abs() < 0.1, "{inv:?}");
}

#[test]
fn backslash_n_equals_newline() {
    let a = make_text_3d_font(HACK, LABEL, "A\\nB", &opts(5.0, 1.0), 1).unwrap();
    let b = make_text_3d_font(HACK, LABEL, "A\nB", &opts(5.0, 1.0), 1).unwrap();
    let c = make_text_3d_font(HACK, LABEL, "A\r\nB", &opts(5.0, 1.0), 1).unwrap();
    assert_eq!(digest(&a), digest(&b));
    assert_eq!(digest(&a), digest(&c));
    let inv = assert_solid(&a, 1.0);
    assert!(inv.size[1] > 10.0, "two lines expected: {inv:?}");
}

#[test]
fn decomposed_latin_is_composed() {
    // NFD input (base + combining mark) renders exactly like the precomposed (NFC) letters.
    let nfc = make_text_3d_font(HACK, LABEL, "Grüße äÖ Ça", &opts(5.0, 1.0), 1).unwrap();
    let nfd = make_text_3d_font(
        HACK,
        LABEL,
        "Gru\u{308}ße a\u{308}O\u{308} C\u{327}a",
        &opts(5.0, 1.0),
        1,
    )
    .unwrap();
    assert_eq!(digest(&nfc), digest(&nfd));
    // A mark with no composition still goes to the font, and Hack has no U+0308 glyph.
    let err = make_text_3d_font(HACK, LABEL, "x\u{308}", &opts(5.0, 1.0), 1).unwrap_err();
    assert!(err.contains("unsupported character(s) '\u{308}'"), "{err}");
}

#[test]
fn align_left_center_right() {
    let first_line_cx = |align: TextAlign| -> f64 {
        let o = FontTextOpts {
            align,
            ..opts(10.0, 1.0)
        };
        let r = layout_text_regions(HACK, LABEL, "I\nIIIII", &o).unwrap();
        // The first line holds the single top-most region.
        let top = r
            .iter()
            .max_by(|a, b| {
                let ya = a.outer.iter().map(|p| p.1).fold(f64::MIN, f64::max);
                let yb = b.outer.iter().map(|p| p.1).fold(f64::MIN, f64::max);
                ya.total_cmp(&yb)
            })
            .unwrap();
        top.outer.iter().map(|p| p.0).sum::<f64>() / top.outer.len() as f64
    };
    let (l, c, r) = (
        first_line_cx(TextAlign::Left),
        first_line_cx(TextAlign::Center),
        first_line_cx(TextAlign::Right),
    );
    assert!(l < -5.0, "left {l}");
    assert!(c.abs() < 0.5, "center {c}");
    assert!(r > 5.0, "right {r}");
    assert_eq!(TextAlign::parse("Centre").unwrap(), TextAlign::Center);
    assert_eq!(
        TextAlign::parse("up").unwrap_err(),
        "text3d: align must be left, center or right"
    );
}

#[test]
fn missing_glyph_named() {
    let err = make_text_3d_font(HACK, LABEL, "Ab中🙂中", &opts(10.0, 1.0), 1).unwrap_err();
    assert_eq!(
        err,
        "text3d: unsupported character(s) '中' '🙂' (not in font 'Hack-Regular.ttf')"
    );
    let ctl = make_text_3d_font(HACK, LABEL, "A\u{7}B", &opts(10.0, 1.0), 1).unwrap_err();
    assert_eq!(
        ctl,
        "text3d: unsupported character(s) '\\u{7}' (not in font 'Hack-Regular.ttf')"
    );
}

#[test]
fn limits() {
    let too_long = "a".repeat(513);
    assert_eq!(
        make_text_3d_font(HACK, LABEL, &too_long, &opts(1.0, 0.2), 1).unwrap_err(),
        "text3d exceeds maximum of 512 characters"
    );
    let too_many = vec!["a"; 17].join("\n");
    assert_eq!(
        make_text_3d_font(HACK, LABEL, &too_many, &opts(1.0, 0.2), 1).unwrap_err(),
        "text3d exceeds maximum of 16 lines"
    );
    let line = "W".repeat(32);
    let full = vec![line.as_str(); 16].join("\n");
    let t0 = std::time::Instant::now();
    let m = make_text_3d_font(HACK, LABEL, &full, &opts(1.0, 0.2), 1).unwrap();
    assert_solid(&m, 0.2);
    assert!(
        t0.elapsed().as_secs_f64() < 20.0,
        "too slow: {:?}",
        t0.elapsed()
    );
    let bad = FontTextOpts {
        line_spacing: 0.0,
        ..opts(1.0, 0.2)
    };
    assert_eq!(
        make_text_3d_font(HACK, LABEL, "A", &bad, 1).unwrap_err(),
        "text3d line_spacing must be in (0, 10]"
    );
}

#[test]
fn overlapping_lines_merge() {
    let text = "gjpq\nÄÖÜÉ";
    let loose = layout_text_regions(HACK, LABEL, text, &opts(10.0, 2.0)).unwrap();
    let tight_o = FontTextOpts {
        line_spacing: 0.6,
        ..opts(10.0, 2.0)
    };
    let tight = layout_text_regions(HACK, LABEL, text, &tight_o).unwrap();
    assert!(
        tight.len() < loose.len(),
        "tight {} vs loose {}",
        tight.len(),
        loose.len()
    );
    let m = make_text_3d_font(HACK, LABEL, text, &tight_o, 1).unwrap();
    assert_solid(&m, 2.0);
}

#[test]
fn bad_font_bytes() {
    let err = make_text_3d_font(b"nope", "x.ttf", "A", &opts(1.0, 0.2), 1).unwrap_err();
    assert!(
        err.starts_with("text3d: cannot parse font 'x.ttf'"),
        "{err}"
    );
}

#[test]
fn bad_dimensions_match_block_font() {
    for (h, d) in [
        (f64::NAN, 1.0),
        (1.0, f64::INFINITY),
        (0.0, 1.0),
        (1.0, -1.0),
    ] {
        assert_eq!(
            make_text_3d_font(HACK, LABEL, "A", &opts(h, d), 1).unwrap_err(),
            "text3d height and depth must be positive"
        );
    }
    assert_eq!(
        make_text_3d_font(HACK, LABEL, " \n ", &opts(1.0, 1.0), 1).unwrap_err(),
        "text3d requires non-empty text"
    );
    assert_eq!(
        make_text_3d_font(HACK, LABEL, "  .", &opts(1.0, 1.0), 1).map(|_| ()),
        Ok(())
    );
}

//! Sculta-Pipe `text3d(font=...)`: asset / filesystem resolution, sandboxing, kwargs, strict
//! watertight output, and an unchanged block-font path.
use sculta_core::Scene;
use sculta_lang::{eval_script, Dialect};

#[cfg(feature = "text-font")]
const FONT_DIR: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../sculta-core/tests/fixtures/fonts"
);

fn strict_scene() -> Scene {
    let mut s = Scene::new();
    s.strict_manifold = true;
    s
}

#[cfg(feature = "text-font")]
fn hack_bytes() -> Vec<u8> {
    std::fs::read(format!("{FONT_DIR}/Hack-Regular.ttf")).expect("test font")
}

#[cfg(feature = "text-font")]
#[test]
fn pipe_font_via_asset_strict() {
    let mut s = strict_scene();
    s.insert_asset("Hack-Regular.ttf", hack_bytes());
    let src = "units(\"mm\")\nt = text3d(\"Grüße\\nÄÖÜ ß\", font=\"Hack-Regular.ttf\", height=10, depth=2, align=\"left\", line_spacing=1.3)";
    let obs = eval_script(&mut s, Dialect::Pipe, src).unwrap();
    assert!(obs.ok, "{}", obs.text);
    let m = s.get_part("t").unwrap();
    let inv = sculta_core::MeshInvariants::compute(m);
    assert!(
        inv.watertight && inv.non_manifold_edges == 0 && inv.volume > 0.0,
        "{inv:?}"
    );
    // Two lines: taller than one cap height plus a line pitch.
    assert!(inv.size[1] > 20.0, "{inv:?}");
}

#[cfg(feature = "text-font")]
#[test]
fn pipe_font_via_fs_root() {
    let mut s = strict_scene();
    s.fs_import_root = Some(std::path::PathBuf::from(FONT_DIR));
    let font = format!("{FONT_DIR}/Hack-Regular.ttf").replace('\\', "/");
    let ok = format!("t = text3d(\"Ab 12\", font=\"{font}\", height=5, depth=1)");
    let obs = eval_script(&mut s, Dialect::Pipe, &ok).unwrap();
    assert!(obs.ok, "{}", obs.text);

    let outside = concat!(env!("CARGO_MANIFEST_DIR"), "/Cargo.toml").replace('\\', "/");
    let bad = format!("t = text3d(\"A\", font=\"{outside}\", height=5, depth=1)");
    let err = eval_script(&mut strict_scene_rooted(), Dialect::Pipe, &bad).unwrap_err();
    assert!(err.contains("escapes allowed directory"), "{err}");
}

#[cfg(feature = "text-font")]
fn strict_scene_rooted() -> Scene {
    let mut s = strict_scene();
    s.fs_import_root = Some(std::path::PathBuf::from(FONT_DIR));
    s
}

#[cfg(feature = "text-font")]
#[test]
fn pipe_font_sandboxed_without_asset() {
    let mut s = strict_scene();
    s.allow_fs_import = false;
    let err = eval_script(
        &mut s,
        Dialect::Pipe,
        "t = text3d(\"A\", font=\"Hack-Regular.ttf\")",
    )
    .unwrap_err();
    assert!(err.contains("filesystem import disabled"), "{err}");
}

#[cfg(feature = "text-font")]
#[test]
fn pipe_missing_glyph_and_bad_align() {
    let mut s = strict_scene();
    s.insert_asset("Hack-Regular.ttf", hack_bytes());
    let err = eval_script(
        &mut s,
        Dialect::Pipe,
        "t = text3d(\"A中\", font=\"Hack-Regular.ttf\")",
    )
    .unwrap_err();
    assert!(
        err.contains("text3d: unsupported character(s) '中' (not in font 'Hack-Regular.ttf')"),
        "{err}"
    );
    let err = eval_script(
        &mut s,
        Dialect::Pipe,
        "t = text3d(\"A\", font=\"Hack-Regular.ttf\", align=\"middle\")",
    )
    .unwrap_err();
    assert!(
        err.contains("text3d: align must be left, center or right"),
        "{err}"
    );
}

/// Random multi-line texts with tight line spacing: lines overlap, contours cross, glyphs touch.
/// Every result must pass strict mode (or hit the documented 32-hole cap), never a bad solid.
#[cfg(feature = "text-font")]
#[test]
fn pipe_font_fuzz_overlapping_lines_strict() {
    let bytes = hack_bytes();
    let chars: Vec<char> = (0x21u32..0x7f)
        .chain(0xa1..0x17f)
        .filter_map(char::from_u32)
        .filter(|c| !c.is_control() && *c != '"' && *c != '\\' && *c != '\u{ad}')
        .collect();
    let mut seed: u64 = 0x2545_f491_4f6c_dd1d;
    let mut rnd = |n: usize| -> usize {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed % n as u64) as usize
    };
    for case in 0..40 {
        let lines: Vec<String> = (0..2 + rnd(4))
            .map(|_| (0..1 + rnd(10)).map(|_| chars[rnd(chars.len())]).collect())
            .collect();
        let text = lines.join("\\n");
        let ls = [0.15, 0.3, 0.5, 0.8][rnd(4)];
        let mut s = strict_scene();
        s.insert_asset("Hack-Regular.ttf", bytes.clone());
        let src = format!("t = text3d(\"{text}\", font=\"Hack-Regular.ttf\", height=7, depth=1.5, line_spacing={ls})");
        match eval_script(&mut s, Dialect::Pipe, &src) {
            Ok(obs) => assert!(obs.ok, "case {case}: {}", obs.text),
            Err(e) => assert!(e.contains("more than 32 holes"), "case {case} {src}: {e}"),
        }
    }
}

#[test]
fn pipe_align_without_font_rejected() {
    for src in [
        "t = text3d(\"AB\", align=\"left\")",
        "t = text3d(\"AB\", line_spacing=2)",
    ] {
        let err = eval_script(&mut strict_scene(), Dialect::Pipe, src).unwrap_err();
        assert!(err.contains("align=/line_spacing= require font="), "{err}");
    }
    // chamfer is not supported (yet): still an unknown keyword.
    let err = eval_script(
        &mut strict_scene(),
        Dialect::Pipe,
        "t = text3d(\"AB\", chamfer=0.1)",
    )
    .unwrap_err();
    assert!(err.contains("unknown keyword argument 'chamfer'"), "{err}");
}

#[test]
fn pipe_block_text_identical() {
    let mut s = strict_scene();
    let obs = eval_script(
        &mut s,
        Dialect::Pipe,
        "p = text3d(\"AB-12\", height=0.5, depth=0.1)",
    )
    .unwrap();
    assert!(obs.ok, "{}", obs.text);
    let core = sculta_core::primitives::make_text_3d("AB-12", 0.5, 0.1, 1).unwrap();
    let m = s.get_part("p").unwrap();
    assert_eq!(m.verts.len(), core.verts.len());
    assert!(m
        .verts
        .iter()
        .zip(&core.verts)
        .all(|(a, b)| a.x.to_bits() == b.x.to_bits()
            && a.y.to_bits() == b.y.to_bits()
            && a.z.to_bits() == b.z.to_bits()));
    assert!(m
        .faces
        .iter()
        .zip(&core.faces)
        .all(|(a, b)| a.verts == b.verts && a.tags == b.tags));
    // The block font still has no escape processing.
    let err = eval_script(&mut strict_scene(), Dialect::Pipe, "p = text3d(\"A\\nB\")").unwrap_err();
    assert!(
        err.contains("text3d: unsupported character(s) '\\'"),
        "{err}"
    );
}

#[cfg(not(feature = "text-font"))]
#[test]
fn pipe_font_feature_off_error() {
    let err = eval_script(
        &mut strict_scene(),
        Dialect::Pipe,
        "t = text3d(\"A\", font=\"f.ttf\")",
    )
    .unwrap_err();
    assert!(
        err.contains(
            "font= is not available in this build (compiled without the 'text-font' feature)"
        ),
        "{err}"
    );
}

#[test]
fn spec_advertises_font_only_with_feature() {
    let on = cfg!(feature = "text-font");
    assert_eq!(sculta_lang::TEXT_FONT, on);
    assert_eq!(sculta_lang::SPEC_PIPE.contains("font="), on);
    assert_eq!(sculta_lang::spec_topic("text").is_ok(), on);
    assert_eq!(sculta_lang::SPEC_TOPICS.ends_with("|text"), on);
    if !on {
        // Default builds keep the v0.4.6 spec text (and so the MCP schema / token budget) unchanged.
        assert!(sculta_lang::SPEC_PIPE.contains("text3d(\"T\",height=,depth=)\n"));
        assert!(sculta_lang::SPEC_PIPE.ends_with("scene(group,inst)"));
    }
}

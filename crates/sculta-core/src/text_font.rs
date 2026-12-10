//! `text3d(font=...)`: watertight 3D text from TrueType / OpenType outlines.
//!
//! Outlines are read with `ttf-parser`, flattened with Wang's bound, resolved under the
//! NONZERO fill rule over the whole text (`fill2d`), and every resulting region is extruded
//! with the ear-clipping hole extruder. Layout uses advance widths only (no kerning/shaping).
//! `height` is the cap height (like the built-in block font); descenders extend below it.

use crate::curves::make_extrude_2d_with_holes;
use crate::fill2d::{resolve_nonzero_2d, Region2d};
use crate::invariants::MeshInvariants;
use crate::mesh::PolyMesh;
use ttf_parser::{Face, GlyphId, OutlineBuilder};

/// Horizontal alignment of the lines of a multi-line text block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextAlign {
    Left,
    Center,
    Right,
}

impl TextAlign {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "left" => Ok(TextAlign::Left),
            "center" | "centre" => Ok(TextAlign::Center),
            "right" => Ok(TextAlign::Right),
            _ => Err("text3d: align must be left, center or right".into()),
        }
    }
}

/// Options for [`make_text_3d_font`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FontTextOpts {
    /// Cap height in model units.
    pub height: f64,
    /// Extrusion depth (z in `[0, depth]`).
    pub depth: f64,
    pub align: TextAlign,
    /// Baseline-to-baseline distance in em (CSS-like `line-height`).
    pub line_spacing: f64,
}

impl Default for FontTextOpts {
    fn default() -> Self {
        Self {
            height: 0.5,
            depth: 0.1,
            align: TextAlign::Center,
            line_spacing: 1.2,
        }
    }
}

pub const MAX_FONT_TEXT_CHARS: usize = 512;
pub const MAX_FONT_TEXT_LINES: usize = 16;
/// Upper bound on flattened outline vertices for one text (keeps triangulation bounded).
const MAX_OUTLINE_POINTS: usize = 400_000;

/// Contour collector that flattens quadratic / cubic segments (Wang's formula).
struct Flattener {
    tol: f64,
    off: (f64, f64),
    cur: Vec<(f64, f64)>,
    contours: Vec<Vec<(f64, f64)>>,
    points: usize,
}

impl Flattener {
    fn pt(&self, x: f32, y: f32) -> (f64, f64) {
        (f64::from(x) + self.off.0, f64::from(y) + self.off.1)
    }
    fn last(&self) -> (f64, f64) {
        self.cur.last().copied().unwrap_or(self.off)
    }
    fn finish(&mut self) {
        let c = std::mem::take(&mut self.cur);
        if c.len() >= 3 {
            self.points += c.len();
            self.contours.push(c);
        }
    }
    fn segments(&self, d: f64) -> usize {
        ((d / self.tol).sqrt().ceil() as usize).clamp(1, 32)
    }
}

fn norm(v: (f64, f64)) -> f64 {
    v.0.hypot(v.1)
}

impl OutlineBuilder for Flattener {
    fn move_to(&mut self, x: f32, y: f32) {
        self.finish();
        let p = self.pt(x, y);
        self.cur.push(p);
    }
    fn line_to(&mut self, x: f32, y: f32) {
        let p = self.pt(x, y);
        self.cur.push(p);
    }
    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        let p0 = self.last();
        let p1 = self.pt(x1, y1);
        let p2 = self.pt(x, y);
        let dd = norm((p0.0 - 2.0 * p1.0 + p2.0, p0.1 - 2.0 * p1.1 + p2.1));
        let n = self.segments(0.25 * dd);
        for i in 1..=n {
            let t = i as f64 / n as f64;
            let u = 1.0 - t;
            self.cur.push((
                u * u * p0.0 + 2.0 * u * t * p1.0 + t * t * p2.0,
                u * u * p0.1 + 2.0 * u * t * p1.1 + t * t * p2.1,
            ));
        }
    }
    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x: f32, y: f32) {
        let p0 = self.last();
        let p1 = self.pt(x1, y1);
        let p2 = self.pt(x2, y2);
        let p3 = self.pt(x, y);
        let d1 = norm((p0.0 - 2.0 * p1.0 + p2.0, p0.1 - 2.0 * p1.1 + p2.1));
        let d2 = norm((p1.0 - 2.0 * p2.0 + p3.0, p1.1 - 2.0 * p2.1 + p3.1));
        let n = self.segments(0.75 * d1.max(d2));
        for i in 1..=n {
            let t = i as f64 / n as f64;
            let u = 1.0 - t;
            let (a, b, c, d) = (u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t);
            self.cur.push((
                a * p0.0 + b * p1.0 + c * p2.0 + d * p3.0,
                a * p0.1 + b * p1.1 + c * p2.1 + d * p3.1,
            ));
        }
    }
    fn close(&mut self) {
        self.finish();
    }
}

fn quote_chars(chars: &[char]) -> String {
    chars
        .iter()
        .map(|c| {
            if c.is_control() {
                format!("'{}'", c.escape_default())
            } else {
                format!("'{c}'")
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

/// Canonical compositions (NFC) of the Latin letters in U+00C0..U+017F:
/// `(combining mark, bases, composed)`, so decomposed input such as `a` + U+0308 uses the `ä` glyph.
const LATIN_COMPOSE: &[(char, &str, &str)] = &[
    ('\u{0300}', "AEIOUaeiou", "ÀÈÌÒÙàèìòù"),
    (
        '\u{0301}',
        "AEIOUYaeiouyCcLlNnRrSsZz",
        "ÁÉÍÓÚÝáéíóúýĆćĹĺŃńŔŕŚśŹź",
    ),
    (
        '\u{0302}',
        "AEIOUaeiouCcGgHhJjSsWwYy",
        "ÂÊÎÔÛâêîôûĈĉĜĝĤĥĴĵŜŝŴŵŶŷ",
    ),
    ('\u{0303}', "ANOanoIiUu", "ÃÑÕãñõĨĩŨũ"),
    ('\u{0308}', "AEIOUaeiouyY", "ÄËÏÖÜäëïöüÿŸ"),
    ('\u{030a}', "AaUu", "ÅåŮů"),
    ('\u{0327}', "CcGgKkLlNnRrSsTt", "ÇçĢģĶķĻļŅņŖŗŞşŢţ"),
    ('\u{030c}', "CcDdEeLlNnRrSsTtZz", "ČčĎďĚěĽľŇňŘřŠšŤťŽž"),
];

/// Composes `base + combining mark` pairs from [`LATIN_COMPOSE`]; everything else passes through.
fn compose_latin(line: &str) -> Vec<char> {
    let mut out: Vec<char> = Vec::with_capacity(line.len());
    for ch in line.chars() {
        let composed = out.last().and_then(|&base| {
            let (_, bases, comp) = LATIN_COMPOSE.iter().find(|(m, _, _)| *m == ch)?;
            comp.chars().nth(bases.chars().position(|b| b == base)?)
        });
        match (composed, out.last_mut()) {
            (Some(c), Some(last)) => *last = c,
            _ => out.push(ch),
        }
    }
    out
}

/// Split into lines: a real newline, `\r\n`, and the two characters `\` `n` all break a line.
/// Decomposed Latin letters are composed first (see [`compose_latin`]).
fn split_lines(text: &str) -> Vec<Vec<char>> {
    let norm = text.replace("\r\n", "\n").replace("\\n", "\n");
    norm.split('\n').map(compose_latin).collect()
}

/// 2D layout in model units: nonzero-resolved regions, positioned, before extrusion.
pub fn layout_text_regions(
    font_data: &[u8],
    font_label: &str,
    text: &str,
    opts: &FontTextOpts,
) -> Result<Vec<Region2d>, String> {
    if text.trim().is_empty() {
        return Err("text3d requires non-empty text".into());
    }
    let lines = split_lines(text);
    let n_chars: usize = lines.iter().map(Vec::len).sum();
    if n_chars > MAX_FONT_TEXT_CHARS {
        return Err(format!(
            "text3d exceeds maximum of {MAX_FONT_TEXT_CHARS} characters"
        ));
    }
    if lines.len() > MAX_FONT_TEXT_LINES {
        return Err(format!(
            "text3d exceeds maximum of {MAX_FONT_TEXT_LINES} lines"
        ));
    }
    let FontTextOpts {
        height,
        depth,
        align,
        line_spacing,
    } = *opts;
    if !height.is_finite() || !depth.is_finite() || height <= 1e-5 || depth <= 1e-5 {
        return Err("text3d height and depth must be positive".into());
    }
    if !line_spacing.is_finite() || line_spacing <= 0.0 || line_spacing > 10.0 {
        return Err("text3d line_spacing must be in (0, 10]".into());
    }
    let face = Face::parse(font_data, 0)
        .map_err(|e| format!("text3d: cannot parse font '{font_label}': {e}"))?;

    // Map every character to a glyph, refusing missing ones by name.
    let mut unsupported: Vec<char> = Vec::new();
    let mut glyph_lines: Vec<Vec<GlyphId>> = Vec::with_capacity(lines.len());
    for line in &lines {
        let mut gl = Vec::with_capacity(line.len());
        for &ch in line {
            let lookup = if ch == '\t' { ' ' } else { ch };
            match face.glyph_index(lookup) {
                Some(g) if !lookup.is_control() => gl.push(g),
                _ => {
                    if !unsupported.contains(&ch) {
                        unsupported.push(ch);
                    }
                }
            }
        }
        glyph_lines.push(gl);
    }
    if !unsupported.is_empty() {
        return Err(format!(
            "text3d: unsupported character(s) {} (not in font '{font_label}')",
            quote_chars(&unsupported)
        ));
    }

    let upm = f64::from(face.units_per_em().max(1));
    let cap = face
        .capital_height()
        .map(f64::from)
        .filter(|&c| c > 0.0)
        .or_else(|| {
            let h = face.glyph_index('H')?;
            let bb = face.glyph_bounding_box(h)?;
            Some(f64::from(bb.y_max)).filter(|&y| y > 0.0)
        })
        .unwrap_or(0.7 * upm);
    let scale = height / cap;
    let tol_fu = 0.0025 * cap;
    let pitch = line_spacing * upm;

    let widths: Vec<f64> = glyph_lines
        .iter()
        .map(|gl| {
            gl.iter()
                .map(|&g| f64::from(face.glyph_hor_advance(g).unwrap_or(0)))
                .sum()
        })
        .collect();
    let block_w = widths.iter().copied().fold(0.0, f64::max);

    let mut fl = Flattener {
        tol: tol_fu,
        off: (0.0, 0.0),
        cur: Vec::new(),
        contours: Vec::new(),
        points: 0,
    };
    for (li, gl) in glyph_lines.iter().enumerate() {
        let x0 = match align {
            TextAlign::Left => 0.0,
            TextAlign::Center => 0.5 * (block_w - widths[li]),
            TextAlign::Right => block_w - widths[li],
        };
        let base_y = -(li as f64) * pitch;
        let mut pen = x0;
        for &g in gl {
            fl.off = (pen, base_y);
            if face.outline_glyph(g, &mut fl).is_some() {
                fl.finish();
            } else {
                fl.cur.clear();
            }
            if fl.points > MAX_OUTLINE_POINTS {
                return Err("text3d outline too complex".into());
            }
            pen += f64::from(face.glyph_hor_advance(g).unwrap_or(0));
        }
    }
    if fl.contours.is_empty() {
        return Err("text3d produced no visible glyphs".into());
    }

    let regions =
        resolve_nonzero_2d(&fl.contours, tol_fu * 1e-3).map_err(|e| format!("text3d: {e}"))?;
    if regions.is_empty() {
        return Err("text3d produced no visible glyphs".into());
    }
    let n_lines = lines.len() as f64;
    let cx = 0.5 * block_w;
    let cy = 0.5 * (cap - (n_lines - 1.0) * pitch);
    let to_model = |r: &[(f64, f64)]| -> Vec<(f64, f64)> {
        r.iter()
            .map(|&(x, y)| ((x - cx) * scale, (y - cy) * scale))
            .collect()
    };
    Ok(regions
        .iter()
        .map(|r| Region2d {
            outer: to_model(&r.outer),
            holes: r.holes.iter().map(|h| to_model(h)).collect(),
        })
        .collect())
}

/// Watertight 3D text from a TTF/OTF font, centred in XY, resting on z in `[0, depth]`.
pub fn make_text_3d_font(
    font_data: &[u8],
    font_label: &str,
    text: &str,
    opts: &FontTextOpts,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let regions = layout_text_regions(font_data, font_label, text, opts)?;
    let mut out = PolyMesh::new();
    for r in &regions {
        if r.holes.len() > 32 {
            return Err(
                "text3d: merged outline has more than 32 holes (increase line_spacing)".into(),
            );
        }
        let m = make_extrude_2d_with_holes(&r.outer, &r.holes, 0.0, opts.depth, op_id)
            .map_err(|e| format!("text3d: {e}"))?;
        // Each region must be a closed 2-manifold on its own, so `--no-strict` never emits a bad cap.
        let inv = MeshInvariants::compute(&m);
        if !inv.watertight || inv.non_manifold_edges > 0 || inv.boundary_edges > 0 {
            return Err(format!(
                "text3d: could not triangulate an outline as a closed solid (NM={}, B={}); try another height or line_spacing",
                inv.non_manifold_edges, inv.boundary_edges
            ));
        }
        out.append_mesh(&m);
    }
    if out.faces.is_empty() {
        return Err("text3d produced no visible glyphs".into());
    }
    out.tag_all_faces("text");
    Ok(out)
}

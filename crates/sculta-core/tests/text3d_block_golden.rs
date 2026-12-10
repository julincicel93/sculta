//! Byte-identity guard for the built-in 5x7 block font of `text3d`: adding font support
//! must not change a single vertex, face, tag or error string of the font-less path.
use sculta_core::mesh::PolyMesh;
use sculta_core::primitives::make_text_3d;

/// FNV-1a 64 over vertex bit patterns, face vertex indices, op ids and tags.
fn mesh_digest(m: &PolyMesh) -> u64 {
    const PRIME: u64 = 0x0000_0100_0000_01b3;
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut feed = |bytes: &[u8]| {
        for &b in bytes {
            h ^= u64::from(b);
            h = h.wrapping_mul(PRIME);
        }
    };
    feed(&(m.verts.len() as u64).to_le_bytes());
    for v in &m.verts {
        for c in [v.x, v.y, v.z] {
            feed(&c.to_bits().to_le_bytes());
        }
    }
    feed(&(m.faces.len() as u64).to_le_bytes());
    for f in &m.faces {
        feed(&(f.verts.len() as u64).to_le_bytes());
        for &vi in &f.verts {
            feed(&(vi as u64).to_le_bytes());
        }
        feed(&f.op_id.to_le_bytes());
        for t in &f.tags {
            feed(t.as_bytes());
            feed(&[0xff]);
        }
    }
    h
}

const GOLDEN_SCULTA: u64 = 0x15ae_6b5e_9dec_15ee;
const GOLDEN_MIXED: u64 = 0x6e18_212a_6e21_3bc3;

#[test]
fn block_text_digest_unchanged() {
    let a = mesh_digest(&make_text_3d("SCULTA", 0.5, 0.1, 1).unwrap());
    let b = mesh_digest(&make_text_3d("AB-12 :._", 1.0, 0.2, 1).unwrap());
    assert_eq!(a, GOLDEN_SCULTA, "block text3d 'SCULTA' geometry changed");
    assert_eq!(b, GOLDEN_MIXED, "block text3d 'AB-12 :._' geometry changed");
}

#[test]
fn block_text_errors_unchanged() {
    let err = |s: &str, h: f64, d: f64| make_text_3d(s, h, d, 1).unwrap_err();
    assert_eq!(err("", 0.5, 0.1), "text3d requires non-empty text");
    assert_eq!(err("   ", 0.5, 0.1), "text3d requires non-empty text");
    assert_eq!(
        err(&"A".repeat(65), 0.5, 0.1),
        "text3d exceeds maximum of 64 characters"
    );
    assert_eq!(
        err("A!B", 0.5, 0.1),
        "text3d: unsupported character(s) '!' (the built-in font has A-Z, 0-9, space and - . _ : only)"
    );
    assert_eq!(
        err("AB", f64::NAN, 0.1),
        "text3d height and depth must be positive"
    );
    assert_eq!(
        err("AB", 0.5, f64::INFINITY),
        "text3d height and depth must be positive"
    );
    // The block font has no escape processing: a literal backslash stays unsupported.
    assert_eq!(
        err("A\\nB", 0.5, 0.1),
        "text3d: unsupported character(s) '\\' (the built-in font has A-Z, 0-9, space and - . _ : only)"
    );
}

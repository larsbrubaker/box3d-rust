//! Bridge between portable Rust recordings and the upstream 8.11 stream.
//! Occupied C pools contain
//! raw C structs, so never reinterpret those bytes as Rust snapshot records.
use super::*;
mod seed;

/// Import an upstream 8.11 recording.
pub fn import_upstream(data: &[u8]) -> Option<Vec<u8>> {
    convert(data, true)
}
/// Export a portable recording to upstream 8.11.
/// Returns None if the recording requires Rust-only per-axis body locks.
pub fn export_upstream(data: &[u8]) -> Option<Vec<u8>> {
    convert(data, false)
}

fn emit(out: &mut Vec<u8>, op: u8, payload: &[u8]) -> Option<()> {
    if payload.len() > 0xffffff {
        return None;
    }
    out.push(op);
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes()[..3]);
    out.extend_from_slice(payload);
    Some(())
}
fn convert(data: &[u8], import: bool) -> Option<Vec<u8>> {
    let mut h = RecHeader::from_bytes(data)?;
    let rust = (REC_VERSION_MAJOR, REC_VERSION_MINOR);
    let upstream = (8, 11);
    let (from, to) = if import {
        (upstream, rust)
    } else {
        (rust, upstream)
    };
    if h.magic != REC_MAGIC
        || h.big_endian != 0
        || h.pointer_width != 8
        || (h.version_major, h.version_minor) != from
    {
        return None;
    }
    let start = 48usize.checked_add(usize::try_from(h.snapshot_size).ok()?)?;
    let end = usize::try_from(h.registry_offset).ok()?;
    if h.registry_offset.checked_add(h.registry_byte_count)? != data.len() as u64 {
        return None;
    }
    let mut stream = data.get(start..end)?;
    let image = data.get(48..start)?;
    let mut out = data.get(..48 + 113)?.to_vec();
    let seed = out.get_mut(48..)?;
    if seed[..4] != SNAP_MAGIC.to_le_bytes() {
        return None;
    }
    let double = cfg!(feature = "double-precision");
    let c_hash = if double { 1424503564u32 } else { 3843038152 };
    let rs_hash = snapshot::compute_layout_hash();
    let (version, hash, new_version, new_hash) = if import {
        (12u32, c_hash, SNAP_VERSION, rs_hash)
    } else {
        (SNAP_VERSION, rs_hash, 12u32, c_hash)
    };
    if seed[4..8] != version.to_le_bytes()
        || seed[8..12] != hash.to_le_bytes()
        || (seed[12] & 2 != 0) != double
    {
        return None;
    }
    seed[4..8].copy_from_slice(&new_version.to_le_bytes());
    seed[8..12].copy_from_slice(&new_hash.to_le_bytes());
    out.extend_from_slice(&seed::pools(image.get(113..)?, import)?);
    h.snapshot_size = (out.len() - 48) as u64;
    while !stream.is_empty() {
        let frame = u32::from_le_bytes(stream.get(..4)?.try_into().ok()?);
        let op = frame as u8;
        let n = (frame >> 8) as usize;
        let p = stream.get(4..4 + n)?;
        stream = &stream[4 + n..];
        match RecOp::from_u8(op) {
            Some(kind @ (RecOp::CreateBody | RecOp::BodySetMotionLocks)) => {
                // BodyDef ends with six other booleans and the returned body id.
                let tail = if kind == RecOp::CreateBody { 14 } else { 0 };
                let at = n.checked_sub(tail + if import { 1 } else { 6 })?;
                if at < 8 {
                    return None;
                }
                let mut v = p[..at].to_vec();
                if import {
                    let b = p[at];
                    v.extend_from_slice(&[0, 0, 0, b, b, b]);
                } else {
                    let b = p[at + 3];
                    if p[at..at + 6] != [0, 0, 0, b, b, b] {
                        return None;
                    }
                    v.push(b);
                }
                v.extend_from_slice(&p[n - tail..]);
                emit(&mut out, op, &v)?;
            }
            Some(RecOp::CreateRevoluteJoint) => {
                // v8 embeds maxSpringTorque after dampingRatio. v6 records a setter.
                if n != if import { 148 } else { 144 } {
                    return None;
                }
                let mut v = p[..118].to_vec();
                if import {
                    v.extend_from_slice(&p[122..]);
                    emit(&mut out, op, &v)?;
                    let mut setter = p[n - 8..].to_vec();
                    setter.extend_from_slice(&p[118..122]);
                    emit(
                        &mut out,
                        RecOp::RevoluteJointSetMaxSpringTorque as u8,
                        &setter,
                    )?;
                } else {
                    v.extend_from_slice(&f32::MAX.to_le_bytes());
                    v.extend_from_slice(&p[118..]);
                    emit(&mut out, op, &v)?;
                }
            }
            _ => emit(&mut out, op, p)?,
        }
    }
    (h.version_major, h.version_minor) = to;
    h.registry_offset = out.len() as u64;
    out[..48].copy_from_slice(&h.to_bytes());
    out.extend_from_slice(&data[end..]);
    Some(out)
}

#[cfg(all(test, target_pointer_width = "64"))]
#[test]
fn upstream_reference_replays_and_seeks() {
    #[cfg(feature = "double-precision")]
    let bytes = include_bytes!("fixtures/upstream64.b3rec");
    #[cfg(not(feature = "double-precision"))]
    let bytes = include_bytes!("fixtures/upstream32.b3rec");
    #[cfg(feature = "double-precision")]
    let populated = include_bytes!("fixtures/populated64.b3rec");
    #[cfg(not(feature = "double-precision"))]
    let populated = include_bytes!("fixtures/populated32.b3rec");
    for bytes in [bytes.as_slice(), populated.as_slice()] {
        check(bytes);
    }
}
#[cfg(all(test, target_pointer_width = "64"))]
fn check(bytes: &[u8]) {
    let portable = import_upstream(bytes).unwrap();
    let exported = export_upstream(&portable).unwrap();
    if let Ok(path) = std::env::var("BOX3D_EXPORT_TRACE") {
        std::fs::write(path, &exported).unwrap();
    }
    for d in [bytes, &exported] {
        let mut p = RecPlayer::create(d, 2).unwrap();
        assert_eq!(p.get_frame_count(), 5);
        while p.step_frame() {}
        assert!(!p.has_diverged());
        assert_eq!(p.get_frame(), 5);
        p.restart();
        p.seek_frame(3);
        assert_eq!(p.get_frame(), 3);
        assert!(!p.has_diverged());
    }
}

//! Box3D snapshot v12, 64-bit little endian. Maps are ranges in the C
//! struct, listed in portable snapshot order. Padding and host pointers
//! are never carried over to the destination.
use crate::{body::body_flags, constants::GRAPH_COLOR_COUNT, contact::contact_flags};
use std::ops::Range;
fn word(data: &[u8], i: usize) -> Option<u32> {
    Some(u32::from_le_bytes(data.get(i..i + 4)?.try_into().ok()?))
}
struct Codec<'a> {
    input: &'a [u8],
    out: Vec<u8>,
    import: bool,
}
impl<'a> Codec<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let v = self.input.get(..n)?;
        self.input = &self.input[n..];
        Some(v)
    }
    fn copy(&mut self, n: usize) -> Option<()> {
        let v = self.take(n)?;
        self.out.extend_from_slice(v);
        Some(())
    }
    fn count(&mut self) -> Option<usize> {
        let n = word(self.input, 0)? as usize;
        self.copy(4)?;
        (n <= self.input.len()).then_some(n)
    }
    fn array(&mut self, width: usize) -> Option<()> {
        let n = self.count()?;
        self.copy(n.checked_mul(width)?)
    }
    fn record(&mut self, size: usize, ranges: &[Range<usize>]) -> Option<()> {
        if self.import {
            let raw = self.take(size)?;
            for range in ranges {
                self.out.extend_from_slice(&raw[range.clone()]);
            }
        } else {
            let start = self.out.len();
            self.out.resize(start + size, 0);
            for range in ranges {
                let bytes = self.take(range.len())?;
                self.out[start + range.start..start + range.end].copy_from_slice(bytes);
            }
        }
        Some(())
    }
    fn padded(&mut self, size: usize, used: usize) -> Option<()> {
        self.record(size, std::slice::from_ref(&(0..used)))
    }
    fn flags(&mut self, offset: usize) -> Option<()> {
        let v = word(&self.out, offset)?;
        let converted = if self.import {
            ((v & !1) << 5) | ((v & 1) * body_flags::FIXED_ROTATION)
        } else {
            let lock = v & body_flags::ALL_LOCKS;
            if lock != 0 && lock != body_flags::FIXED_ROTATION {
                return None;
            }
            (v >> 5 & !1) | u32::from(lock != 0)
        };
        self.out[offset..offset + 4].copy_from_slice(&converted.to_le_bytes());
        Some(())
    }
    fn solver_set(&mut self) -> Option<()> {
        self.copy(4)?;
        for _ in 0..self.count()? {
            let start = self.out.len();
            let double = cfg!(feature = "double-precision");
            if double {
                self.record(296, &[0..64, 84..100, 104..276, 68..84, 276..292, 64..68])?;
            } else {
                self.record(252, &[0..40, 60..236, 44..60, 236..252, 40..44])?;
            }
            self.flags(if self.import {
                self.out.len() - 4
            } else {
                start + if double { 64 } else { 40 }
            })?;
        }
        for _ in 0..self.count()? {
            let start = self.out.len();
            self.record(64, &[0..12, 16..28, 32..44, 48..64, 44..48])?;
            self.flags(start + if self.import { 52 } else { 44 })?;
        }
        self.joints()?;
        self.array(4)?;
        self.array(4)
    }
    fn joints(&mut self) -> Option<()> {
        // b3JointSim prefix, alignment gap, and 276-byte tagged union.
        for _ in 0..self.count()? {
            let ty = word(self.input, 12)?;
            self.padded(184, 181)?;
            if self.import {
                self.out
                    .extend_from_slice(&if ty == 5 { 13u32 } else { ty }.to_le_bytes());
            } else {
                let tag = word(self.take(4)?, 0)?;
                if ty == 5 && tag == 5 {
                    self.record(276, &[0..44, 48..203])?;
                    let at = self.out.len() - 276 + 44;
                    self.out[at..at + 4].copy_from_slice(&f32::MAX.to_le_bytes());
                    continue;
                }
                if tag != if ty == 5 { 13 } else { ty } {
                    return None;
                }
            }
            match ty {
                5 => self.record(276, &[44..48, 0..44, 48..203])?,
                11 => self.record(276, &[120..124, 68..88, 112..120, 0..68, 88..112, 124..125])?,
                12 => self.record(
                    276,
                    &[
                        12..88,
                        228..236,
                        216..228,
                        272..273,
                        88..96,
                        0..12,
                        96..132,
                        144..156,
                        132..144,
                        180..216,
                        156..180,
                        236..272,
                    ],
                )?,
                _ => self.padded(
                    276,
                    *[96, 115, 0, 240, 231, 0, 260, 176, 210, 60, 120].get(ty as usize)?,
                )?,
            }
        }
        Some(())
    }
    fn shapes(&mut self) -> Option<Vec<u32>> {
        let mut kinds = vec![];
        for _ in 0..self.count()? {
            let at = self.out.len();
            self.record(208, &[0..24, 28..76, 80..116, 128..148, 152..175, 24..28])?;
            let material_count = self.count()?;
            if !self.import {
                self.out[at + 76..at + 80].copy_from_slice(&(material_count as i32).to_le_bytes());
            }
            for _ in 0..material_count {
                self.padded(40, 36)?;
            }
            let kind = word(self.input, 0)?;
            kinds.push(kind);
            self.copy(4)?;
            let size = match kind {
                0 => 28,
                1..=3 => 4,
                4 | 5 => 16,
                u32::MAX => 0,
                _ => return None,
            };
            self.copy(size)?;
        }
        Some(kinds)
    }
    fn contacts(&mut self, kinds: &[u32]) -> Option<()> {
        for i in 0..self.count()? {
            let start = self.out.len();
            let live = word(self.input, 56)? as usize == i;
            let mesh = word(self.input, 68)? & contact_flags::SIM_MESH_CONTACT != 0;
            let a = word(self.input, 36)? as usize;
            let b = word(self.input, 40)? as usize;
            let simplex =
                matches!(kinds.get(b), Some(0 | 5)) || matches!(kinds.get(a), Some(0 | 5));
            let fields = [0..72, 84..148, 192..212];
            if self.import {
                let raw = self.take(216)?;
                for r in fields {
                    self.out.extend_from_slice(&raw[r]);
                }
                self.out.push(mesh as u8);
                if mesh {
                    self.out.extend_from_slice(&raw[168..192]);
                } else {
                    self.out.push(simplex as u8);
                    self.out
                        .extend_from_slice(&raw[152..if simplex { 166 } else { 160 }]);
                }
                self.out.extend_from_slice(&raw[212..216]);
            } else {
                self.record(216, &fields)?;
                let tag = self.take(1)?[0];
                let r = match tag {
                    0 => 152..if self.take(1)?[0] == 1 { 166 } else { 160 },
                    1 => 168..192,
                    _ => return None,
                };
                let v = self.take(r.len())?;
                self.out[start + r.start..start + r.end].copy_from_slice(v);
                let gen = self.take(4)?;
                self.out[start + 212..start + 216].copy_from_slice(gen);
                let count = self.input.get(..4)?;
                self.out[start + 80..start + 84].copy_from_slice(count);
            }
            for _ in 0..self.count()? {
                for _ in 0..4 {
                    self.record(56, &[0..28, 40..44, 28..40, 44..55])?;
                }
                self.copy(44)?;
            }
            if live && mesh {
                for _ in 0..self.count()? {
                    self.copy(4)?;
                    let simple = if self.import {
                        self.out.push(simplex as u8);
                        simplex
                    } else {
                        self.take(1)?[0] == 1
                    };
                    self.padded(16, if simple { 14 } else { 8 })?;
                }
            }
        }
        Some(())
    }
}

pub(super) fn pools(input: &[u8], import: bool) -> Option<Vec<u8>> {
    let mut c = Codec {
        input,
        out: vec![],
        import,
    };
    for _ in 0..6 {
        c.copy(4)?;
        c.array(4)?;
    }
    for _ in 0..c.count()? {
        c.solver_set()?;
    }
    for _ in 0..c.count()? {
        let start = c.out.len();
        c.padded(96, 94)?;
        c.flags(start + 80)?;
    }
    let kinds = c.shapes()?;
    c.array(24)?;
    c.contacts(&kinds)?;
    for _ in 0..c.count()? {
        c.padded(72, 67)?;
    }
    for _ in 0..c.count()? {
        c.copy(4)?;
        for _ in 0..3 {
            for _ in 0..c.count()? {
                c.padded(8, 6)?;
            }
        }
    }
    for _ in 0..c.count()? {
        c.copy(16)?;
        c.array(4)?;
        c.array(12)?;
        c.array(12)?;
    }
    for _ in 0..3 {
        let nodes = word(c.input, 8)? as usize;
        let proxies = word(c.input, 20)? as usize;
        c.copy(32)?;
        c.copy(nodes.checked_mul(36)?)?;
        c.copy(proxies.checked_mul(24)?)?;
    }
    let cap = c.count()?;
    c.copy(4)?;
    c.copy(cap.checked_mul(16)?)?;
    for i in 0..GRAPH_COLOR_COUNT {
        if i != GRAPH_COLOR_COUNT - 1 {
            c.array(8)?;
        }
        c.joints()?;
        c.array(4)?;
        for _ in 0..c.count()? {
            c.padded(12, 10)?;
        }
    }
    for _ in 0..c.count()? {
        c.copy(4)?;
        c.array(1)?;
    }
    c.input.is_empty().then_some(c.out)
}

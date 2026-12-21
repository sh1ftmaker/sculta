//! Animated PNG (APNG) assembly from same-sized PNG frames.
//!
//! Each frame's compressed image data is reused as is: the first frame's `IDAT` chunks become the
//! default image and every later frame goes into `fdAT` chunks, so nothing is decoded or
//! recompressed. Browsers, GitHub READMEs and most image viewers play the result; programs that
//! don't know APNG show the first frame.

/// The header (`IHDR` data) and concatenated `IDAT` data of a PNG.
fn split_png(png: &[u8]) -> Result<([u8; 13], Vec<u8>), String> {
    const SIG: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];
    if png.len() < 8 || png[..8] != SIG {
        return Err("frame is not a PNG".into());
    }
    let mut ihdr = None;
    let mut idat = Vec::new();
    let mut i = 8;
    while i + 12 <= png.len() {
        let len = u32::from_be_bytes([png[i], png[i + 1], png[i + 2], png[i + 3]]) as usize;
        let tag = &png[i + 4..i + 8];
        let data = png.get(i + 8..i + 8 + len).ok_or("truncated PNG chunk")?;
        match tag {
            b"IHDR" => ihdr = Some(<[u8; 13]>::try_from(data).map_err(|_| "bad IHDR")?),
            b"IDAT" => idat.extend_from_slice(data),
            b"IEND" => break,
            _ => {}
        }
        i += 12 + len;
    }
    Ok((ihdr.ok_or("PNG has no IHDR")?, idat))
}

fn crc32(tag: &[u8], data: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in tag.iter().chain(data) {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
        }
    }
    !c
}

fn chunk(out: &mut Vec<u8>, tag: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(tag);
    out.extend_from_slice(data);
    out.extend_from_slice(&crc32(tag, data).to_be_bytes());
}

/// An endlessly looping APNG showing `frames` (PNG files of one size) for `delay_ms` each.
pub fn assemble(frames: &[Vec<u8>], delay_ms: u16) -> Result<Vec<u8>, String> {
    let first = frames.first().ok_or("no frames")?;
    let (ihdr, _) = split_png(first)?;
    let mut out = vec![137, 80, 78, 71, 13, 10, 26, 10];
    chunk(&mut out, b"IHDR", &ihdr);
    let mut actl = Vec::with_capacity(8);
    actl.extend_from_slice(&(frames.len() as u32).to_be_bytes());
    actl.extend_from_slice(&0u32.to_be_bytes());
    chunk(&mut out, b"acTL", &actl);
    let mut seq = 0u32;
    for (k, png) in frames.iter().enumerate() {
        let (h, data) = split_png(png)?;
        if h != ihdr {
            return Err("frames differ in size or colour type".into());
        }
        let mut fctl = Vec::with_capacity(26);
        fctl.extend_from_slice(&seq.to_be_bytes());
        fctl.extend_from_slice(&ihdr[0..8]); // width, height
        fctl.extend_from_slice(&[0; 8]); // x and y offset
        fctl.extend_from_slice(&delay_ms.max(1).to_be_bytes());
        fctl.extend_from_slice(&1000u16.to_be_bytes());
        fctl.extend_from_slice(&[0, 0]); // dispose none, blend source
        chunk(&mut out, b"fcTL", &fctl);
        seq += 1;
        // Keep chunks well under the 2^31 limit and friendly to streaming readers.
        for part in data.chunks(1 << 20) {
            if k == 0 {
                chunk(&mut out, b"IDAT", part);
            } else {
                let mut fdat = Vec::with_capacity(part.len() + 4);
                fdat.extend_from_slice(&seq.to_be_bytes());
                fdat.extend_from_slice(part);
                chunk(&mut out, b"fdAT", &fdat);
                seq += 1;
            }
        }
    }
    chunk(&mut out, b"IEND", &[]);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_png_reference() {
        // CRC of an empty IEND chunk, as in every PNG.
        assert_eq!(crc32(b"IEND", &[]), 0xAE42_6082);
    }

    #[test]
    fn frames_become_fdat_with_sequence_numbers() {
        let mut png = vec![137, 80, 78, 71, 13, 10, 26, 10];
        let mut ihdr = [0u8; 13];
        ihdr[3] = 2;
        ihdr[7] = 2;
        ihdr[8] = 8;
        ihdr[9] = 2;
        chunk(&mut png, b"IHDR", &ihdr);
        chunk(&mut png, b"IDAT", &[1, 2, 3]);
        chunk(&mut png, b"IEND", &[]);
        let a = assemble(&[png.clone(), png.clone(), png], 40).unwrap();
        let tags: Vec<&[u8]> = (8..a.len() - 3)
            .scan(8usize, |next, i| {
                if i != *next {
                    return Some(None);
                }
                let len = u32::from_be_bytes([a[i], a[i + 1], a[i + 2], a[i + 3]]) as usize;
                *next = i + 12 + len;
                Some(Some(&a[i + 4..i + 8]))
            })
            .flatten()
            .collect();
        assert_eq!(
            tags,
            [
                &b"IHDR"[..],
                b"acTL",
                b"fcTL",
                b"IDAT",
                b"fcTL",
                b"fdAT",
                b"fcTL",
                b"fdAT",
                b"IEND"
            ]
        );
    }
}

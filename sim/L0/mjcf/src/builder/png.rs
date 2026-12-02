//! A PNG file's header and image, as MuJoCo 3.5.0's lodepng reads them, for
//! a height field (`builder::mesh`) and a texture (`builder::texture`).
//!
//! The image is decoded by the `image` crate's png, under the `hfields`
//! feature, which some malformed files decode otherwise than lodepng
//! (registry `D-HFIELD-PNG`).

/// The most a PNG's decoding may allocate, 8 GiB: above it the image is
/// refused, "Memory limit exceeded" (registry `D-HFIELD-PNG`). The decoder's
/// own 512 MiB refused images MuJoCo loads, and no limit let it abort on an
/// image whose header claims more pixels than memory holds.
#[cfg(feature = "hfields")]
const DECODE_LIMIT: u64 = 8 << 30;

/// A PNG decoded, as lodepng decodes one (`lodepng_decode`, called from
/// `PNGImage::Load`, `user_objects.cc:79-131`), by the `image` crate's png.
///
/// # Errors
///
/// `error decoding PNG file '<file>': …` where the image does not decode, in
/// the decoder's words; where its decoding would allocate more than
/// [`DECODE_LIMIT`]; where the decoder panics (a palette whose length is not
/// a multiple of 3), "the decoder failed" (registry `D-HFIELD-PNG`).
#[cfg(feature = "hfields")]
pub(super) fn decode(bytes: &[u8], file: &str) -> Result<image::DynamicImage, String> {
    let decoded = std::panic::catch_unwind(|| {
        let mut reader =
            image::ImageReader::with_format(std::io::Cursor::new(bytes), image::ImageFormat::Png);
        let mut limits = image::Limits::default();
        limits.max_alloc = Some(DECODE_LIMIT);
        reader.limits(limits);
        reader.decode()
    });
    match decoded {
        Ok(Ok(image)) => Ok(image),
        Ok(Err(e)) => Err(format!("error decoding PNG file '{file}': {e}")),
        Err(_) => Err(format!(
            "error decoding PNG file '{file}': the decoder failed"
        )),
    }
}

/// A PNG's width and height from its `IHDR`, where lodepng takes the
/// header (`lodepng_inspect`, `lodepng.cpp:4378-4434`): its signature, a
/// first chunk 13 bytes long named `IHDR`, a width and height above 0, a
/// colour type and bit depth lodepng accepts, compression and filter method
/// 0, interlace method 0 or 1, and the chunk's CRC. `None` for a header
/// lodepng refuses.
pub(super) fn dimensions(bytes: &[u8]) -> Option<(u32, u32)> {
    const SIGNATURE: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];
    let header = bytes.get(..33)?;
    let word = |at: usize| {
        u32::from_be_bytes([header[at], header[at + 1], header[at + 2], header[at + 3]])
    };
    let (depth, colour) = (header[24], header[25]);
    let colour_ok = match colour {
        0 => matches!(depth, 1 | 2 | 4 | 8 | 16),
        3 => matches!(depth, 1 | 2 | 4 | 8),
        2 | 4 | 6 => matches!(depth, 8 | 16),
        _ => false,
    };
    let taken = header[..8] == SIGNATURE
        && word(8) == 13
        && &header[12..16] == b"IHDR"
        && word(16) != 0
        && word(20) != 0
        && colour_ok
        && header[26] == 0
        && header[27] == 0
        && header[28] <= 1
        && crc32(&header[12..29]) == word(29);
    taken.then(|| (word(16), word(20)))
}

/// The CRC-32 a PNG chunk carries (ISO 3309, the polynomial `0xEDB88320`).
fn crc32(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(u32::MAX, |crc, &byte| {
        (0..8).fold(crc ^ u32::from(byte), |c, _| {
            if c & 1 == 1 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            }
        })
    })
}

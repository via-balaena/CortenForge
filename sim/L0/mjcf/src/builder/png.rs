//! A PNG file's header and image, as MuJoCo 3.5.0's lodepng reads them.
//!
//! A height field's image (`builder::mesh`) is decoded by the `image`
//! crate's png, under the `hfields` feature, which some malformed files
//! decode otherwise than lodepng (registry `D-HFIELD-PNG`). A texture's
//! (`builder::texture`) is read only as far as lodepng reads it before its
//! image data ([`inspect`], [`pixel_overflow`]; registry `D-TEXTURE`).

/// The most a PNG's decoding may allocate, 8 GiB: above it the image is
/// refused, "Memory limit exceeded" (registry `D-HFIELD-PNG`). The decoder's
/// own 512 MiB refused images MuJoCo loads, and no limit let it abort on an
/// image whose header claims more pixels than memory holds.
#[cfg(feature = "hfields")]
const DECODE_LIMIT: u64 = 8 << 30;

/// A height field's PNG decoded, as lodepng decodes one (`lodepng_decode`,
/// in `PNGImage::Load`, `user_objects.cc:79-131`, from `mjCHField::LoadPNG`,
/// `:4438-4452`), by the `image` crate's png.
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

/// A PNG's header, as lodepng reads it before any of its image data
/// (`lodepng_inspect`, `lodepng.cpp:4374-4436`): its width, height, bit
/// depth and colour type.
pub(super) struct Header {
    /// Its width in pixels.
    pub width: u32,
    /// Its height in pixels.
    pub height: u32,
    depth: u8,
    colour: u8,
}

/// A PNG's header, checked in lodepng's order (`lodepng_inspect`,
/// `lodepng.cpp:4374-4436`): no data; fewer than 33 bytes; its signature;
/// a first chunk not 13 bytes long, then not named `IHDR`; a width or height
/// of 0; a colour type, then a bit depth for it, lodepng does not take
/// (`checkColorValidity`, `:2913-2924`); a compression method, then a filter
/// method, other than 0; an interlace method above 1; then the chunk's CRC.
///
/// # Errors
///
/// lodepng's words for the first fault (`lodepng_error_text`, `:6911-6982`).
pub(super) fn inspect(bytes: &[u8]) -> Result<Header, &'static str> {
    const SIGNATURE: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];
    if bytes.is_empty() {
        return Err("empty input buffer given to decoder. Maybe caused by non-existing file?");
    }
    let Some(header) = bytes.get(..33) else {
        return Err("PNG file is smaller than a PNG header");
    };
    let word = |at: usize| {
        u32::from_be_bytes([header[at], header[at + 1], header[at + 2], header[at + 3]])
    };
    if header[..8] != SIGNATURE {
        return Err("incorrect PNG signature, it's no PNG or corrupted");
    }
    if word(8) != 13 {
        return Err("header chunk must have a size of 13 bytes");
    }
    if &header[12..16] != b"IHDR" {
        return Err("first chunk is not the header chunk");
    }
    let (width, height, depth, colour) = (word(16), word(20), header[24], header[25]);
    if width == 0 || height == 0 {
        return Err("zero width or height is invalid");
    }
    let depth_ok = match colour {
        0 => matches!(depth, 1 | 2 | 4 | 8 | 16),
        3 => matches!(depth, 1 | 2 | 4 | 8),
        2 | 4 | 6 => matches!(depth, 8 | 16),
        _ => return Err("illegal PNG color type or bpp"),
    };
    if !depth_ok {
        return Err("illegal bit depth for this color type given");
    }
    if header[26] != 0 {
        return Err("illegal PNG compression method");
    }
    if header[27] != 0 {
        return Err("illegal PNG filter method");
    }
    if header[28] > 1 {
        return Err("illegal PNG interlace method");
    }
    if crc32(&header[12..29]) != word(29) {
        return Err("invalid CRC encountered (checking CRC can be disabled)");
    }
    Ok(Header {
        width,
        height,
        depth,
        colour,
    })
}

/// Whether lodepng refuses to decode `header`'s image into `channels` bytes
/// a pixel for too many pixels, before it allocates anything
/// (`lodepng_pixel_overflow`, `lodepng.cpp:3102-3119`, called from
/// `decodeGeneric`, `:5310`): the pixels counted 8 times, or the scanlines' bytes in
/// the worst case, past a 64-bit `size_t`.
pub(super) fn pixel_overflow(header: &Header, channels: u32) -> bool {
    let png_channels = match header.colour {
        2 => 3,
        4 => 2,
        6 => 4,
        _ => 1,
    };
    let bpp = u128::from((png_channels * u32::from(header.depth)).max(8 * channels));
    let (w, h) = (u128::from(header.width), u128::from(header.height));
    let line = (w / 8) * bpp + ((w & 7) * bpp).div_ceil(8) + 5;
    let limit = u128::from(u64::MAX);
    w * h * 8 > limit || line * h > limit
}

/// A PNG's width and height from its header, where lodepng takes the
/// header ([`inspect`]); `None` for one it refuses.
#[cfg(feature = "hfields")]
pub(super) fn dimensions(bytes: &[u8]) -> Option<(u32, u32)> {
    inspect(bytes).ok().map(|h| (h.width, h.height))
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

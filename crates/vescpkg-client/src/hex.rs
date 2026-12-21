//! Shared ASCII hexadecimal byte decoding for host client documents and profiles.

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum HexDecodeError {
    NotAscii,
    OddLength,
    InvalidByte(String),
}

pub(crate) fn decode_hex(input: &str) -> Result<Vec<u8>, HexDecodeError> {
    if !input.is_ascii() {
        return Err(HexDecodeError::NotAscii);
    }
    let (pairs, []) = input.as_bytes().as_chunks::<2>() else {
        return Err(HexDecodeError::OddLength);
    };
    let mut bytes = Vec::with_capacity(pairs.len());
    for pair in pairs {
        let text = std::str::from_utf8(pair).map_err(|_| HexDecodeError::NotAscii)?;
        let byte = u8::from_str_radix(text, 16)
            .map_err(|_| HexDecodeError::InvalidByte(text.to_owned()))?;
        bytes.push(byte);
    }
    Ok(bytes)
}

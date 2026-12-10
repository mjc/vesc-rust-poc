use super::DeployError;
use crate::loopback::LoopbackTarget;
use crate::package_install::{PackageInstallError, qml_uncompress};
use crate::package_transport::{BtlePackageInstallTransport, QmlAppMetadata};

/// Decoded payload state from `COMM_GET_QML_UI_APP`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum QmlAppPayload {
    /// Controller returned zero bytes of QML App UI.
    Empty,
    /// Controller QML bytes decompressed cleanly into UTF-8 source.
    Decoded {
        /// Decompressed UTF-8 QML source.
        source: String,
        /// `property string tabTitle` value extracted from `source`, if declared.
        tab_title: Option<String>,
    },
    /// Controller returned non-empty bytes that failed `qUncompress` or UTF-8 validation.
    DecompressFailed(PackageInstallError),
}

/// Result of reading back the controller's installed QML App UI over `COMM_GET_QML_UI_APP`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QmlReadProbeReport {
    metadata: QmlAppMetadata,
    compressed: Vec<u8>,
    payload: QmlAppPayload,
}

impl QmlReadProbeReport {
    /// Return firmware QML and custom-config metadata from `COMM_FW_VERSION`.
    #[must_use]
    pub const fn metadata(&self) -> QmlAppMetadata {
        self.metadata
    }

    /// Return the raw `qCompress`-encoded QML bytes read from flash.
    #[must_use]
    pub fn compressed(&self) -> &[u8] {
        &self.compressed
    }

    /// Return the decoded QML payload outcome.
    #[must_use]
    pub const fn payload(&self) -> &QmlAppPayload {
        &self.payload
    }
}

fn is_qml_ident_byte(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'$'
}

fn decode_hex_digits(input: &str, count: usize) -> Option<(u32, usize)> {
    let hex = input.get(..count)?;
    if !hex.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return None;
    }
    u32::from_str_radix(hex, 16)
        .ok()
        .map(|value| (value, count))
}

fn decode_qml_escape(rest: &str) -> Option<(Option<char>, usize)> {
    let mut chars = rest.char_indices();
    let (_, escaped) = chars.next()?;
    let after_first = escaped.len_utf8();
    match escaped {
        '\r' => {
            let consumed = if rest[after_first..].starts_with('\n') {
                after_first + 1
            } else {
                after_first
            };
            Some((None, consumed))
        }
        '\n' => Some((None, after_first)),
        'n' => Some((Some('\n'), after_first)),
        'r' => Some((Some('\r'), after_first)),
        't' => Some((Some('\t'), after_first)),
        'b' => Some((Some('\x08'), after_first)),
        'f' => Some((Some('\x0c'), after_first)),
        'v' => Some((Some('\x0b'), after_first)),
        '0' => Some((Some('\0'), after_first)),
        'x' => {
            if let Some((value, len)) = decode_hex_digits(&rest[after_first..], 2)
                && let Some(ch) = u8::try_from(value).ok().map(char::from)
            {
                return Some((Some(ch), after_first + len));
            }
            Some((Some('x'), after_first))
        }
        'u' => {
            let tail = &rest[after_first..];
            if let Some(braced) = tail.strip_prefix('{') {
                let search_len = braced.len().min(7);
                if let Some(end) = braced.as_bytes()[..search_len]
                    .iter()
                    .position(|&byte| byte == b'}')
                    && (1..=6).contains(&end)
                    && let Some((value, _)) = decode_hex_digits(braced, end)
                    && let Some(ch) = char::from_u32(value)
                {
                    return Some((Some(ch), after_first + 1 + end + 1));
                }
            }
            if let Some((high, len)) = decode_hex_digits(tail, 4) {
                let consumed = after_first + len;
                if (0xD800..=0xDBFF).contains(&high)
                    && let Some(low_hex) = rest[consumed..].strip_prefix("\\u")
                    && let Some((low, low_len)) = decode_hex_digits(low_hex, 4)
                    && (0xDC00..=0xDFFF).contains(&low)
                {
                    let combined = 0x10000 + (((high - 0xD800) << 10) | (low - 0xDC00));
                    if let Some(ch) = char::from_u32(combined) {
                        return Some((Some(ch), consumed + 2 + low_len));
                    }
                }
                if let Some(ch) = char::from_u32(high) {
                    return Some((Some(ch), consumed));
                }
            }
            Some((Some('u'), after_first))
        }
        other => Some((Some(other), after_first)),
    }
}

fn parse_qml_string_literal(input: &str) -> Option<(String, usize)> {
    let quote = input.bytes().next()?;
    if quote != b'"' && quote != b'\'' {
        return None;
    }
    let mut result = String::new();
    let mut offset = 1;
    while offset < input.len() {
        let rest = &input[offset..];
        let ch = rest.chars().next()?;
        if ch == '\\' {
            let (decoded, consumed) = decode_qml_escape(&rest[1..])?;
            if let Some(decoded) = decoded {
                result.push(decoded);
            }
            offset += 1 + consumed;
        } else if ch == char::from(quote) {
            return Some((result, offset + ch.len_utf8()));
        } else {
            result.push(ch);
            offset += ch.len_utf8();
        }
    }
    None
}

#[derive(Default)]
struct JsRegexTracker<'a> {
    can_start_regex: bool,
    dot_run: u8,
    prev_ident: Option<&'a str>,
    paren_allows_regex: Vec<bool>,
}

impl<'a> JsRegexTracker<'a> {
    fn new() -> Self {
        Self {
            can_start_regex: true,
            dot_run: 0,
            prev_ident: None,
            paren_allows_regex: Vec::new(),
        }
    }

    fn after_literal(&mut self) {
        self.dot_run = 0;
        self.prev_ident = None;
        self.can_start_regex = false;
    }

    fn after_ident(&mut self, ident: &'a str) {
        if self.dot_run > 0 {
            self.dot_run = 0;
            self.prev_ident = None;
            self.can_start_regex = false;
            return;
        }
        self.prev_ident = Some(ident);
        self.can_start_regex = [
            "return", "throw", "typeof", "case", "in", "of", "else", "do",
        ]
        .contains(&ident);
    }

    fn after_punct(&mut self, punct: char) {
        if punct == '.' {
            self.dot_run += 1;
            if self.dot_run == 3 {
                self.dot_run = 0;
                self.can_start_regex = true;
            } else {
                self.can_start_regex = false;
            }
            self.prev_ident = None;
            return;
        }
        self.dot_run = 0;
        if punct == '(' {
            let is_ctrl = self
                .prev_ident
                .is_some_and(|id| ["if", "for", "while", "with"].contains(&id));
            self.paren_allows_regex.push(is_ctrl);
            self.can_start_regex = true;
        } else if punct == ')' {
            self.can_start_regex = self.paren_allows_regex.pop().unwrap_or(false);
        } else {
            self.can_start_regex = punct != ']';
        }
        self.prev_ident = None;
    }
}

fn skip_qml_template_literal(input: &str, depth: usize) -> Option<usize> {
    const MAX_TEMPLATE_NESTING: usize = 64;
    if !input.starts_with('`') || depth >= MAX_TEMPLATE_NESTING {
        return None;
    }
    let bytes = input.as_bytes();
    let mut offset = 1;
    while offset < input.len() {
        if bytes[offset..].starts_with(b"${") {
            offset += skip_qml_template_interpolation(&input[offset..], depth + 1)?;
            continue;
        }
        let ch = input[offset..].chars().next()?;
        offset += ch.len_utf8();
        if ch == '\\' {
            let escaped = input[offset..].chars().next()?;
            offset += escaped.len_utf8();
        } else if ch == '`' {
            return Some(offset);
        }
    }
    None
}

fn skip_qml_template_interpolation(input: &str, depth: usize) -> Option<usize> {
    if !input.starts_with("${") {
        return None;
    }
    let bytes = input.as_bytes();
    let mut offset = 2;
    let mut brace_depth = 1usize;
    let mut regex = JsRegexTracker::new();
    while offset < bytes.len() {
        if bytes[offset..].starts_with(b"//") {
            offset += 2;
            while offset < bytes.len() && bytes[offset] != b'\n' {
                offset += 1;
            }
            continue;
        }
        if bytes[offset..].starts_with(b"/*") {
            offset += 2;
            offset += input[offset..].find("*/")? + 2;
            continue;
        }
        if bytes[offset] == b'/'
            && regex.can_start_regex
            && let Some(consumed) = skip_qml_regex_literal(&input[offset..])
        {
            offset += consumed;
            regex.after_literal();
            continue;
        }
        if bytes[offset] == b'`' {
            offset += skip_qml_template_literal(&input[offset..], depth)?;
            regex.after_literal();
            continue;
        }
        if bytes[offset] == b'"' || bytes[offset] == b'\'' {
            if let Some((_, consumed)) = parse_qml_string_literal(&input[offset..]) {
                offset += consumed;
            } else {
                offset += 1;
            }
            regex.after_literal();
            continue;
        }
        if bytes[offset].is_ascii_whitespace() {
            offset += 1;
            continue;
        }
        if is_qml_ident_byte(bytes[offset]) {
            let start = offset;
            while offset < bytes.len() && is_qml_ident_byte(bytes[offset]) {
                offset += 1;
            }
            regex.after_ident(&input[start..offset]);
            continue;
        }
        let punct = input[offset..].chars().next()?;
        offset += punct.len_utf8();
        if punct == '{' {
            brace_depth += 1;
            regex.after_punct('{');
        } else if punct == '}' {
            brace_depth -= 1;
            if brace_depth == 0 {
                return Some(offset);
            }
            regex.after_punct('}');
        } else {
            regex.after_punct(punct);
        }
    }
    None
}

fn skip_qml_regex_literal(input: &str) -> Option<usize> {
    if !input.starts_with('/') {
        return None;
    }
    let mut offset = 1;
    let mut in_class = false;
    while offset < input.len() {
        let ch = input[offset..].chars().next()?;
        offset += ch.len_utf8();
        if ch == '\\' {
            let escaped = input[offset..].chars().next()?;
            if escaped == '\n' || escaped == '\r' {
                return None;
            }
            offset += escaped.len_utf8();
        } else if ch == '\n' || ch == '\r' {
            return None;
        } else if ch == '[' {
            in_class = true;
        } else if ch == ']' {
            in_class = false;
        } else if ch == '/' && !in_class {
            return Some(offset);
        }
    }
    None
}

/// Extract the QML `property string tabTitle: "..."` value if declared outside comments.
#[must_use]
pub fn extract_qml_tab_title(qml: &str) -> Option<String> {
    let bytes = qml.as_bytes();
    let mut index = 0;
    let mut prev_tokens: [Option<&str>; 2] = [None, None];
    let mut regex = JsRegexTracker::new();
    while index < bytes.len() {
        if bytes[index..].starts_with(b"//") {
            index += 2;
            while index < bytes.len() && bytes[index] != b'\n' {
                index += 1;
            }
            continue;
        }
        if bytes[index..].starts_with(b"/*") {
            index += 2;
            if let Some(end) = qml[index..].find("*/") {
                index += end + 2;
            } else {
                return None;
            }
            continue;
        }
        if bytes[index] == b'/'
            && regex.can_start_regex
            && let Some(consumed) = skip_qml_regex_literal(&qml[index..])
        {
            index += consumed;
            prev_tokens = [None, None];
            regex.after_literal();
            continue;
        }
        if bytes[index] == b'`' {
            if let Some(consumed) = skip_qml_template_literal(&qml[index..], 0) {
                index += consumed;
            } else {
                index += 1;
            }
            prev_tokens = [None, None];
            regex.after_literal();
            continue;
        }
        if bytes[index] == b'"' || bytes[index] == b'\'' {
            if let Some((_, consumed)) = parse_qml_string_literal(&qml[index..]) {
                index += consumed;
            } else {
                index += 1;
            }
            prev_tokens = [None, None];
            regex.after_literal();
            continue;
        }
        if bytes[index].is_ascii_whitespace() {
            index += 1;
            continue;
        }
        if is_qml_ident_byte(bytes[index]) {
            let start = index;
            while index < bytes.len() && is_qml_ident_byte(bytes[index]) {
                index += 1;
            }
            let ident = &qml[start..index];
            if ident == "tabTitle" && prev_tokens == [Some("property"), Some("string")] {
                let tail = qml[index..].trim_start();
                if let Some(after_colon) = tail.strip_prefix(':')
                    && let Some((value, _)) = parse_qml_string_literal(after_colon.trim_start())
                {
                    return Some(value);
                }
            }
            prev_tokens = [prev_tokens[1], Some(ident)];
            regex.after_ident(ident);
            continue;
        }
        let punct = qml[index..].chars().next()?;
        regex.after_punct(punct);
        prev_tokens = [None, None];
        index += punct.len_utf8();
    }
    None
}

/// Opens BLE, reads `COMM_FW_VERSION` QML metadata, and downloads `COMM_GET_QML_UI_APP`.
///
/// # Errors
///
/// Returns an error when BLE, firmware preflight, or the `COMM_GET_QML_UI_APP` transfer fails.
pub fn run_qml_read_probe(target: LoopbackTarget) -> Result<QmlReadProbeReport, DeployError> {
    let transport = BtlePackageInstallTransport::new().map_err(DeployError::Transport)?;
    transport.open(target).map_err(DeployError::Transport)?;
    let result = (|| {
        let metadata = transport
            .qml_app_metadata()
            .map_err(DeployError::Transport)?;
        let compressed = transport.read_qml_app().map_err(DeployError::Transport)?;
        let payload = if compressed.is_empty() {
            QmlAppPayload::Empty
        } else {
            match qml_uncompress(&compressed) {
                Ok(source) => {
                    let tab_title = extract_qml_tab_title(&source);
                    QmlAppPayload::Decoded { source, tab_title }
                }
                Err(error) => QmlAppPayload::DecompressFailed(error),
            }
        };
        Ok(QmlReadProbeReport {
            metadata,
            compressed,
            payload,
        })
    })();
    transport.close();
    result
}

#[cfg(test)]
mod tests {
    #[test]
    fn extract_qml_tab_title_decodes_unicode_and_hex_escapes() {
        assert_eq!(
            super::extract_qml_tab_title("Item { property string tabTitle: \"Caf\\u00e9\" }"),
            Some("Café".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title("Item { property string tabTitle: \"A\\x42\\u{1F600}\" }"),
            Some("AB😀".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title("Item { property string tabTitle: \"\\uD83D\\uDE00\" }"),
            Some("😀".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { property string tabTitle: \"Float \\\nOut \\\r\nBoy\\v\\0\" }"
            ),
            Some("Float Out Boy\x0b\0".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { var a = /[']/;\nproperty string tabTitle: \"Float Out Boy\"\nvar b = /[']/; }"
            ),
            Some("Float Out Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { property string ignored: \"multi\nproperty string tabTitle: \\\"Fake\\\"\"\nproperty string tpl: `a'b`\nproperty string tabTitle: \"Float\nOut Boy\" }"
            ),
            Some("Float\nOut Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { function f(v) { if (ready) /[']/.test(v); var n = `${`x'y` + 'z'}`; }\nproperty string tabTitle: \"Float Out Boy\"\nvar tail = /[']/; }"
            ),
            Some("Float Out Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { function g(s) { do /property string tabTitle: \"Fake\"/.test(s); while (false); }\nproperty string tabTitle: \"Float Out Boy\" }"
            ),
            Some("Float Out Boy".to_owned())
        );
        assert_eq!(
            super::extract_qml_tab_title(
                "Item { function h(obj) { var a = obj.do / 2; var chars = [.../property string tabTitle: \"Fake\"/.source]; property string tabTitle: \"Float Out Boy\"; var b = `${obj.do / 2 + '\\'' / 1}` / 2; } }"
            ),
            Some("Float Out Boy".to_owned())
        );
        // Unclosed braced unicode escapes must scan in O(n) without searching to EOF.
        let unclosed = format!(
            "Item {{ property string spam: \"{}\"; property string tabTitle: \"OK\\u{{1F600}}\" }}",
            "\\u{".repeat(20_000)
        );
        assert_eq!(
            super::extract_qml_tab_title(&unclosed),
            Some("OK😀".to_owned())
        );
    }
}

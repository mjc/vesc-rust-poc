//! Reusable `QtQuick` 2.15 presentation components and typed specifications for generated VESC UIs.

#![deny(clippy::pedantic)]
#![warn(missing_docs)]
#![cfg_attr(
    not(test),
    deny(
        clippy::expect_used,
        clippy::panic,
        clippy::todo,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

use std::fmt;

/// Version of the bundled QML component library contract.
pub const COMPONENT_LIBRARY_VERSION: u32 = 1;

/// Required `QtQuick` import declaration for all bundled components.
pub const QT_QUICK_IMPORT: &str = "import QtQuick 2.15";

/// Required `QtQuick.Controls` import declaration for interactive components.
pub const QT_CONTROLS_IMPORT: &str = "import QtQuick.Controls 2.15";

/// Required `QtQuick.Layouts` import declaration for layout-aware components.
pub const QT_LAYOUTS_IMPORT: &str = "import QtQuick.Layouts 1.15";

/// Logical kind of each reusable QML component bundled in this crate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ComponentKind {
    /// Card container with optional header title and body content slot.
    SectionCard,
    /// Labeled numeric slider row with unit formatting and `edited` signal.
    SliderRow,
    /// Labeled boolean switch row with `toggled` signal.
    ToggleRow,
    /// Labeled option combo-box row with `selected` signal.
    ChoiceRow,
    /// Compact telemetry readout tile with optional unit and highlight state.
    ReadoutTile,
    /// Bounded horizontal progress/bar gauge with optional warning threshold.
    BarGauge,
    /// Severity-colored status banner with title and optional subtitle.
    StatusBanner,
}

/// Static specification and embedded QML source for a reusable component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ComponentSpec {
    /// Enum variant identifying this component.
    pub kind: ComponentKind,
    /// QML component type name (for example, `"VescSliderRow"`).
    pub qml_type: &'static str,
    /// Canonical `.qml` file name (for example, `"VescSliderRow.qml"`).
    pub file_name: &'static str,
    /// Root QML property names required by the component contract.
    pub required_properties: &'static [&'static str],
    /// Root QML signal names required by the component contract.
    pub required_signals: &'static [&'static str],
    /// Embedded QML source text.
    pub source: &'static str,
}

/// All component kinds included in this library in canonical order.
pub const ALL_COMPONENT_KINDS: [ComponentKind; 7] = [
    ComponentKind::SectionCard,
    ComponentKind::SliderRow,
    ComponentKind::ToggleRow,
    ComponentKind::ChoiceRow,
    ComponentKind::ReadoutTile,
    ComponentKind::BarGauge,
    ComponentKind::StatusBanner,
];

/// Returns the static [`ComponentSpec`] for `kind`.
#[must_use]
pub const fn component_spec(kind: ComponentKind) -> ComponentSpec {
    match kind {
        ComponentKind::SectionCard => ComponentSpec {
            kind: ComponentKind::SectionCard,
            qml_type: "VescSectionCard",
            file_name: "VescSectionCard.qml",
            required_properties: &["title", "content"],
            required_signals: &[],
            source: include_str!("../qml/VescSectionCard.qml"),
        },
        ComponentKind::SliderRow => ComponentSpec {
            kind: ComponentKind::SliderRow,
            qml_type: "VescSliderRow",
            file_name: "VescSliderRow.qml",
            required_properties: &[
                "label", "unit", "minValue", "maxValue", "stepSize", "value", "decimals",
            ],
            required_signals: &["edited"],
            source: include_str!("../qml/VescSliderRow.qml"),
        },
        ComponentKind::ToggleRow => ComponentSpec {
            kind: ComponentKind::ToggleRow,
            qml_type: "VescToggleRow",
            file_name: "VescToggleRow.qml",
            required_properties: &["label", "checked"],
            required_signals: &["toggled"],
            source: include_str!("../qml/VescToggleRow.qml"),
        },
        ComponentKind::ChoiceRow => ComponentSpec {
            kind: ComponentKind::ChoiceRow,
            qml_type: "VescChoiceRow",
            file_name: "VescChoiceRow.qml",
            required_properties: &["label", "options", "currentIndex"],
            required_signals: &["selected"],
            source: include_str!("../qml/VescChoiceRow.qml"),
        },
        ComponentKind::ReadoutTile => ComponentSpec {
            kind: ComponentKind::ReadoutTile,
            qml_type: "VescReadoutTile",
            file_name: "VescReadoutTile.qml",
            required_properties: &["label", "valueText", "unit", "highlighted"],
            required_signals: &[],
            source: include_str!("../qml/VescReadoutTile.qml"),
        },
        ComponentKind::BarGauge => ComponentSpec {
            kind: ComponentKind::BarGauge,
            qml_type: "VescBarGauge",
            file_name: "VescBarGauge.qml",
            required_properties: &[
                "label",
                "value",
                "minValue",
                "maxValue",
                "warnAbove",
                "unit",
            ],
            required_signals: &[],
            source: include_str!("../qml/VescBarGauge.qml"),
        },
        ComponentKind::StatusBanner => ComponentSpec {
            kind: ComponentKind::StatusBanner,
            qml_type: "VescStatusBanner",
            file_name: "VescStatusBanner.qml",
            required_properties: &["title", "subtitle", "severity"],
            required_signals: &[],
            source: include_str!("../qml/VescStatusBanner.qml"),
        },
    }
}

/// Returns specifications for all seven bundled QML components in canonical order.
#[must_use]
pub const fn all_components() -> [ComponentSpec; 7] {
    [
        component_spec(ComponentKind::SectionCard),
        component_spec(ComponentKind::SliderRow),
        component_spec(ComponentKind::ToggleRow),
        component_spec(ComponentKind::ChoiceRow),
        component_spec(ComponentKind::ReadoutTile),
        component_spec(ComponentKind::BarGauge),
        component_spec(ComponentKind::StatusBanner),
    ]
}

/// Looks up a bundled component specification by its QML type name.
#[must_use]
pub fn component_by_name(qml_type: &str) -> Option<ComponentSpec> {
    match qml_type {
        "VescSectionCard" => Some(component_spec(ComponentKind::SectionCard)),
        "VescSliderRow" => Some(component_spec(ComponentKind::SliderRow)),
        "VescToggleRow" => Some(component_spec(ComponentKind::ToggleRow)),
        "VescChoiceRow" => Some(component_spec(ComponentKind::ChoiceRow)),
        "VescReadoutTile" => Some(component_spec(ComponentKind::ReadoutTile)),
        "VescBarGauge" => Some(component_spec(ComponentKind::BarGauge)),
        "VescStatusBanner" => Some(component_spec(ComponentKind::StatusBanner)),
        _ => None,
    }
}

/// Specific structural violation detected while validating a QML component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ValidationErrorKind {
    /// Component source is empty or contains only whitespace.
    EmptySource,
    /// Component source does not end with a trailing newline (`\n`).
    MissingTrailingNewline,
    /// Component does not declare `import QtQuick 2.15`.
    MissingQtQuickImport,
    /// Curly braces `{` and `}` are unbalanced outside comments and string literals.
    UnbalancedBraces,
    /// A required root QML `property` declaration is missing.
    MissingProperty(&'static str),
    /// A required root QML `signal` declaration is missing.
    MissingSignal(&'static str),
    /// Component contains forbidden dynamic `eval(` or host-private `VescIf` usage.
    ForbiddenReference(&'static str),
}

/// Error returned when a bundled QML component violates its structural contract.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ComponentValidationError {
    /// QML type name of the component that failed validation.
    pub qml_type: &'static str,
    /// Reason validation failed.
    pub kind: ValidationErrorKind,
}

impl fmt::Display for ComponentValidationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.kind {
            ValidationErrorKind::EmptySource => {
                write!(f, "{}: QML source is empty", self.qml_type)
            }
            ValidationErrorKind::MissingTrailingNewline => {
                write!(f, "{}: QML source must end with a newline", self.qml_type)
            }
            ValidationErrorKind::MissingQtQuickImport => {
                write!(f, "{}: missing `{QT_QUICK_IMPORT}`", self.qml_type)
            }
            ValidationErrorKind::UnbalancedBraces => {
                write!(f, "{}: unbalanced curly braces", self.qml_type)
            }
            ValidationErrorKind::MissingProperty(prop) => {
                write!(f, "{}: missing required property `{prop}`", self.qml_type)
            }
            ValidationErrorKind::MissingSignal(sig) => {
                write!(f, "{}: missing required signal `{sig}`", self.qml_type)
            }
            ValidationErrorKind::ForbiddenReference(token) => {
                write!(f, "{}: forbidden reference `{token}`", self.qml_type)
            }
        }
    }
}

impl std::error::Error for ComponentValidationError {}

/// Structurally validates every bundled QML component against its contract.
///
/// # Errors
///
/// Returns [`ComponentValidationError`] if any bundled component has empty source,
/// lacks a trailing newline, omits `import QtQuick 2.15`, has unbalanced `{`/`}`
/// braces outside comments and string literals, omits any required property or
/// signal, or references `eval(` or host-private `VescIf` / `Vedder.vesc` symbols.
pub fn validate_component_library() -> Result<(), ComponentValidationError> {
    let specs = all_components();
    for spec in &specs {
        validate_component_spec(spec)?;
    }
    Ok(())
}

fn validate_component_spec(spec: &ComponentSpec) -> Result<(), ComponentValidationError> {
    let make_err = |kind: ValidationErrorKind| ComponentValidationError {
        qml_type: spec.qml_type,
        kind,
    };

    if spec.source.trim().is_empty() {
        return Err(make_err(ValidationErrorKind::EmptySource));
    }
    if !spec.source.ends_with('\n') {
        return Err(make_err(ValidationErrorKind::MissingTrailingNewline));
    }

    let scanned = scan_qml(spec.source).map_err(make_err)?;

    let has_qt_quick = scanned.statements.iter().any(|(depth, stmt)| {
        let trimmed = stmt.trim();
        *depth == 0
            && (trimmed == QT_QUICK_IMPORT
                || trimmed.starts_with("import QtQuick 2.15 ")
                || trimmed.starts_with("import QtQuick 2.15\t"))
    });
    if !has_qt_quick {
        return Err(make_err(ValidationErrorKind::MissingQtQuickImport));
    }

    if contains_identifier(&scanned.normal_code, "VescIf") {
        return Err(make_err(ValidationErrorKind::ForbiddenReference("VescIf")));
    }
    if scanned.normal_code.contains("Vedder.vesc") {
        return Err(make_err(ValidationErrorKind::ForbiddenReference(
            "Vedder.vesc",
        )));
    }
    if contains_call(&scanned.normal_code, "eval") {
        return Err(make_err(ValidationErrorKind::ForbiddenReference("eval(")));
    }

    let (properties, signals) = collect_root_declarations(&scanned.statements);
    for &required_prop in spec.required_properties {
        if !properties.iter().any(|prop| prop == required_prop) {
            return Err(make_err(ValidationErrorKind::MissingProperty(
                required_prop,
            )));
        }
    }
    for &required_sig in spec.required_signals {
        if !signals.iter().any(|sig| sig == required_sig) {
            return Err(make_err(ValidationErrorKind::MissingSignal(required_sig)));
        }
    }

    Ok(())
}

#[derive(Clone, Copy)]
enum LexState {
    Normal,
    LineComment,
    BlockComment,
    DoubleString,
    SingleString,
}

struct ScannedQml {
    statements: Vec<(usize, String)>,
    normal_code: String,
}

struct QmlScanner {
    state: LexState,
    depth: usize,
    saw_open_brace: bool,
    statements: Vec<(usize, String)>,
    current_stmt: String,
    current_stmt_depth: usize,
    normal_code: String,
}

impl QmlScanner {
    fn new(capacity: usize) -> Self {
        Self {
            state: LexState::Normal,
            depth: 0,
            saw_open_brace: false,
            statements: Vec::new(),
            current_stmt: String::new(),
            current_stmt_depth: 0,
            normal_code: String::with_capacity(capacity),
        }
    }

    fn flush(&mut self) {
        if self.current_stmt.trim().is_empty() {
            self.current_stmt.clear();
        } else {
            self.statements.push((
                self.current_stmt_depth,
                std::mem::take(&mut self.current_stmt),
            ));
        }
    }

    fn step_normal(
        &mut self,
        ch: char,
        chars: &mut std::iter::Peekable<std::str::Chars<'_>>,
    ) -> Result<(), ValidationErrorKind> {
        match ch {
            '/' if chars.peek() == Some(&'/') => {
                chars.next();
                self.state = LexState::LineComment;
            }
            '/' if chars.peek() == Some(&'*') => {
                chars.next();
                self.state = LexState::BlockComment;
            }
            '"' => {
                if !self.current_stmt.is_empty() {
                    self.current_stmt.push(' ');
                }
                self.normal_code.push(' ');
                self.state = LexState::DoubleString;
            }
            '\'' => {
                if !self.current_stmt.is_empty() {
                    self.current_stmt.push(' ');
                }
                self.normal_code.push(' ');
                self.state = LexState::SingleString;
            }
            '{' => {
                self.flush();
                self.depth = self
                    .depth
                    .checked_add(1)
                    .ok_or(ValidationErrorKind::UnbalancedBraces)?;
                self.saw_open_brace = true;
                self.normal_code.push('{');
            }
            '}' => {
                self.flush();
                self.depth = self
                    .depth
                    .checked_sub(1)
                    .ok_or(ValidationErrorKind::UnbalancedBraces)?;
                self.normal_code.push('}');
            }
            '\n' | ';' => {
                self.flush();
                self.normal_code.push(ch);
            }
            other => {
                if self.current_stmt.is_empty() {
                    if !other.is_whitespace() {
                        self.current_stmt_depth = self.depth;
                        self.current_stmt.push(other);
                    }
                } else {
                    self.current_stmt.push(other);
                }
                self.normal_code.push(other);
            }
        }
        Ok(())
    }

    fn step_comment_or_string(
        &mut self,
        ch: char,
        chars: &mut std::iter::Peekable<std::str::Chars<'_>>,
    ) {
        match self.state {
            LexState::Normal => {}
            LexState::LineComment => {
                if ch == '\n' {
                    self.flush();
                    self.normal_code.push('\n');
                    self.state = LexState::Normal;
                }
            }
            LexState::BlockComment => {
                if ch == '*' && chars.peek() == Some(&'/') {
                    chars.next();
                    self.normal_code.push(' ');
                    self.state = LexState::Normal;
                } else if ch == '\n' {
                    self.flush();
                    self.normal_code.push('\n');
                }
            }
            LexState::DoubleString => {
                if ch == '\\' {
                    chars.next();
                } else if ch == '"' {
                    self.state = LexState::Normal;
                } else if ch == '\n' {
                    self.flush();
                    self.normal_code.push('\n');
                }
            }
            LexState::SingleString => {
                if ch == '\\' {
                    chars.next();
                } else if ch == '\'' {
                    self.state = LexState::Normal;
                } else if ch == '\n' {
                    self.flush();
                    self.normal_code.push('\n');
                }
            }
        }
    }
}

fn scan_qml(source: &str) -> Result<ScannedQml, ValidationErrorKind> {
    let mut scanner = QmlScanner::new(source.len());
    let mut chars = source.chars().peekable();
    while let Some(ch) = chars.next() {
        match scanner.state {
            LexState::Normal => scanner.step_normal(ch, &mut chars)?,
            LexState::LineComment
            | LexState::BlockComment
            | LexState::DoubleString
            | LexState::SingleString => scanner.step_comment_or_string(ch, &mut chars),
        }
    }

    scanner.flush();

    let trailing_open = match scanner.state {
        LexState::Normal | LexState::LineComment => false,
        LexState::BlockComment | LexState::DoubleString | LexState::SingleString => true,
    };
    if trailing_open || scanner.depth != 0 || !scanner.saw_open_brace {
        return Err(ValidationErrorKind::UnbalancedBraces);
    }

    Ok(ScannedQml {
        statements: scanner.statements,
        normal_code: scanner.normal_code,
    })
}

fn collect_root_declarations(statements: &[(usize, String)]) -> (Vec<String>, Vec<String>) {
    let mut properties = Vec::new();
    let mut signals = Vec::new();

    for (depth, stmt) in statements {
        if *depth != 1 {
            continue;
        }
        let Some(decl_head) = stmt.trim().split(':').next() else {
            continue;
        };
        let mut words = decl_head.split_whitespace();
        let Some(first) = words.next() else {
            continue;
        };

        let keyword = if first == "default" || first == "readonly" {
            let Some(next) = words.next() else {
                continue;
            };
            next
        } else {
            first
        };

        if keyword == "property" {
            let Some(_ty) = words.next() else {
                continue;
            };
            let Some(name) = words.next() else {
                continue;
            };
            let clean = trim_ident_suffix(name);
            if !clean.is_empty() {
                properties.push(clean.to_owned());
            }
        } else if keyword == "signal" {
            let Some(sig_tok) = words.next() else {
                continue;
            };
            let Some(sig_name) = sig_tok.split('(').next() else {
                continue;
            };
            let clean = trim_ident_suffix(sig_name);
            if !clean.is_empty() {
                signals.push(clean.to_owned());
            }
        }
    }

    (properties, signals)
}

fn trim_ident_suffix(token: &str) -> &str {
    token.trim_matches(|ch: char| !ch.is_ascii_alphanumeric() && ch != '_')
}

fn is_ident_char(ch: char) -> bool {
    ch.is_ascii_alphanumeric() || ch == '_'
}

fn contains_identifier(haystack: &str, ident: &str) -> bool {
    let mut search_from = 0;
    while let Some(rel_idx) = haystack
        .get(search_from..)
        .and_then(|slice| slice.find(ident))
    {
        let start = search_from + rel_idx;
        let end = start + ident.len();
        let before_ok = haystack
            .get(..start)
            .and_then(|prefix| prefix.chars().next_back())
            .is_none_or(|ch| !is_ident_char(ch));
        let after_ok = haystack
            .get(end..)
            .and_then(|suffix| suffix.chars().next())
            .is_none_or(|ch| !is_ident_char(ch));
        if before_ok && after_ok {
            return true;
        }
        search_from = end;
    }
    false
}

fn contains_call(haystack: &str, fn_name: &str) -> bool {
    let mut search_from = 0;
    while let Some(rel_idx) = haystack
        .get(search_from..)
        .and_then(|slice| slice.find(fn_name))
    {
        let start = search_from + rel_idx;
        let end = start + fn_name.len();
        let before_ok = haystack
            .get(..start)
            .and_then(|prefix| prefix.chars().next_back())
            .is_none_or(|ch| !is_ident_char(ch) && ch != '.');
        let after_is_paren = haystack
            .get(end..)
            .and_then(|suffix| suffix.trim_start().chars().next())
            == Some('(');
        if before_ok && after_is_paren {
            return true;
        }
        search_from = end;
    }
    false
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use crate::{
        ALL_COMPONENT_KINDS, COMPONENT_LIBRARY_VERSION, ComponentKind, ComponentSpec,
        ComponentValidationError, QT_CONTROLS_IMPORT, QT_LAYOUTS_IMPORT, QT_QUICK_IMPORT,
        ValidationErrorKind, all_components, component_by_name, component_spec,
        validate_component_library, validate_component_spec,
    };

    #[test]
    fn bundled_library_passes_validation() {
        assert_eq!(COMPONENT_LIBRARY_VERSION, 1);
        assert_eq!(QT_QUICK_IMPORT, "import QtQuick 2.15");
        assert_eq!(QT_CONTROLS_IMPORT, "import QtQuick.Controls 2.15");
        assert_eq!(QT_LAYOUTS_IMPORT, "import QtQuick.Layouts 1.15");
        assert_eq!(validate_component_library(), Ok(()));
    }

    #[test]
    fn lookup_by_kind_and_name_round_trips() {
        let components = all_components();
        assert_eq!(components.len(), ALL_COMPONENT_KINDS.len());

        for (kind, spec) in ALL_COMPONENT_KINDS.iter().zip(components.iter()) {
            assert_eq!(spec.kind, *kind);
            assert_eq!(component_spec(*kind), *spec);
            assert_eq!(component_by_name(spec.qml_type), Some(*spec));
        }

        assert_eq!(component_by_name("UnknownWidget"), None);
        assert_eq!(component_by_name(""), None);
    }

    #[test]
    fn filenames_match_types_and_sources_are_stable() {
        let components = all_components();
        let mut seen_types = BTreeSet::new();
        let mut seen_files = BTreeSet::new();

        for spec in components {
            assert!(seen_types.insert(spec.qml_type));
            assert!(seen_files.insert(spec.file_name));
            assert_eq!(spec.file_name, format!("{}.qml", spec.qml_type));
            assert_ne!(spec.source.trim(), "");
            assert!(spec.source.ends_with('\n'));
        }
    }

    #[test]
    fn rejects_unbalanced_braces() {
        let spec = ComponentSpec {
            kind: ComponentKind::ReadoutTile,
            qml_type: "VescReadoutTile",
            file_name: "VescReadoutTile.qml",
            required_properties: &["label"],
            required_signals: &[],
            source: "import QtQuick 2.15\nRectangle {\n    property string label: \"\"\n",
        };
        assert_eq!(
            validate_component_spec(&spec),
            Err(ComponentValidationError {
                qml_type: "VescReadoutTile",
                kind: ValidationErrorKind::UnbalancedBraces,
            })
        );

        let extra_close = ComponentSpec {
            source: "import QtQuick 2.15\nRectangle { property string label: \"\" }\n}\n",
            ..spec
        };
        assert_eq!(
            validate_component_spec(&extra_close),
            Err(ComponentValidationError {
                qml_type: "VescReadoutTile",
                kind: ValidationErrorKind::UnbalancedBraces,
            })
        );
    }

    #[test]
    fn ignores_braces_inside_comments_and_strings() {
        let spec = ComponentSpec {
            kind: ComponentKind::ReadoutTile,
            qml_type: "VescReadoutTile",
            file_name: "VescReadoutTile.qml",
            required_properties: &["label"],
            required_signals: &[],
            source: "import QtQuick 2.15\nRectangle {\n    // {\n    /* } { */\n    property string label: \"} { \\\" }\"\n}\n",
        };
        assert_eq!(validate_component_spec(&spec), Ok(()));
    }

    #[test]
    fn rejects_missing_qtquick_import() {
        let spec = ComponentSpec {
            kind: ComponentKind::SectionCard,
            qml_type: "VescSectionCard",
            file_name: "VescSectionCard.qml",
            required_properties: &["title"],
            required_signals: &[],
            source: "import QtQuick 6.0\nRectangle {\n    property string title: \"\"\n}\n",
        };
        assert_eq!(
            validate_component_spec(&spec),
            Err(ComponentValidationError {
                qml_type: "VescSectionCard",
                kind: ValidationErrorKind::MissingQtQuickImport,
            })
        );
    }

    #[test]
    fn rejects_missing_required_property_and_signal() {
        let missing_prop = ComponentSpec {
            kind: ComponentKind::ToggleRow,
            qml_type: "VescToggleRow",
            file_name: "VescToggleRow.qml",
            required_properties: &["label", "checked"],
            required_signals: &["toggled"],
            source: "import QtQuick 2.15\nItem {\n    property string label: \"\"\n    signal toggled(bool newValue)\n}\n",
        };
        assert_eq!(
            validate_component_spec(&missing_prop),
            Err(ComponentValidationError {
                qml_type: "VescToggleRow",
                kind: ValidationErrorKind::MissingProperty("checked"),
            })
        );

        let missing_sig = ComponentSpec {
            source: "import QtQuick 2.15\nItem {\n    property string label: \"\"\n    property bool checked: false\n}\n",
            ..missing_prop
        };
        assert_eq!(
            validate_component_spec(&missing_sig),
            Err(ComponentValidationError {
                qml_type: "VescToggleRow",
                kind: ValidationErrorKind::MissingSignal("toggled"),
            })
        );
    }

    #[test]
    fn rejects_forbidden_vescif_and_eval_references() {
        let vesc_if_spec = ComponentSpec {
            kind: ComponentKind::StatusBanner,
            qml_type: "VescStatusBanner",
            file_name: "VescStatusBanner.qml",
            required_properties: &["title"],
            required_signals: &[],
            source: "import QtQuick 2.15\nRectangle {\n    property string title: VescIf.isPortConnected() ? \"ok\" : \"off\"\n}\n",
        };
        assert_eq!(
            validate_component_spec(&vesc_if_spec),
            Err(ComponentValidationError {
                qml_type: "VescStatusBanner",
                kind: ValidationErrorKind::ForbiddenReference("VescIf"),
            })
        );

        let eval_spec = ComponentSpec {
            source: "import QtQuick 2.15\nRectangle {\n    property string title: eval(\"1+1\")\n}\n",
            ..vesc_if_spec
        };
        assert_eq!(
            validate_component_spec(&eval_spec),
            Err(ComponentValidationError {
                qml_type: "VescStatusBanner",
                kind: ValidationErrorKind::ForbiddenReference("eval("),
            })
        );
    }
}

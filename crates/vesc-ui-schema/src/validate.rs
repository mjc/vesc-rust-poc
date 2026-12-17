use crate::{
    ConfigField, FieldDefault, NumericRange, ProtocolSpec, SchemaError as E, SchemaLoadError,
    UI_SCHEMA_VERSION, UiPackage, UiWidget, WireType,
};
use std::collections::{HashMap, HashSet};

/// A checked package with immutable access to its description.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedUiPackage(UiPackage);

impl ValidatedUiPackage {
    /// Borrow the validated description.
    #[must_use]
    pub fn package(&self) -> &UiPackage {
        &self.0
    }

    /// Serialize the package as indented JSON.
    ///
    /// # Errors
    /// Returns the serializer error if encoding fails.
    pub fn to_json_pretty(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string_pretty(self.package())
    }

    /// Decode JSON and check every package invariant.
    ///
    /// # Errors
    /// Reports decoding errors separately from validation failures.
    pub fn from_json_str(s: &str) -> Result<Self, SchemaLoadError> {
        let package: UiPackage = serde_json::from_str(s).map_err(SchemaLoadError::Json)?;
        package.validate().map_err(SchemaLoadError::Validation)
    }
}

impl UiPackage {
    /// Check the protocol, screen hierarchy and all bindings.
    ///
    /// # Errors
    /// Returns the first violated invariant.
    pub fn validate(self) -> Result<ValidatedUiPackage, E> {
        self.try_into()
    }

    /// Load and validate a JSON package.
    ///
    /// # Errors
    /// Returns a JSON or schema validation error.
    pub fn validate_json(s: &str) -> Result<ValidatedUiPackage, SchemaLoadError> {
        ValidatedUiPackage::from_json_str(s)
    }
}

impl TryFrom<UiPackage> for ValidatedUiPackage {
    type Error = E;
    fn try_from(package: UiPackage) -> Result<Self, E> {
        if package.schema_version != UI_SCHEMA_VERSION {
            return Err(E::UnsupportedVersion(package.schema_version));
        }
        identifier(&package.metadata.package_id)?;
        text(&package.metadata.title, &package.metadata.package_id)?;
        let bindings = Bindings::new(&package.protocol)?;
        bindings.screens(&package)?;
        Ok(Self(package))
    }
}

fn identifier(id: &str) -> Result<(), E> {
    let mut bytes = id.bytes();
    if bytes
        .next()
        .is_some_and(|b| b == b'_' || b.is_ascii_alphabetic())
        && bytes.all(|b| b == b'_' || b.is_ascii_alphanumeric())
    {
        Ok(())
    } else {
        Err(E::InvalidIdentifier(id.into()))
    }
}

fn text(value: &str, id: &str) -> Result<(), E> {
    if value.trim().is_empty() {
        Err(E::EmptyText(id.into()))
    } else {
        Ok(())
    }
}

fn bounds(id: &str, NumericRange { min, max, step }: NumericRange) -> Result<(), E> {
    if min.is_finite()
        && max.is_finite()
        && min < max
        && step.is_none_or(|s| s.is_finite() && s > 0.0 && s <= max - min)
    {
        Ok(())
    } else {
        Err(E::InvalidRange(id.into()))
    }
}

fn wire(id: &str, ty: &WireType) -> Result<(), E> {
    match ty {
        WireType::ScaledI16 { scale } | WireType::ScaledI32 { scale } => {
            if !scale.is_finite() || *scale <= 0.0 {
                return Err(E::InvalidScale(id.into()));
            }
        }
        WireType::Enum { variants } => {
            if !(1..=255).contains(&variants.len()) {
                return Err(E::InvalidEnumSize(id.into()));
            }
            let mut ids = HashSet::new();
            let mut values = HashSet::new();
            for variant in variants {
                identifier(&variant.id)?;
                text(&variant.label, &variant.id)?;
                if !ids.insert(&variant.id) {
                    return Err(E::DuplicateEnumId(variant.id.clone()));
                }
                if !values.insert(variant.value) {
                    return Err(E::DuplicateEnumValue(id.into()));
                }
                if usize::from(variant.value) >= variants.len() {
                    return Err(E::InvalidEnumValue(id.into()));
                }
            }
        }
        WireType::Bool
        | WireType::U8
        | WireType::I8
        | WireType::U16
        | WireType::I16
        | WireType::U32
        | WireType::I32
        | WireType::F32 => {}
    }
    Ok(())
}

fn valid_default(field: &ConfigField, value: FieldDefault) -> bool {
    let in_range = |v: f64| field.range.is_none_or(|r| (r.min..=r.max).contains(&v));
    match value {
        FieldDefault::Bool(_) => field.wire_type.is_bool(),
        FieldDefault::Enum(v) => {
            if let WireType::Enum { variants } = &field.wire_type {
                variants.iter().any(|item| item.value == v)
            } else {
                false
            }
        }
        FieldDefault::Int(v) => {
            let decoded = match field.wire_type {
                WireType::U8 => u8::try_from(v).map(f64::from),
                WireType::I8 => i8::try_from(v).map(f64::from),
                WireType::U16 => u16::try_from(v).map(f64::from),
                WireType::I16 => i16::try_from(v).map(f64::from),
                WireType::U32 => u32::try_from(v).map(f64::from),
                WireType::I32 => i32::try_from(v).map(f64::from),
                WireType::Bool
                | WireType::Enum { .. }
                | WireType::F32
                | WireType::ScaledI16 { .. }
                | WireType::ScaledI32 { .. } => return false,
            };
            decoded.is_ok_and(in_range)
        }
        FieldDefault::Float(v) => {
            let fits = match field.wire_type {
                WireType::F32 => v.abs() <= f64::from(f32::MAX),
                WireType::ScaledI16 { scale } => {
                    (f64::from(i16::MIN)..=f64::from(i16::MAX)).contains(&(v * scale))
                }
                WireType::ScaledI32 { scale } => {
                    (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&(v * scale))
                }
                WireType::Bool
                | WireType::Enum { .. }
                | WireType::U8
                | WireType::I8
                | WireType::U16
                | WireType::I16
                | WireType::U32
                | WireType::I32 => false,
            };
            fits && in_range(v)
        }
    }
}

#[derive(Default)]
struct Layout<'a>(Vec<(usize, usize, &'a str)>);

impl<'a> Layout<'a> {
    fn add(
        &mut self,
        id: &'a str,
        label: &str,
        ty: &WireType,
        range: Option<NumericRange>,
        offset: usize,
        len: usize,
    ) -> Result<(), E> {
        identifier(id)?;
        text(label, id)?;
        wire(id, ty)?;
        if let Some(r) = range {
            bounds(id, r)?;
        }
        let end = offset
            .checked_add(ty.byte_len())
            .filter(|&end| end <= len)
            .ok_or_else(|| E::FieldOutOfBounds(id.into()))?;
        self.0.push((offset, end, id));
        Ok(())
    }

    fn check(mut self) -> Result<(), E> {
        self.0.sort_unstable();
        for pair in self.0.windows(2) {
            if let [(_, end, a), (start, _, b)] = pair
                && start < end
            {
                return Err(E::OverlappingFields((*a).into(), (*b).into()));
            }
        }
        Ok(())
    }
}

#[derive(Default)]
struct Bindings<'a> {
    config: HashMap<&'a str, &'a ConfigField>,
    realtime: HashMap<&'a str, &'a WireType>,
}

impl<'a> Bindings<'a> {
    fn new(protocol: &'a ProtocolSpec) -> Result<Self, E> {
        let mut fields = Self::default();
        if let Some(c) = &protocol.config {
            if c.read_command_id == c.write_command_id
                || protocol
                    .realtime
                    .as_ref()
                    .is_some_and(|r| r.command_id == c.write_command_id)
            {
                return Err(E::CommandCollision(c.write_command_id));
            }
            let mut layout = Layout::default();
            for f in &c.fields {
                if fields.config.insert(&f.id, f).is_some() {
                    return Err(E::DuplicateConfigField(f.id.clone()));
                }
                layout.add(
                    &f.id,
                    &f.label,
                    &f.wire_type,
                    f.range,
                    f.offset,
                    c.payload_len,
                )?;
                if f.default_value.is_some_and(|v| !valid_default(f, v)) {
                    return Err(E::InvalidDefault(f.id.clone()));
                }
            }
            layout.check()?;
        }
        if let Some(r) = &protocol.realtime {
            if !(20..=60_000).contains(&r.poll_interval_ms) {
                return Err(E::InvalidPollInterval(r.poll_interval_ms));
            }
            let mut layout = Layout::default();
            for f in &r.fields {
                if fields.realtime.insert(&f.id, &f.wire_type).is_some() {
                    return Err(E::DuplicateRealtimeField(f.id.clone()));
                }
                layout.add(
                    &f.id,
                    &f.label,
                    &f.wire_type,
                    f.range,
                    f.offset,
                    r.payload_len,
                )?;
            }
            layout.check()?;
        }
        Ok(fields)
    }

    fn screens(&self, package: &UiPackage) -> Result<(), E> {
        if package.screens.is_empty() {
            return Err(E::EmptyScreens);
        }
        let mut screens = HashSet::new();
        let mut widgets = HashSet::new();
        for screen in &package.screens {
            identifier(&screen.id)?;
            text(&screen.title, &screen.id)?;
            if !screens.insert(&screen.id) {
                return Err(E::DuplicateScreen(screen.id.clone()));
            }
            if screen.sections.is_empty() {
                return Err(E::EmptySections(screen.id.clone()));
            }
            let mut sections = HashSet::new();
            for section in &screen.sections {
                identifier(&section.id)?;
                text(&section.title, &section.id)?;
                if !sections.insert(&section.id) {
                    return Err(E::DuplicateSection(section.id.clone()));
                }
                if section.widgets.is_empty() {
                    return Err(E::EmptyWidgets(section.id.clone()));
                }
                for widget in &section.widgets {
                    let (id, label) = match widget {
                        UiWidget::Slider { id, label, .. }
                        | UiWidget::Toggle { id, label, .. }
                        | UiWidget::Choice { id, label, .. }
                        | UiWidget::Readout { id, label, .. }
                        | UiWidget::BarGauge { id, label, .. } => (id, label.as_deref()),
                        UiWidget::StatusBanner { id, title, .. } => (id, Some(title.as_str())),
                    };
                    identifier(id)?;
                    if !widgets.insert(id) {
                        return Err(E::DuplicateWidget(id.clone()));
                    }
                    if let Some(value) = label {
                        text(value, id)?;
                    }
                    self.widget(widget)?;
                }
            }
        }
        Ok(())
    }

    fn config_field(&self, id: &str) -> Result<&ConfigField, E> {
        self.config
            .get(id)
            .copied()
            .ok_or_else(|| E::UnknownConfigField(id.into()))
    }
    fn realtime_field(&self, id: &str) -> Result<&WireType, E> {
        self.realtime
            .get(id)
            .copied()
            .ok_or_else(|| E::UnknownRealtimeField(id.into()))
    }

    fn widget(&self, widget: &UiWidget) -> Result<(), E> {
        match widget {
            UiWidget::Slider {
                id,
                field,
                min,
                max,
                step,
                ..
            } => {
                let target = self.config_field(field)?;
                if !target.wire_type.is_numeric() {
                    return Err(E::IncompatibleBinding(id.clone()));
                }
                bounds(
                    id,
                    NumericRange {
                        min: *min,
                        max: *max,
                        step: Some(*step),
                    },
                )?;
                if target.range.is_some_and(|r| *min < r.min || *max > r.max) {
                    return Err(E::SliderOutOfRange(id.clone()));
                }
            }
            UiWidget::Toggle { id, field, .. } => {
                if !self.config_field(field)?.wire_type.is_bool() {
                    return Err(E::IncompatibleBinding(id.clone()));
                }
            }
            UiWidget::Choice { id, field, .. } => {
                if !self.config_field(field)?.wire_type.is_enum() {
                    return Err(E::IncompatibleBinding(id.clone()));
                }
            }
            UiWidget::Readout { field, .. } => {
                self.realtime_field(field)?;
            }
            UiWidget::BarGauge {
                id,
                field,
                min,
                max,
                warn_above,
                ..
            } => {
                if !self.realtime_field(field)?.is_numeric() {
                    return Err(E::IncompatibleBinding(id.clone()));
                }
                bounds(
                    id,
                    NumericRange {
                        min: *min,
                        max: *max,
                        step: None,
                    },
                )?;
                if warn_above.is_some_and(|v| !(*min..=*max).contains(&v)) {
                    return Err(E::InvalidWarning(id.clone()));
                }
            }
            UiWidget::StatusBanner { .. } => {}
        }
        Ok(())
    }
}

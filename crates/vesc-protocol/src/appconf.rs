//! Versioned VESC firmware `app_configuration` schema, binary interchange codec,
//! atomic partial-update image, and post-reboot persistence-proof boundary.
//!
//! Wire schemas are pinned from `vedderb/vesc_tool` (`6.06` and `7.00`) with big-endian
//! numeric fields, a 4-byte Castagnoli CRC32C signature prefix, and contiguous
//! serialization order.

mod schema_v6_06;
mod schema_v7_00;
#[cfg(test)]
mod tests;

use core::fmt;

use crate::buffer::{decode_wire_bool, float32_auto_bits};

/// VESC packet command ID to write `app_configuration` and request flash/EEPROM storage.
pub const COMM_SET_APPCONF: u8 = 16;
/// VESC packet command ID to read the active `app_configuration` image.
pub const COMM_GET_APPCONF: u8 = 17;
/// VESC packet command ID to read the firmware default `app_configuration` image.
pub const COMM_GET_APPCONF_DEFAULT: u8 = 18;
/// VESC packet command ID to reboot the controller.
pub const COMM_REBOOT: u8 = 29;
/// VESC packet command ID to apply `app_configuration` in RAM without flash/EEPROM storage.
pub const COMM_SET_APPCONF_NO_STORE: u8 = 149;

/// Length in bytes of the leading big-endian Castagnoli CRC32C schema signature.
pub const APPCONF_SIGNATURE_LEN: usize = 4;
/// Pinned `app_configuration` signature for VESC firmware `6.06`.
pub const APPCONF_V6_06_SIGNATURE: u32 = 0x7D21_7EB8;
/// Exact serialized byte length of VESC firmware `6.06` `app_configuration` (including signature).
pub const APPCONF_V6_06_LEN: usize = 278;
/// Pinned `app_configuration` signature for VESC firmware `7.00`.
pub const APPCONF_V7_00_SIGNATURE: u32 = 0x8E19_5E93;
/// Exact serialized byte length of VESC firmware `7.00` `app_configuration` (including signature).
pub const APPCONF_V7_00_LEN: usize = 284;
/// Maximum serialized byte length across all supported `app_configuration` schemas.
pub const APPCONF_MAX_LEN: usize = 284;

const CONTROLLER_ID_OFFSET: usize = 4;
const V6_06_IMU_AHRS_OFFSET: usize = 226;
const V7_00_IMU_AHRS_OFFSET: usize = 232;

/// Supported pinned VESC firmware `app_configuration` schema versions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum AppConfSchemaVersion {
    /// VESC firmware `6.06` (`119` fields, `278` bytes, signature `0x7D21_7EB8`).
    V6_06,
    /// VESC firmware `7.00` (`121` fields, `284` bytes, signature `0x8E19_5E93`).
    V7_00,
}

impl AppConfSchemaVersion {
    /// Return the pinned 32-bit Castagnoli CRC32C signature for this schema.
    #[must_use]
    pub const fn signature(self) -> u32 {
        match self {
            Self::V6_06 => APPCONF_V6_06_SIGNATURE,
            Self::V7_00 => APPCONF_V7_00_SIGNATURE,
        }
    }

    /// Return the exact serialized wire length in bytes (including the 4-byte signature).
    #[must_use]
    pub const fn byte_len(self) -> usize {
        match self {
            Self::V6_06 => APPCONF_V6_06_LEN,
            Self::V7_00 => APPCONF_V7_00_LEN,
        }
    }

    /// Return the byte offset of `imu_conf.accel_confidence_decay` in this schema.
    #[must_use]
    pub const fn imu_ahrs_offset(self) -> usize {
        match self {
            Self::V6_06 => V6_06_IMU_AHRS_OFFSET,
            Self::V7_00 => V7_00_IMU_AHRS_OFFSET,
        }
    }

    /// Return the ordered slice of field descriptors matching wire serialization order.
    #[must_use]
    pub const fn fields(self) -> &'static [AppConfFieldSpec] {
        match self {
            Self::V6_06 => &schema_v6_06::FIELDS,
            Self::V7_00 => &schema_v7_00::FIELDS,
        }
    }

    /// Resolve a schema version from its 4-byte wire signature.
    #[must_use]
    pub const fn from_signature(signature: u32) -> Option<Self> {
        match signature {
            APPCONF_V6_06_SIGNATURE => Some(Self::V6_06),
            APPCONF_V7_00_SIGNATURE => Some(Self::V7_00),
            _ => None,
        }
    }

    /// Resolve a schema version from a firmware `(major, minor)` version pair.
    #[must_use]
    pub const fn from_firmware_version(major: u8, minor: u8) -> Option<Self> {
        match (major, minor) {
            (6, 6) => Some(Self::V6_06),
            (7, 0) => Some(Self::V7_00),
            _ => None,
        }
    }

    /// Return the human-readable firmware label (`"6.06"` or `"7.00"`).
    #[must_use]
    pub const fn firmware_label(self) -> &'static str {
        match self {
            Self::V6_06 => "6.06",
            Self::V7_00 => "7.00",
        }
    }

    fn find_field(self, name: &str) -> Option<&'static AppConfFieldSpec> {
        self.fields().iter().find(|spec| spec.name == name)
    }
}

impl fmt::Display for AppConfSchemaVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.firmware_label())
    }
}

/// Wire encoding and schema metadata for a single `app_configuration` field.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AppConfWireType {
    /// Unsigned 8-bit integer.
    U8,
    /// Signed 8-bit integer.
    I8,
    /// Big-endian unsigned 16-bit integer.
    U16,
    /// Big-endian signed 16-bit integer.
    I16,
    /// Big-endian unsigned 32-bit integer.
    U32,
    /// Big-endian signed 32-bit integer.
    I32,
    /// Canonical `0 | 1` boolean byte.
    Bool,
    /// 8-bit enum discriminant indexed into `variants`.
    Enum {
        /// Ordered enum variant labels from the VESC XML schema.
        variants: &'static [&'static str],
    },
    /// 8-bit flag bitmask described by `bits`.
    Bitfield {
        /// Ordered bit labels from bit 0 through bit 7.
        bits: &'static [&'static str],
    },
    /// Big-endian signed 16-bit integer divided by `scale`.
    Double16 {
        /// Fixed-point multiplier used on the wire.
        scale: f64,
    },
    /// Big-endian signed 32-bit integer divided by `scale`.
    Double32 {
        /// Fixed-point multiplier used on the wire.
        scale: f64,
    },
    /// Big-endian VESC `float32_auto` 32-bit floating-point field.
    Double32Auto,
}

impl AppConfWireType {
    /// Return the encoded width of this wire type in bytes.
    #[must_use]
    pub const fn byte_len(self) -> usize {
        match self {
            Self::U8 | Self::I8 | Self::Bool | Self::Enum { .. } | Self::Bitfield { .. } => 1,
            Self::U16 | Self::I16 | Self::Double16 { .. } => 2,
            Self::U32 | Self::I32 | Self::Double32 { .. } | Self::Double32Auto => 4,
        }
    }
}

/// Static descriptor for a single serialized field in `app_configuration`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AppConfFieldSpec {
    /// Dot-separated VESC parameter name from `<SerOrder>`.
    pub name: &'static str,
    /// Byte offset from the start of the serialized `app_configuration` image.
    pub offset: usize,
    /// Wire representation and schema metadata for this field.
    pub wire_type: AppConfWireType,
}

impl AppConfFieldSpec {
    /// Return the encoded width of this field in bytes.
    #[must_use]
    pub const fn byte_len(self) -> usize {
        self.wire_type.byte_len()
    }
}

/// Typed value for reading or patching an individual `app_configuration` field.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AppConfFieldValue {
    /// Unsigned 8-bit integer value.
    U8(u8),
    /// Signed 8-bit integer value.
    I8(i8),
    /// Unsigned 16-bit integer value.
    U16(u16),
    /// Signed 16-bit integer value.
    I16(i16),
    /// Unsigned 32-bit integer value.
    U32(u32),
    /// Signed 32-bit integer value.
    I32(i32),
    /// Boolean value (`0 | 1` on the wire).
    Bool(bool),
    /// Enum discriminant index (`0..variants.len()`).
    Enum(u8),
    /// Raw 8-bit bitfield mask.
    Bitfield(u8),
    /// Floating-point value for `Double16`, `Double32`, or `Double32Auto`.
    Float(f32),
}

/// Contiguous IMU AHRS filter coefficients inside `app_configuration`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AppConfImuAhrs {
    /// `imu_conf.accel_confidence_decay` coefficient.
    pub accel_confidence_decay: f32,
    /// `imu_conf.mahony_kp` proportional gain.
    pub mahony_kp: f32,
    /// `imu_conf.mahony_ki` integral gain.
    pub mahony_ki: f32,
}

impl AppConfImuAhrs {
    /// Construct an [`AppConfImuAhrs`] after verifying all three floats are finite.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::NonFiniteFloat`] if any coefficient is `NaN` or infinite.
    #[expect(
        clippy::similar_names,
        reason = "Mahony proportional (kp) and integral (ki) gains follow standard VESC naming"
    )]
    pub fn new(
        accel_confidence_decay: f32,
        mahony_kp: f32,
        mahony_ki: f32,
    ) -> Result<Self, AppConfError> {
        let ahrs = Self {
            accel_confidence_decay,
            mahony_kp,
            mahony_ki,
        };
        ahrs.validate_finite()?;
        Ok(ahrs)
    }

    fn validate_finite(self) -> Result<(), AppConfError> {
        if !self.accel_confidence_decay.is_finite() {
            return Err(AppConfError::NonFiniteFloat {
                field: "imu_conf.accel_confidence_decay",
            });
        }
        if !self.mahony_kp.is_finite() {
            return Err(AppConfError::NonFiniteFloat {
                field: "imu_conf.mahony_kp",
            });
        }
        if !self.mahony_ki.is_finite() {
            return Err(AppConfError::NonFiniteFloat {
                field: "imu_conf.mahony_ki",
            });
        }
        Ok(())
    }
}

/// Write mode distinguishing volatile RAM updates from store requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AppConfWriteMode {
    /// `COMM_SET_APPCONF_NO_STORE` (`149`): update RAM only without persistent store.
    NoStore,
    /// `COMM_SET_APPCONF` (`16`): request RAM update and persistent flash/EEPROM store.
    Store,
}

impl AppConfWriteMode {
    /// Return the VESC packet command byte associated with this write mode.
    #[must_use]
    pub const fn command_id(self) -> u8 {
        match self {
            Self::NoStore => COMM_SET_APPCONF_NO_STORE,
            Self::Store => COMM_SET_APPCONF,
        }
    }
}

/// Reason a configuration transaction performed no device write.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AppConfNoWriteReason {
    /// Device configuration already matched the target image byte-for-byte.
    AlreadyMatches,
    /// Operation ran in dry-run mode without sending a write packet.
    DryRun,
    /// Target device schema or image was incompatible with the planned update.
    IncompatibleImage,
}

/// Opaque proof token that post-reboot `COMM_GET_APPCONF` readback matched the stored image.
///
/// This type cannot be constructed directly outside
/// [`DurablePersistenceProof::verify_post_reboot`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DurablePersistenceProof {
    schema: AppConfSchemaVersion,
}

impl DurablePersistenceProof {
    /// Mint a [`DurablePersistenceProof`] after verifying that `post_reboot` matches
    /// `expected` in both schema version and exact wire bytes.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::SchemaMismatch`] if `expected` and `post_reboot` use different
    /// schemas, or [`AppConfError::PostRebootMismatch`] if any wire byte differs.
    pub fn verify_post_reboot(
        expected: &AppConfImage,
        post_reboot: &AppConfImage,
    ) -> Result<Self, AppConfError> {
        if expected.schema() != post_reboot.schema() {
            return Err(AppConfError::SchemaMismatch {
                expected: expected.schema(),
                actual_signature: post_reboot.signature(),
            });
        }
        if expected.as_bytes() != post_reboot.as_bytes() {
            return Err(AppConfError::PostRebootMismatch);
        }
        Ok(Self {
            schema: expected.schema(),
        })
    }

    /// Return the schema version verified by this persistence proof.
    #[must_use]
    pub const fn schema(self) -> AppConfSchemaVersion {
        self.schema
    }
}

/// Outcome of an `app_configuration` write workflow with explicit durability boundaries.
///
/// Acknowledging [`COMM_SET_APPCONF`] (`StoreRequested`) or reading back before reboot
/// never implies durable flash/EEPROM persistence; only [`AppConfWriteOutcome::DurableVerified`]
/// carries a [`DurablePersistenceProof`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppConfWriteOutcome {
    /// No write command was issued.
    NoWrite {
        /// Reason the write was skipped or declined.
        reason: AppConfNoWriteReason,
    },
    /// Volatile [`COMM_SET_APPCONF_NO_STORE`] command was acknowledged by the target.
    LiveAccepted {
        /// Whether an immediate pre-reboot `COMM_GET_APPCONF` readback matched.
        live_readback_verified: bool,
    },
    /// Persistent [`COMM_SET_APPCONF`] command was acknowledged, but durability across reboot
    /// has not yet been verified.
    StoreRequested {
        /// Whether an immediate pre-reboot `COMM_GET_APPCONF` readback matched.
        live_readback_verified: bool,
    },
    /// Post-reboot `COMM_GET_APPCONF` readback matched the intended image byte-for-byte.
    DurableVerified {
        /// Proof minted by [`DurablePersistenceProof::verify_post_reboot`].
        proof: DurablePersistenceProof,
    },
}

impl AppConfWriteOutcome {
    /// Return `true` only when durability has been proven via post-reboot readback.
    #[must_use]
    pub const fn is_durably_verified(&self) -> bool {
        match self {
            Self::DurableVerified { .. } => true,
            Self::NoWrite { .. } | Self::LiveAccepted { .. } | Self::StoreRequested { .. } => false,
        }
    }
}

/// Errors returned by `app_configuration` parsing, field validation, and persistence verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppConfError {
    /// Input had fewer bytes than the 4-byte schema signature.
    TruncatedSignature {
        /// Actual byte length supplied.
        actual: usize,
    },
    /// 4-byte wire signature did not match any supported schema (`6.06` or `7.00`).
    UnknownSignature {
        /// Unrecognized 32-bit signature decoded from the image header.
        signature: u32,
    },
    /// Wire signature did not match the expected schema version.
    SchemaMismatch {
        /// Expected schema version.
        expected: AppConfSchemaVersion,
        /// Actual 32-bit signature present in the input or image.
        actual_signature: u32,
    },
    /// Serialized payload or reply length did not match the required length.
    InvalidLength {
        /// Expected exact byte length.
        expected: usize,
        /// Actual byte length supplied.
        actual: usize,
    },
    /// Reply packet carried an unexpected VESC command byte.
    UnexpectedCommand {
        /// Expected command byte.
        expected: u8,
        /// Actual leading command byte received.
        actual: u8,
    },
    /// Reply to `COMM_GET_APPCONF` / `COMM_GET_APPCONF_DEFAULT` had an unexpected command byte.
    UnexpectedGetReplyCommand {
        /// Actual leading command byte received.
        actual: u8,
    },
    /// Output slice was too small to encode the full `COMM_SET_APPCONF*` packet.
    OutputBufferTooShort {
        /// Available capacity of `out`.
        available: usize,
        /// Required byte count (`1 + schema.byte_len()`).
        required: usize,
    },
    /// Requested field name does not exist in the image's schema.
    UnknownField,
    /// Field offset and length exceeded the image bounds.
    FieldOutOfBounds {
        /// Name of the out-of-bounds field.
        field: &'static str,
        /// Field byte offset.
        offset: usize,
        /// Field byte width.
        len: usize,
        /// Total image byte length.
        image_len: usize,
    },
    /// Supplied [`AppConfFieldValue`] variant does not match the field's [`AppConfWireType`].
    TypeMismatch {
        /// Name of the target field.
        field: &'static str,
    },
    /// Wire boolean byte was neither `0` nor `1`.
    InvalidBoolValue {
        /// Name of the boolean field.
        field: &'static str,
        /// Non-canonical byte observed on the wire.
        value: u8,
    },
    /// Enum discriminant exceeded the schema's variant list.
    EnumOutOfRange {
        /// Name of the enum field.
        field: &'static str,
        /// Discriminant byte supplied or read.
        value: u8,
        /// Number of valid variants defined by the schema.
        variant_count: usize,
    },
    /// Floating-point field value was `NaN` or infinite.
    NonFiniteFloat {
        /// Name of the floating-point field.
        field: &'static str,
    },
    /// Scaled `Double16` or `Double32` value overflowed its target wire integer range.
    ScaledFloatOutOfRange {
        /// Name of the scaled floating-point field.
        field: &'static str,
    },
    /// Field schema defined a non-finite or zero scale factor.
    InvalidScale {
        /// Name of the scaled field.
        field: &'static str,
    },
    /// Post-reboot `COMM_GET_APPCONF` image differed from the expected stored image.
    PostRebootMismatch,
}

impl fmt::Display for AppConfError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TruncatedSignature { actual } => {
                write!(
                    f,
                    "app_configuration image too short for signature: {actual} byte(s)"
                )
            }
            Self::UnknownSignature { signature } => {
                write!(f, "unknown app_configuration signature: 0x{signature:08X}")
            }
            Self::SchemaMismatch {
                expected,
                actual_signature,
            } => write!(
                f,
                "app_configuration schema mismatch: expected {expected} (0x{:08X}), got 0x{actual_signature:08X}",
                expected.signature()
            ),
            Self::InvalidLength { expected, actual } => {
                write!(
                    f,
                    "invalid app_configuration length: expected {expected} byte(s), got {actual}"
                )
            }
            Self::UnexpectedCommand { expected, actual } => {
                write!(
                    f,
                    "unexpected VESC command byte: expected {expected}, got {actual}"
                )
            }
            Self::UnexpectedGetReplyCommand { actual } => {
                write!(
                    f,
                    "unexpected COMM_GET_APPCONF reply command byte: {actual}"
                )
            }
            Self::OutputBufferTooShort {
                available,
                required,
            } => write!(
                f,
                "output buffer too short for app_configuration packet: {available} byte(s) available, need {required}"
            ),
            Self::UnknownField => f.write_str("unknown app_configuration field name"),
            Self::FieldOutOfBounds {
                field,
                offset,
                len,
                image_len,
            } => write!(
                f,
                "field {field} ({offset}..+{len}) out of bounds for {image_len}-byte image"
            ),
            Self::TypeMismatch { field } => {
                write!(f, "value type mismatch for app_configuration field {field}")
            }
            Self::InvalidBoolValue { field, value } => {
                write!(f, "non-canonical boolean byte {value} for field {field}")
            }
            Self::EnumOutOfRange {
                field,
                value,
                variant_count,
            } => write!(
                f,
                "enum value {value} out of range for field {field} ({variant_count} variants)"
            ),
            Self::NonFiniteFloat { field } => {
                write!(f, "non-finite float value for field {field}")
            }
            Self::ScaledFloatOutOfRange { field } => {
                write!(f, "scaled float value out of range for field {field}")
            }
            Self::InvalidScale { field } => {
                write!(f, "invalid scale factor for field {field}")
            }
            Self::PostRebootMismatch => {
                f.write_str("post-reboot app_configuration image does not match expected image")
            }
        }
    }
}

impl core::error::Error for AppConfError {}

/// Allocation-free mutable wire image of a versioned VESC `app_configuration`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppConfImage {
    bytes: [u8; APPCONF_MAX_LEN],
    schema: AppConfSchemaVersion,
}

impl AppConfImage {
    /// Parse a serialized `app_configuration` payload (starting with its 4-byte signature).
    ///
    /// Rejects truncated inputs, trailing bytes, and unknown signatures.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::TruncatedSignature`], [`AppConfError::UnknownSignature`],
    /// or [`AppConfError::InvalidLength`].
    pub fn parse(bytes: &[u8]) -> Result<Self, AppConfError> {
        let Some((sig_bytes, _)) = bytes.split_first_chunk::<APPCONF_SIGNATURE_LEN>() else {
            return Err(AppConfError::TruncatedSignature {
                actual: bytes.len(),
            });
        };
        let signature = u32::from_be_bytes(*sig_bytes);
        let Some(schema) = AppConfSchemaVersion::from_signature(signature) else {
            return Err(AppConfError::UnknownSignature { signature });
        };
        Self::copy_validated(schema, bytes)
    }

    /// Parse a serialized `app_configuration` payload expecting a specific schema version.
    ///
    /// Signature and length are validated before writing into any image buffer.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::TruncatedSignature`], [`AppConfError::SchemaMismatch`],
    /// or [`AppConfError::InvalidLength`].
    pub fn parse_for_schema(
        expected: AppConfSchemaVersion,
        bytes: &[u8],
    ) -> Result<Self, AppConfError> {
        let Some((sig_bytes, _)) = bytes.split_first_chunk::<APPCONF_SIGNATURE_LEN>() else {
            return Err(AppConfError::TruncatedSignature {
                actual: bytes.len(),
            });
        };
        let signature = u32::from_be_bytes(*sig_bytes);
        if signature != expected.signature() {
            return Err(AppConfError::SchemaMismatch {
                expected,
                actual_signature: signature,
            });
        }
        Self::copy_validated(expected, bytes)
    }

    /// Parse a `COMM_GET_APPCONF` (`17`) or `COMM_GET_APPCONF_DEFAULT` (`18`) reply packet.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::InvalidLength`], [`AppConfError::UnexpectedGetReplyCommand`],
    /// or any error from [`Self::parse`].
    pub fn parse_get_reply(reply: &[u8]) -> Result<Self, AppConfError> {
        let Some((&cmd, payload)) = reply.split_first() else {
            return Err(AppConfError::InvalidLength {
                expected: APPCONF_SIGNATURE_LEN.saturating_add(1),
                actual: 0,
            });
        };
        if cmd != COMM_GET_APPCONF && cmd != COMM_GET_APPCONF_DEFAULT {
            return Err(AppConfError::UnexpectedGetReplyCommand { actual: cmd });
        }
        Self::parse(payload)
    }

    /// Return the schema version of this image.
    #[must_use]
    pub const fn schema(&self) -> AppConfSchemaVersion {
        self.schema
    }

    /// Return the 32-bit Castagnoli CRC32C signature of this image's schema.
    #[must_use]
    pub const fn signature(&self) -> u32 {
        self.schema.signature()
    }

    /// Borrow the exact serialized wire bytes for this image's schema.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        let len = self.schema.byte_len();
        self.bytes.get(..len).unwrap_or(&self.bytes)
    }

    /// Return `controller_id` (offset `4` in both `6.06` and `7.00`).
    #[must_use]
    pub fn controller_id(&self) -> u8 {
        self.bytes.get(CONTROLLER_ID_OFFSET).copied().unwrap_or(0)
    }

    /// Set `controller_id` (offset `4` in both `6.06` and `7.00`) without modifying any other byte.
    pub fn set_controller_id(&mut self, id: u8) {
        if let Some(slot) = self.bytes.get_mut(CONTROLLER_ID_OFFSET) {
            *slot = id;
        }
    }

    /// Decode a named field from the wire image.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::UnknownField`] if `name` is not in [`Self::schema`], or a
    /// field-decoding error if the wire bytes contain a non-canonical bool, out-of-range enum,
    /// or non-finite float.
    pub fn get_field(&self, name: &str) -> Result<AppConfFieldValue, AppConfError> {
        let Some(spec) = self.schema.find_field(name) else {
            return Err(AppConfError::UnknownField);
        };
        decode_field(self.as_bytes(), spec)
    }

    /// Validate `value` and patch only the exact wire bytes of `name`, preserving all other bytes.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::UnknownField`], [`AppConfError::TypeMismatch`],
    /// [`AppConfError::EnumOutOfRange`], [`AppConfError::NonFiniteFloat`],
    /// [`AppConfError::ScaledFloatOutOfRange`], or [`AppConfError::InvalidScale`].
    pub fn set_field(&mut self, name: &str, value: AppConfFieldValue) -> Result<(), AppConfError> {
        let Some(spec) = self.schema.find_field(name) else {
            return Err(AppConfError::UnknownField);
        };
        let len = self.schema.byte_len();
        let active = match self.bytes.split_at_mut_checked(len) {
            Some((head, _)) => head,
            None => &mut self.bytes[..],
        };
        encode_field(active, spec, value)
    }

    /// Atomically apply a sequence of `(name, value)` updates.
    ///
    /// All updates are validated and applied against a staging copy first; if any update fails,
    /// `self` remains completely unchanged.
    ///
    /// # Errors
    ///
    /// Returns the first error reported by [`Self::set_field`].
    pub fn apply_patch<'a>(
        &mut self,
        updates: impl IntoIterator<Item = (&'a str, AppConfFieldValue)>,
    ) -> Result<(), AppConfError> {
        let mut staged = *self;
        for (name, value) in updates {
            staged.set_field(name, value)?;
        }
        *self = staged;
        Ok(())
    }

    /// Read the three contiguous IMU AHRS filter coefficients (`accel_confidence_decay`,
    /// `mahony_kp`, `mahony_ki`).
    #[must_use]
    pub fn imu_ahrs(&self) -> AppConfImuAhrs {
        let base = self.schema.imu_ahrs_offset();
        let active = self.as_bytes();
        let decay = read_f32_bits_or_zero(active, base);
        let kp = read_f32_bits_or_zero(active, base.saturating_add(4));
        let ki = read_f32_bits_or_zero(active, base.saturating_add(8));
        AppConfImuAhrs {
            accel_confidence_decay: decay,
            mahony_kp: kp,
            mahony_ki: ki,
        }
    }

    /// Validate and patch the three contiguous IMU AHRS filter coefficients atomically.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::NonFiniteFloat`] if any coefficient is `NaN` or infinite.
    pub fn set_imu_ahrs(&mut self, ahrs: AppConfImuAhrs) -> Result<(), AppConfError> {
        ahrs.validate_finite()?;
        let base = self.schema.imu_ahrs_offset();
        let len = self.schema.byte_len();
        let active = match self.bytes.split_at_mut_checked(len) {
            Some((head, _)) => head,
            None => &mut self.bytes[..],
        };
        write_array(
            active,
            base,
            float32_auto_bits(ahrs.accel_confidence_decay).to_be_bytes(),
            "imu_conf.accel_confidence_decay",
        )?;
        write_array(
            active,
            base.saturating_add(4),
            float32_auto_bits(ahrs.mahony_kp).to_be_bytes(),
            "imu_conf.mahony_kp",
        )?;
        write_array(
            active,
            base.saturating_add(8),
            float32_auto_bits(ahrs.mahony_ki).to_be_bytes(),
            "imu_conf.mahony_ki",
        )
    }

    /// Encode a `COMM_SET_APPCONF` (`16`) or `COMM_SET_APPCONF_NO_STORE` (`149`) command into `out`.
    ///
    /// Returns the total byte count written (`1 + self.as_bytes().len()`).
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::OutputBufferTooShort`] without modifying `out` if `out` is smaller
    /// than `1 + self.as_bytes().len()`.
    pub fn encode_set_command(
        &self,
        mode: AppConfWriteMode,
        out: &mut [u8],
    ) -> Result<usize, AppConfError> {
        let payload = self.as_bytes();
        let Some(required) = payload.len().checked_add(1) else {
            return Err(AppConfError::OutputBufferTooShort {
                available: out.len(),
                required: usize::MAX,
            });
        };
        let Some(dst) = out.get_mut(..required) else {
            return Err(AppConfError::OutputBufferTooShort {
                available: out.len(),
                required,
            });
        };
        let Some((cmd_slot, body_slot)) = dst.split_first_mut() else {
            return Err(AppConfError::OutputBufferTooShort {
                available: out.len(),
                required,
            });
        };
        *cmd_slot = mode.command_id();
        for (dst_byte, &src_byte) in body_slot.iter_mut().zip(payload) {
            *dst_byte = src_byte;
        }
        Ok(required)
    }

    /// Validate a 1-byte acknowledgment reply for `COMM_SET_APPCONF` or `COMM_SET_APPCONF_NO_STORE`.
    ///
    /// # Errors
    ///
    /// Returns [`AppConfError::InvalidLength`] if `reply` is not exactly 1 byte, or
    /// [`AppConfError::UnexpectedCommand`] if its command byte does not match `mode`.
    pub fn validate_set_ack(mode: AppConfWriteMode, reply: &[u8]) -> Result<(), AppConfError> {
        let expected = mode.command_id();
        let Some((&actual, rest)) = reply.split_first() else {
            return Err(AppConfError::InvalidLength {
                expected: 1,
                actual: 0,
            });
        };
        if actual != expected {
            return Err(AppConfError::UnexpectedCommand { expected, actual });
        }
        if !rest.is_empty() {
            return Err(AppConfError::InvalidLength {
                expected: 1,
                actual: reply.len(),
            });
        }
        Ok(())
    }

    fn copy_validated(schema: AppConfSchemaVersion, bytes: &[u8]) -> Result<Self, AppConfError> {
        let expected = schema.byte_len();
        if bytes.len() != expected {
            return Err(AppConfError::InvalidLength {
                expected,
                actual: bytes.len(),
            });
        }
        let mut backing = [0_u8; APPCONF_MAX_LEN];
        let Some(dst) = backing.get_mut(..expected) else {
            return Err(AppConfError::InvalidLength {
                expected,
                actual: APPCONF_MAX_LEN,
            });
        };
        for (dst_byte, &src_byte) in dst.iter_mut().zip(bytes) {
            *dst_byte = src_byte;
        }
        Ok(Self {
            bytes: backing,
            schema,
        })
    }
}

fn read_f32_bits_or_zero(bytes: &[u8], offset: usize) -> f32 {
    let Some(end) = offset.checked_add(4) else {
        return 0.0;
    };
    let Some(slice) = bytes.get(offset..end) else {
        return 0.0;
    };
    match <&[u8; 4]>::try_from(slice) {
        Ok(arr) => f32::from_bits(u32::from_be_bytes(*arr)),
        Err(_) => 0.0,
    }
}

fn read_array<const N: usize>(
    bytes: &[u8],
    offset: usize,
    field: &'static str,
) -> Result<[u8; N], AppConfError> {
    let image_len = bytes.len();
    let Some(end) = offset.checked_add(N) else {
        return Err(AppConfError::FieldOutOfBounds {
            field,
            offset,
            len: N,
            image_len,
        });
    };
    let Some(slice) = bytes.get(offset..end) else {
        return Err(AppConfError::FieldOutOfBounds {
            field,
            offset,
            len: N,
            image_len,
        });
    };
    <&[u8; N]>::try_from(slice)
        .copied()
        .map_err(|_| AppConfError::FieldOutOfBounds {
            field,
            offset,
            len: N,
            image_len,
        })
}

fn write_array<const N: usize>(
    bytes: &mut [u8],
    offset: usize,
    value: [u8; N],
    field: &'static str,
) -> Result<(), AppConfError> {
    let image_len = bytes.len();
    let Some(end) = offset.checked_add(N) else {
        return Err(AppConfError::FieldOutOfBounds {
            field,
            offset,
            len: N,
            image_len,
        });
    };
    let Some(slot) = bytes.get_mut(offset..end) else {
        return Err(AppConfError::FieldOutOfBounds {
            field,
            offset,
            len: N,
            image_len,
        });
    };
    for (dst, src) in slot.iter_mut().zip(value) {
        *dst = src;
    }
    Ok(())
}

fn decode_field(bytes: &[u8], spec: &AppConfFieldSpec) -> Result<AppConfFieldValue, AppConfError> {
    match spec.wire_type {
        AppConfWireType::U8 => {
            let [b] = read_array::<1>(bytes, spec.offset, spec.name)?;
            Ok(AppConfFieldValue::U8(b))
        }
        AppConfWireType::I8 => {
            let raw = read_array::<1>(bytes, spec.offset, spec.name)?;
            Ok(AppConfFieldValue::I8(i8::from_be_bytes(raw)))
        }
        AppConfWireType::U16 => {
            let raw = read_array::<2>(bytes, spec.offset, spec.name)?;
            Ok(AppConfFieldValue::U16(u16::from_be_bytes(raw)))
        }
        AppConfWireType::I16 => {
            let raw = read_array::<2>(bytes, spec.offset, spec.name)?;
            Ok(AppConfFieldValue::I16(i16::from_be_bytes(raw)))
        }
        AppConfWireType::U32 => {
            let raw = read_array::<4>(bytes, spec.offset, spec.name)?;
            Ok(AppConfFieldValue::U32(u32::from_be_bytes(raw)))
        }
        AppConfWireType::I32 => {
            let raw = read_array::<4>(bytes, spec.offset, spec.name)?;
            Ok(AppConfFieldValue::I32(i32::from_be_bytes(raw)))
        }
        AppConfWireType::Bool => {
            let [b] = read_array::<1>(bytes, spec.offset, spec.name)?;
            let Some(val) = decode_wire_bool(b) else {
                return Err(AppConfError::InvalidBoolValue {
                    field: spec.name,
                    value: b,
                });
            };
            Ok(AppConfFieldValue::Bool(val))
        }
        AppConfWireType::Enum { variants } => {
            let [b] = read_array::<1>(bytes, spec.offset, spec.name)?;
            if usize::from(b) >= variants.len() {
                return Err(AppConfError::EnumOutOfRange {
                    field: spec.name,
                    value: b,
                    variant_count: variants.len(),
                });
            }
            Ok(AppConfFieldValue::Enum(b))
        }
        AppConfWireType::Bitfield { .. } => {
            let [b] = read_array::<1>(bytes, spec.offset, spec.name)?;
            Ok(AppConfFieldValue::Bitfield(b))
        }
        AppConfWireType::Double16 { scale } => {
            validate_scale(scale, spec.name)?;
            let raw = i16::from_be_bytes(read_array::<2>(bytes, spec.offset, spec.name)?);
            let value = f64_to_f32_checked(f64::from(raw) / scale, spec.name)?;
            Ok(AppConfFieldValue::Float(value))
        }
        AppConfWireType::Double32 { scale } => {
            validate_scale(scale, spec.name)?;
            let raw = i32::from_be_bytes(read_array::<4>(bytes, spec.offset, spec.name)?);
            let value = f64_to_f32_checked(f64::from(raw) / scale, spec.name)?;
            Ok(AppConfFieldValue::Float(value))
        }
        AppConfWireType::Double32Auto => {
            let raw = u32::from_be_bytes(read_array::<4>(bytes, spec.offset, spec.name)?);
            let value = f32::from_bits(raw);
            if !value.is_finite() {
                return Err(AppConfError::NonFiniteFloat { field: spec.name });
            }
            Ok(AppConfFieldValue::Float(value))
        }
    }
}

fn encode_field(
    bytes: &mut [u8],
    spec: &AppConfFieldSpec,
    value: AppConfFieldValue,
) -> Result<(), AppConfError> {
    match (spec.wire_type, value) {
        (AppConfWireType::U8, AppConfFieldValue::U8(v))
        | (AppConfWireType::Bitfield { .. }, AppConfFieldValue::Bitfield(v)) => {
            write_array(bytes, spec.offset, [v], spec.name)
        }
        (AppConfWireType::I8, AppConfFieldValue::I8(v)) => {
            write_array(bytes, spec.offset, v.to_be_bytes(), spec.name)
        }
        (AppConfWireType::U16, AppConfFieldValue::U16(v)) => {
            write_array(bytes, spec.offset, v.to_be_bytes(), spec.name)
        }
        (AppConfWireType::I16, AppConfFieldValue::I16(v)) => {
            write_array(bytes, spec.offset, v.to_be_bytes(), spec.name)
        }
        (AppConfWireType::U32, AppConfFieldValue::U32(v)) => {
            write_array(bytes, spec.offset, v.to_be_bytes(), spec.name)
        }
        (AppConfWireType::I32, AppConfFieldValue::I32(v)) => {
            write_array(bytes, spec.offset, v.to_be_bytes(), spec.name)
        }
        (AppConfWireType::Bool, AppConfFieldValue::Bool(v)) => {
            write_array(bytes, spec.offset, [u8::from(v)], spec.name)
        }
        (AppConfWireType::Enum { variants }, AppConfFieldValue::Enum(v)) => {
            if usize::from(v) >= variants.len() {
                return Err(AppConfError::EnumOutOfRange {
                    field: spec.name,
                    value: v,
                    variant_count: variants.len(),
                });
            }
            write_array(bytes, spec.offset, [v], spec.name)
        }
        (AppConfWireType::Double16 { scale }, AppConfFieldValue::Float(v)) => {
            validate_scale(scale, spec.name)?;
            if !v.is_finite() {
                return Err(AppConfError::NonFiniteFloat { field: spec.name });
            }
            let scaled = f64::from(v) * scale;
            let rounded = round_f64_to_i16(scaled, spec.name)?;
            write_array(bytes, spec.offset, rounded.to_be_bytes(), spec.name)
        }
        (AppConfWireType::Double32 { scale }, AppConfFieldValue::Float(v)) => {
            validate_scale(scale, spec.name)?;
            if !v.is_finite() {
                return Err(AppConfError::NonFiniteFloat { field: spec.name });
            }
            let scaled = f64::from(v) * scale;
            let rounded = round_f64_to_i32(scaled, spec.name)?;
            write_array(bytes, spec.offset, rounded.to_be_bytes(), spec.name)
        }
        (AppConfWireType::Double32Auto, AppConfFieldValue::Float(v)) => {
            if !v.is_finite() {
                return Err(AppConfError::NonFiniteFloat { field: spec.name });
            }
            write_array(
                bytes,
                spec.offset,
                float32_auto_bits(v).to_be_bytes(),
                spec.name,
            )
        }
        _ => Err(AppConfError::TypeMismatch { field: spec.name }),
    }
}

fn validate_scale(scale: f64, field: &'static str) -> Result<(), AppConfError> {
    if !scale.is_finite() || scale.abs().to_bits() == 0 {
        return Err(AppConfError::InvalidScale { field });
    }
    Ok(())
}

#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    reason = "VESC scaled double fields decode to f32 in AppConfFieldValue::Float"
)]
fn f64_to_f32_checked(value: f64, field: &'static str) -> Result<f32, AppConfError> {
    let narrow = value as f32;
    if !narrow.is_finite() {
        return Err(AppConfError::NonFiniteFloat { field });
    }
    Ok(narrow)
}

#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    reason = "scaled value is range-checked strictly inside (-32768.5, 32767.5) before truncation"
)]
fn round_f64_to_i16(scaled: f64, field: &'static str) -> Result<i16, AppConfError> {
    if !scaled.is_finite() || scaled <= -32_768.5_f64 || scaled >= 32_767.5_f64 {
        return Err(AppConfError::ScaledFloatOutOfRange { field });
    }
    let trunc = scaled as i32;
    let frac = scaled - f64::from(trunc);
    let rounded = if frac >= 0.5_f64 {
        trunc.checked_add(1)
    } else if frac <= -0.5_f64 {
        trunc.checked_sub(1)
    } else {
        Some(trunc)
    };
    let Some(val) = rounded else {
        return Err(AppConfError::ScaledFloatOutOfRange { field });
    };
    i16::try_from(val).map_err(|_| AppConfError::ScaledFloatOutOfRange { field })
}

#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    reason = "scaled value is range-checked strictly inside (-2147483648.5, 2147483647.5) before truncation"
)]
fn round_f64_to_i32(scaled: f64, field: &'static str) -> Result<i32, AppConfError> {
    if !scaled.is_finite() || scaled <= -2_147_483_648.5_f64 || scaled >= 2_147_483_647.5_f64 {
        return Err(AppConfError::ScaledFloatOutOfRange { field });
    }
    let trunc = scaled as i32;
    let frac = scaled - f64::from(trunc);
    let rounded = if frac >= 0.5_f64 {
        trunc.checked_add(1)
    } else if frac <= -0.5_f64 {
        trunc.checked_sub(1)
    } else {
        Some(trunc)
    };
    rounded.ok_or(AppConfError::ScaledFloatOutOfRange { field })
}

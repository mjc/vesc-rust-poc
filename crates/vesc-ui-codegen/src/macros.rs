/// Construct and validate a layout. Supply a [`UiMetadata`](crate::UiMetadata)
/// expression followed by optional config, realtime and magic entries in that
/// order. Widget identifiers are unique across screens. The first argument to
/// each control names the field it binds to.
///
/// ```
/// use vesc_ui_codegen::{ConfigUi, RealtimeUi, UiMetadata, vesc_ui};
///
/// #[derive(ConfigUi)]
/// #[vesc_ui(read_id = 1, write_id = 2)]
/// struct Settings {
///     enabled: bool,
///     limit: u16,
///     #[vesc_ui(enum_variants = "Eco,Sport")]
///     mode: u8,
/// }
/// #[derive(RealtimeUi)]
/// #[vesc_ui(id = 3)]
/// struct Sample { speed: f32 }
///
/// let layout = vesc_ui! {
///     metadata: UiMetadata {
///         package_id: "drive".into(), title: "Drive".into(),
///         version: "1.0".into(), fullscreen: false, description: None,
///     },
///     config: Settings,
///     realtime: Sample,
///     app_magic: &[0x42],
///     screen drive("Drive") {
///         section setup("Settings") {
///             toggle power(enabled)
///             slider cap(limit, 0.0, 100.0, 1.0)
///             choice profile(mode)
///         }
///         section live("Speed") {
///             readout speed_text(speed)
///             bar_gauge speed_bar(speed, 0.0, 50.0, 40.0)
///             status_banner hint("Check the speed limit", "Use Apply to save changes.")
///         }
///     }
/// }?;
/// assert_eq!(layout.package().screens.len(), 1);
/// # Ok::<(), vesc_ui_codegen::SchemaError>(())
/// ```
#[macro_export]
macro_rules! vesc_ui {
    (
        metadata: $meta:expr,
        $(config: $cfg:ty,)?
        $(realtime: $rt:ty,)?
        $(app_magic: $magic:expr,)?
        $(screen $screen:ident ($title:expr) {
            $(section $section:ident ($name:expr) {
                $($kind:ident $id:ident ($($args:tt)*))*
            })*
        })*
    ) => {
        $crate::UiPackage {
            schema_version: $crate::UI_SCHEMA_VERSION,
            metadata: $meta,
            protocol: $crate::ProtocolSpec {
                config: $crate::vesc_ui!(@opt $(<$cfg as $crate::ConfigUiSchema>::config_protocol())?),
                realtime: $crate::vesc_ui!(@opt $(<$rt as $crate::RealtimeUiSchema>::realtime_protocol())?),
                app_magic: $crate::vesc_ui!(@opt $(($magic).to_vec())?),
            },
            screens: vec![$($crate::UiScreen {
                id: stringify!($screen).into(),
                title: ($title).into(),
                sections: vec![$($crate::UiSection {
                    id: stringify!($section).into(),
                    title: ($name).into(),
                    widgets: vec![$($crate::vesc_ui!(@$kind $id ($($args)*))),*],
                }),*],
            }),*],
        }.validate()
    };
    (@opt) => { None };
    (@opt $value:expr) => { Some($value) };
    (@slider $id:ident ($f:ident, $min:expr, $max:expr, $step:expr)) => {
        $crate::UiWidget::Slider {
            id: stringify!($id).into(), field: stringify!($f).into(),
            min: $min, max: $max, step: $step, label: None, unit: None,
        }
    };
    (@toggle $id:ident ($f:ident)) => {
        $crate::UiWidget::Toggle {
            id: stringify!($id).into(), field: stringify!($f).into(), label: None,
        }
    };
    (@choice $id:ident ($f:ident)) => {
        $crate::UiWidget::Choice {
            id: stringify!($id).into(), field: stringify!($f).into(), label: None,
        }
    };
    (@readout $id:ident ($f:ident $(, $digits:expr)?)) => {
        $crate::UiWidget::Readout {
            id: stringify!($id).into(), field: stringify!($f).into(),
            label: None, unit: None, decimals: $crate::vesc_ui!(@opt $($digits)?),
        }
    };
    (@bar_gauge $id:ident ($f:ident, $min:expr, $max:expr $(, $warn:expr)?)) => {
        $crate::UiWidget::BarGauge {
            id: stringify!($id).into(), field: stringify!($f).into(),
            min: $min, max: $max, warn_above: $crate::vesc_ui!(@opt $($warn)?),
            label: None, unit: None,
        }
    };
    (@status_banner $id:ident ($title:expr $(, $sub:expr)?)) => {
        $crate::UiWidget::StatusBanner {
            id: stringify!($id).into(), title: ($title).into(),
            subtitle: $crate::vesc_ui!(@opt $(($sub).into())?),
        }
    };
}

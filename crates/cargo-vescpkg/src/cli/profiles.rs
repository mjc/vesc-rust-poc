use std::fmt::Write as _;
use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Args, Subcommand};
use vescpkg_client::{
    BleSelector, CanNodeId, DeviceProfile, DeviceTarget, ProfileError, ProfileName, ProfileRoute,
    ProfileStore, format_controller_uuid, parse_controller_uuid,
};

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct DeviceProfileArgs {
    /// Override the profile store file path (defaults to VESCPKG_PROFILES_PATH or user config).
    #[arg(long, global = true, value_name = "PATH")]
    pub(super) store: Option<PathBuf>,
    #[command(subcommand)]
    pub(super) command: DeviceProfileCommand,
}

#[derive(Debug, Clone, PartialEq, Eq, Subcommand)]
pub(super) enum DeviceProfileCommand {
    /// Add a saved VESC device profile.
    Add(ProfileAddArgs),
    /// Rename an existing saved device profile while preserving its stable ID.
    Rename(ProfileRenameArgs),
    /// Remove a saved device profile by name or stable ID.
    Remove(ProfileSelectorArgs),
    /// List all saved device profiles.
    List(ProfileListArgs),
    /// Show details for a single saved device profile.
    Show(ProfileShowArgs),
    /// Resolve a saved device profile to its shared target route without opening a session.
    Resolve(ProfileResolveArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct ProfileAddArgs {
    /// Profile name (1..=64 ASCII letters, digits, '-', '_', or '.').
    pub(super) name: String,
    /// BLE device name to match during scan.
    #[arg(long = "device", conflicts_with_all = ["port", "usb"])]
    pub(super) device_name: Option<String>,
    /// BLE device address to match during scan.
    #[arg(long, conflicts_with_all = ["port", "usb"])]
    pub(super) address: Option<String>,
    /// Serial device path to open directly instead of BLE.
    #[arg(long, value_name = "PATH", conflicts_with_all = ["device_name", "address", "usb"])]
    pub(super) port: Option<String>,
    /// Auto-detect an attached USB VESC serial port.
    #[arg(long, conflicts_with_all = ["device_name", "address", "port"])]
    pub(super) usb: bool,
    /// Forward commands through this bridge to CAN node 0 through 254.
    #[arg(long, value_name = "ID")]
    pub(super) can_id: Option<CanNodeId>,
    /// Optional 24-hex-character VESC MCU UUID to record on the profile.
    #[arg(long, value_name = "HEX")]
    pub(super) controller_uuid: Option<String>,
    /// Optional hardware model name to record on the profile.
    #[arg(long, value_name = "NAME")]
    pub(super) hw_name: Option<String>,
    /// Set the newly added profile as the default profile.
    #[arg(long)]
    pub(super) default: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct ProfileRenameArgs {
    /// Existing profile name or stable UUID.
    pub(super) selector: String,
    /// New profile name.
    pub(super) new_name: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct ProfileSelectorArgs {
    /// Saved profile name or stable UUID.
    pub(super) selector: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct ProfileListArgs {
    /// Emit JSON output instead of human-readable lines.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct ProfileShowArgs {
    /// Saved profile name or stable UUID.
    pub(super) selector: String,
    /// Emit JSON output instead of human-readable lines.
    #[arg(long)]
    pub(super) json: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct ProfileResolveArgs {
    /// Saved profile name or stable UUID.
    pub(super) selector: String,
    /// Verify saved serial port paths exist on disk before returning.
    #[arg(long)]
    pub(super) check_path: bool,
    /// Emit JSON output instead of human-readable lines.
    #[arg(long)]
    pub(super) json: bool,
}

pub(super) fn run_device_profile(args: DeviceProfileArgs) -> ExitCode {
    match execute_profile_command(args) {
        Ok(output) => {
            if !output.is_empty() {
                print!("{output}");
            }
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("device profile failed: {error}");
            ExitCode::FAILURE
        }
    }
}

pub(super) fn execute_profile_command(args: DeviceProfileArgs) -> Result<String, String> {
    let mut store = match args.store {
        Some(path) => ProfileStore::load(path),
        None => ProfileStore::load_default(),
    }
    .map_err(|error| error.to_string())?;

    match args.command {
        DeviceProfileCommand::Add(add) => handle_add(&mut store, add),
        DeviceProfileCommand::Rename(rename) => handle_rename(&mut store, &rename),
        DeviceProfileCommand::Remove(remove) => handle_remove(&mut store, &remove),
        DeviceProfileCommand::List(list) => handle_list(&store, list.json),
        DeviceProfileCommand::Show(show) => handle_show(&store, &show),
        DeviceProfileCommand::Resolve(resolve) => handle_resolve(&store, &resolve),
    }
}

fn handle_add(store: &mut ProfileStore, args: ProfileAddArgs) -> Result<String, String> {
    let name = ProfileName::parse(&args.name).map_err(|e| e.to_string())?;
    let mut target = match (args.port, args.usb, args.device_name, args.address) {
        (Some(port), false, None, None) => DeviceTarget::SerialPort(port),
        (None, true, None, None) => DeviceTarget::Usb,
        (None, false, Some(dev), Some(addr)) => DeviceTarget::Ble(BleSelector::NameAndAddress {
            name: dev,
            address: addr,
        }),
        (None, false, Some(dev), None) => DeviceTarget::Ble(BleSelector::Name(dev)),
        (None, false, None, Some(addr)) => DeviceTarget::Ble(BleSelector::Address(addr)),
        (None, false, None, None) => DeviceTarget::Auto,
        _ => return Err("device route flags cannot be combined".to_owned()),
    };
    if let Some(node) = args.can_id {
        target = target.with_can_node(node)?;
    }
    let route = ProfileRoute::try_from_target(target).map_err(|e| e.to_string())?;
    let controller_uuid = args
        .controller_uuid
        .as_deref()
        .map(parse_controller_uuid)
        .transpose()
        .map_err(|e| e.to_string())?;
    let added = store
        .add(name, route, controller_uuid, args.hw_name)
        .map_err(|e| e.to_string())?
        .clone();
    if args.default {
        store
            .set_default(Some(added.name().as_str()))
            .map_err(|e| e.to_string())?;
    }
    store.save().map_err(|e| e.to_string())?;
    Ok(format!(
        "Added device profile `{}` (id: {}, route: {})\n",
        added.name(),
        added.id(),
        added.route().summary()
    ))
}

fn handle_rename(store: &mut ProfileStore, args: &ProfileRenameArgs) -> Result<String, String> {
    let new_name = ProfileName::parse(&args.new_name).map_err(|e| e.to_string())?;
    let renamed = store
        .rename(&args.selector, new_name)
        .map_err(|e| e.to_string())?
        .clone();
    store.save().map_err(|e| e.to_string())?;
    Ok(format!(
        "Renamed device profile `{}` -> `{}` (id: {})\n",
        args.selector,
        renamed.name(),
        renamed.id()
    ))
}

fn handle_remove(store: &mut ProfileStore, args: &ProfileSelectorArgs) -> Result<String, String> {
    let removed = store.remove(&args.selector).map_err(|e| e.to_string())?;
    store.save().map_err(|e| e.to_string())?;
    Ok(format!(
        "Removed device profile `{}` (id: {})\n",
        removed.name(),
        removed.id()
    ))
}

fn handle_list(store: &ProfileStore, json: bool) -> Result<String, String> {
    if json {
        let mut encoded =
            serde_json::to_string_pretty(&store.to_json()).map_err(|error| error.to_string())?;
        encoded.push('\n');
        return Ok(encoded);
    }
    if store.list().is_empty() {
        return Ok("No saved device profiles.\n".to_owned());
    }
    let default_id = store.default_profile_id();
    let mut out = String::new();
    for profile in store.list() {
        let marker = if default_id == Some(profile.id()) {
            " (default)"
        } else {
            ""
        };
        let _ = writeln!(
            out,
            "{}{marker}\tid={}\troute={}",
            profile.name(),
            profile.id(),
            profile.route().summary()
        );
    }
    Ok(out)
}

fn handle_show(store: &ProfileStore, args: &ProfileShowArgs) -> Result<String, String> {
    let profile = store.get(&args.selector).map_err(|e| e.to_string())?;
    if args.json {
        let mut encoded =
            serde_json::to_string_pretty(&profile.to_json()).map_err(|error| error.to_string())?;
        encoded.push('\n');
        return Ok(encoded);
    }
    Ok(format_profile_details(
        profile,
        store.default_profile_id() == Some(profile.id()),
    ))
}

fn handle_resolve(store: &ProfileStore, args: &ProfileResolveArgs) -> Result<String, String> {
    let profile = store.get(&args.selector).map_err(|e| e.to_string())?;
    let target: Result<DeviceTarget, ProfileError> = if args.check_path {
        store.resolve_target_checked(&args.selector)
    } else {
        store.resolve_target(&args.selector)
    };
    let target = target.map_err(|e| e.to_string())?;
    let label = target.clone().into_loopback_target().progress_label();
    if args.json {
        let mut encoded = serde_json::to_string_pretty(&serde_json::json!({
            "id": profile.id().to_string(),
            "name": profile.name().as_str(),
            "route": profile.route().summary(),
            "target_label": label,
        }))
        .map_err(|error| error.to_string())?;
        encoded.push('\n');
        return Ok(encoded);
    }
    Ok(format!(
        "name={} id={} route={} target={label}\n",
        profile.name(),
        profile.id(),
        profile.route().summary()
    ))
}

fn format_profile_details(profile: &DeviceProfile, is_default: bool) -> String {
    let mut out = format!(
        "name: {}\nid: {}\nroute: {}\ndefault: {is_default}\n",
        profile.name(),
        profile.id(),
        profile.route().summary()
    );
    if let Some(hw) = profile.hw_name() {
        let _ = writeln!(out, "hw_name: {hw}");
    }
    if let Some(uuid) = profile.controller_uuid() {
        let _ = writeln!(out, "controller_uuid: {}", format_controller_uuid(uuid));
    }
    out
}

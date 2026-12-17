use std::fmt::Write as _;
use std::process::ExitCode;

use clap::{Args, Subcommand};
use vescpkg_client::{CanNodeId, CanRoute, DeviceArgs, LoopbackTarget, VescClientError};

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct DeviceCanArgs {
    #[command(subcommand)]
    pub(super) command: DeviceCanCommand,
}

#[derive(Debug, Clone, PartialEq, Eq, Subcommand)]
pub(super) enum DeviceCanCommand {
    /// Discover CAN nodes through the directly connected controller.
    Scan(CanScanArgs),
}

#[derive(Debug, Clone, PartialEq, Eq, Args)]
pub(super) struct CanScanArgs {
    #[command(flatten)]
    pub(super) device: DeviceArgs,
    /// Emit the bridge label and discovered node IDs as JSON.
    #[arg(long)]
    pub(super) json: bool,
}

pub(super) fn run_device_can(args: DeviceCanArgs) -> ExitCode {
    let DeviceCanCommand::Scan(scan) = args.command;
    match execute_can_scan_with(scan, |target| {
        let mut session = vescpkg_client::open_vesc_session(target)?;
        let nodes = session.ping_can();
        let disconnected = session.disconnect();
        let nodes = nodes?;
        disconnected?;
        Ok(nodes)
    }) {
        Ok(output) => {
            print!("{output}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("device can scan failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn execute_can_scan_with(
    args: CanScanArgs,
    ping: impl FnOnce(&LoopbackTarget) -> Result<Vec<CanNodeId>, VescClientError>,
) -> Result<String, String> {
    if args.device.can_id.is_some() {
        return Err(
            "CAN scan queries the local bridge directly and does not accept --can-id".to_owned(),
        );
    }
    // A saved profile may select a remote node. Discovery always runs on its bridge.
    let target = args
        .device
        .try_into_loopback_target()?
        .with_can_route(CanRoute::Local);
    let mut nodes = ping(&target).map_err(|error| error.to_string())?;
    nodes.sort_unstable();
    Ok(format_can_scan(&target.progress_label(), &nodes, args.json))
}

fn format_can_scan(bridge: &str, nodes: &[CanNodeId], json: bool) -> String {
    if json {
        let can_ids: Vec<u8> = nodes.iter().copied().map(CanNodeId::as_u8).collect();
        let result = serde_json::json!({ "bridge": bridge, "can_ids": can_ids });
        return format!("{result}\n");
    }
    if nodes.is_empty() {
        return "No CAN nodes discovered.\n".to_owned();
    }
    let mut output = String::new();
    for node in nodes {
        let _ = writeln!(output, "CAN node {node}");
    }
    output
}

#[cfg(test)]
mod tests {
    use super::{CanNodeId, CanScanArgs, DeviceArgs, execute_can_scan_with};

    #[test]
    fn scan_rejects_can_id_before_opening_the_bridge() {
        let args = CanScanArgs {
            device: DeviceArgs {
                can_id: Some(CanNodeId::MIN),
                ..DeviceArgs::default()
            },
            json: false,
        };
        let error = execute_can_scan_with(args, |_| panic!("unexpected bridge access"))
            .expect_err("explicit CAN destination");
        assert!(error.contains("--can-id"));
        assert!(error.contains("local bridge"));
    }

    #[test]
    fn scan_formats_empty_and_sorted_results() {
        for (nodes, human, ids) in [
            (vec![], "No CAN nodes discovered.\n", serde_json::json!([])),
            (
                vec![CanNodeId::MAX, CanNodeId::MIN],
                "CAN node 0\nCAN node 254\n",
                serde_json::json!([0, 254]),
            ),
        ] {
            let scan = |json| {
                let args = CanScanArgs {
                    device: DeviceArgs {
                        usb: true,
                        ..DeviceArgs::default()
                    },
                    json,
                };
                execute_can_scan_with(args, |bridge| {
                    assert!(bridge.can_route().is_local());
                    Ok(nodes.clone())
                })
                .expect("scan")
            };
            assert_eq!(scan(false), human);
            let result: serde_json::Value = serde_json::from_str(&scan(true)).expect("scan JSON");
            assert_eq!(
                result,
                serde_json::json!({"bridge": "USB VESC", "can_ids": ids})
            );
        }
    }
}

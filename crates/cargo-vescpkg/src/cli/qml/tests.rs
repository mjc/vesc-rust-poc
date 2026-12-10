use std::path::PathBuf;

use crate::cli::{Command, parse_args};
use crate::deploy;

#[test]
fn qml_read_parses_flags_and_extracts_tab_title() {
    let Command::QmlRead(args) = parse_args([
        "cargo-vescpkg",
        "qml-read",
        "--vescpkg",
        "Float-Out-Boy-0.1.0.vescpkg",
        "-o",
        "dump.qml",
    ])
    .expect("qml-read flags parse") else {
        panic!("expected QmlRead command");
    };
    assert_eq!(
        args.vescpkg,
        Some(PathBuf::from("Float-Out-Boy-0.1.0.vescpkg"))
    );
    assert_eq!(args.output, Some(PathBuf::from("dump.qml")));
    assert_eq!(
        deploy::extract_qml_tab_title(
            "Item{id:mainItem\nproperty string tabTitle:\"Float Out Boy\"\n}"
        ),
        Some("Float Out Boy".to_owned())
    );
    assert_eq!(
        deploy::extract_qml_tab_title(
            "// tabTitle is shown below\n/* property string tabTitle: \"ignored\" */\nItem {\n  property string otherTabTitle: \"nope\"\n  property string tabTitle: \"Float \\\"Out\\\" Boy\"\n}"
        ),
        Some("Float \"Out\" Boy".to_owned())
    );
    assert_eq!(
        deploy::extract_qml_tab_title("// property string tabTitle: \"only in comment\""),
        None
    );
    assert_eq!(
        deploy::extract_qml_tab_title(
            "Item {\n  var s = cond ? tabTitle : \"Fallback\";\n  var r = /[']/;\n  var u = `café`;\n  property string tabTitle: \"Real Title\"\n}"
        ),
        Some("Real Title".to_owned())
    );

    let dir = tempfile::tempdir().expect("temp dir");
    let pkg = dir.path().join("Float-Out-Boy.vescpkg");
    let other = dir.path().join("dump.qml");
    let hardlink = dir.path().join("pkg-hardlink.vescpkg");
    std::fs::write(&pkg, b"vescpkg").expect("write pkg");
    std::fs::hard_link(&pkg, &hardlink).expect("create hard link");
    assert!(super::validate_qml_read_paths(Some(&pkg), Some(&pkg)).is_err());
    assert!(super::validate_qml_read_paths(Some(&hardlink), Some(&pkg)).is_err());
    #[cfg(unix)]
    {
        let symlink = dir.path().join("pkg-symlink.vescpkg");
        std::os::unix::fs::symlink(&pkg, &symlink).expect("create symlink");
        assert!(super::validate_qml_read_paths(Some(&symlink), Some(&pkg)).is_err());
    }
    assert!(super::validate_qml_read_paths(Some(&other), Some(&pkg)).is_ok());

    // Atomic write must replace symlink/hardlink directory entries rather than truncating `pkg`.
    let alias_target = dir.path().join("alias-out.qml");
    std::fs::hard_link(&pkg, &alias_target).expect("create alias hard link");
    super::write_file_atomically(&alias_target, b"Item {}").expect("atomic write");
    assert_eq!(std::fs::read(&pkg).expect("read pkg"), b"vescpkg");
    assert_eq!(
        std::fs::read(&alias_target).expect("read output"),
        b"Item {}"
    );
    #[cfg(unix)]
    {
        let sym_out = dir.path().join("sym-out.qml");
        std::os::unix::fs::symlink(&pkg, &sym_out).expect("create alias symlink");
        super::write_file_atomically(&sym_out, b"Item { id: x }").expect("atomic symlink write");
        assert_eq!(
            std::fs::read(&pkg).expect("read pkg after symlink write"),
            b"vescpkg"
        );
        assert_eq!(
            std::fs::read(&sym_out).expect("read sym output"),
            b"Item { id: x }"
        );
    }

    assert_eq!(super::first_byte_mismatch(b"abc", b"abc"), None);
    assert_eq!(
        super::first_byte_mismatch(b"abc", b"axc"),
        Some((1, Some(b'b'), Some(b'x')))
    );
    assert_eq!(
        super::first_byte_mismatch(b"ab", b"abc"),
        Some((2, None, Some(b'c')))
    );
}

use std::{
    collections::BTreeMap,
    fs::OpenOptions,
    io::Write,
    path::{Path, PathBuf},
    process::{Command, ExitCode},
};

use serde_json::json;

use super::PreviewArgs;

#[derive(Debug, Clone)]
struct Field {
    name: String,
    label: String,
    group: String,
    subgroup: String,
    description: String,
    tooltip: String,
    kind: String,
    default: String,
    min: String,
    max: String,
    unit: String,
    scale: String,
    visible_if: String,
    step: String,
    decimals: String,
    choices: Vec<(String, String)>,
}

pub(super) fn run(args: PreviewArgs) -> ExitCode {
    match generate(args) {
        Ok((qml, html, messages)) => {
            println!("Wrote {} and {}", qml.display(), html.display());
            if let Some(messages) = messages {
                println!("Wrote {}", messages.display());
            }
            println!(
                "The QML is a standalone package asset; use --qml-output package/ui.qml to include it in a later build."
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("settings preview failed: {error}");
            ExitCode::FAILURE
        }
    }
}

fn generate(args: PreviewArgs) -> Result<(PathBuf, PathBuf, Option<PathBuf>), String> {
    let outputs = [&args.qml_output, &args.html_output]
        .into_iter()
        .chain(args.messages_output.iter())
        .collect::<Vec<_>>();
    for (index, output) in outputs.iter().enumerate() {
        if outputs[..index].contains(output) {
            return Err("QML, HTML, and messages outputs must use different paths".to_owned());
        }
    }
    let manifest = args
        .manifest_path
        .canonicalize()
        .map_err(|error| format!("cannot resolve {}: {error}", args.manifest_path.display()))?;
    let mut command = Command::new("cargo");
    command.args(["run", "--quiet", "--manifest-path"]);
    command.arg(&manifest);
    if let Some(package) = args.package.as_deref() {
        command.args(["--package", package]);
    }
    command.args(["--", "--vescpkg-preview-metadata"]);
    let output = command
        .output()
        .map_err(|error| format!("could not start cargo run: {error}"))?;
    if !output.status.success() {
        return Err(format!(
            "{} failed: {}",
            manifest.display(),
            String::from_utf8_lossy(&output.stderr).trim()
        ));
    }
    let (fields, xml) = parse_metadata(&output.stdout)?;
    if fields.is_empty() {
        return Err("the opted-in config has no fields to preview".to_owned());
    }
    let qml = qml(&fields, &xml)?;
    if args.overwrite {
        write_overwrite(&args.qml_output, qml.as_bytes())?;
    } else {
        write_new(&args.qml_output, qml.as_bytes())?;
    }
    let html_result = if args.overwrite {
        write_overwrite(&args.html_output, html(&fields).as_bytes())
    } else {
        write_new(&args.html_output, html(&fields).as_bytes())
    };
    if let Err(error) = html_result {
        if !args.overwrite {
            let _ = std::fs::remove_file(&args.qml_output);
        }
        return Err(error);
    }
    if let Some(path) = args.messages_output.as_ref() {
        let mut command = Command::new("cargo");
        command
            .args(["run", "--quiet", "--manifest-path"])
            .arg(&manifest);
        if let Some(package) = args.package.as_deref() {
            command.args(["--package", package]);
        }
        command.args(["--", "--vescpkg-message-bundle"]);
        let output = command
            .output()
            .map_err(|error| format!("could not start cargo run: {error}"))?;
        if !output.status.success() {
            return Err(format!(
                "{} failed: {}",
                manifest.display(),
                String::from_utf8_lossy(&output.stderr).trim()
            ));
        }
        let bundle = std::str::from_utf8(&output.stdout)
            .map_err(|error| format!("message bundle is not UTF-8: {error}"))?;
        if bundle.trim().is_empty()
            || !(bundle.contains("export ") || bundle.contains("// Generated VESC message codecs"))
        {
            return Err(
                "package did not produce a non-empty JavaScript message codec bundle".to_owned(),
            );
        }
        if args.overwrite {
            write_overwrite(path, bundle.as_bytes())?;
        } else {
            write_new(path, bundle.as_bytes())?;
        }
    }
    Ok((args.qml_output, args.html_output, args.messages_output))
}

fn parse_metadata(output: &[u8]) -> Result<(Vec<Field>, String), String> {
    let text =
        std::str::from_utf8(output).map_err(|error| format!("metadata is not UTF-8: {error}"))?;
    let (rows, xml) = text.split_once("--xml--\n").ok_or_else(|| {
        "package did not print settings metadata; opt in with #[vesc(preview = true)]".to_owned()
    })?;
    let mut fields = Vec::<Field>::new();
    let mut field_indices = BTreeMap::new();
    for line in rows.lines() {
        let cells = line
            .split('\t')
            .map(unescape_tsv)
            .collect::<Result<Vec<_>, _>>()?;
        match cells.first().map(String::as_str) {
            Some("field") if cells.len() == 14 || cells.len() == 16 => {
                let field = Field {
                    name: cells[1].clone(),
                    label: cells[2].clone(),
                    group: cells[3].clone(),
                    subgroup: cells[4].clone(),
                    description: cells[5].clone(),
                    tooltip: cells[6].clone(),
                    kind: cells[7].clone(),
                    default: cells[8].clone(),
                    min: cells[9].clone(),
                    max: cells[10].clone(),
                    unit: cells[11].clone(),
                    scale: cells[12].clone(),
                    visible_if: cells[13].clone(),
                    step: cells.get(14).cloned().unwrap_or_default(),
                    decimals: cells.get(15).cloned().unwrap_or_default(),
                    choices: Vec::new(),
                };
                field_indices.insert(field.name.clone(), fields.len());
                fields.push(field);
            }
            Some("choice") if cells.len() == 4 => {
                let Some(index) = field_indices.get(&cells[1]).copied() else {
                    return Err(format!("choice refers to unknown field {:?}", cells[1]));
                };
                fields[index]
                    .choices
                    .push((cells[2].clone(), cells[3].clone()));
            }
            Some(_) => return Err("package printed malformed settings metadata".to_owned()),
            None => {}
        }
    }
    Ok((fields, xml.to_owned()))
}

fn unescape_tsv(value: &str) -> Result<String, String> {
    let mut output = String::with_capacity(value.len());
    let mut chars = value.chars();
    while let Some(ch) = chars.next() {
        if ch != '\\' {
            output.push(ch);
            continue;
        }
        match chars.next() {
            Some('\\') => output.push('\\'),
            Some('t') => output.push('\t'),
            Some('r') => output.push('\r'),
            Some('n') => output.push('\n'),
            _ => return Err("package printed an invalid escape in settings metadata".to_owned()),
        }
    }
    Ok(output)
}

fn qml(fields: &[Field], xml: &str) -> Result<String, String> {
    let groups = fields
        .iter()
        .map(|field| field.group.as_str())
        .collect::<std::collections::BTreeSet<_>>();
    let mut output = String::from(
        "import QtQuick 2.15\nimport QtQuick.Controls 2.15\nimport QtQuick.Layouts 1.15\nimport Vedder.vesc.vescinterface 1.0\nimport Vedder.vesc.commands 1.0\nimport Vedder.vesc.configparams 1.0\n\nItem {\n    id: root\n    property Commands vescCommands: VescIf.commands()\n    property ConfigParams pkgConfig: VescIf.customConfig(0)\n    property int revision: 0\n    signal saved()\n\n    Connections {\n        target: VescIf\n        function onCustomConfigLoadDone() { root.pkgConfig = VescIf.customConfig(0); root.revision++ }\n    }\n\n    function readValue(name, kind) {\n        if (!pkgConfig) return 0\n        if (kind === \"bool\") return pkgConfig.getParamBool(name)\n        if (kind === \"enum\") return pkgConfig.getParamEnum(name)\n        if (kind === \"float\") return pkgConfig.getParamDouble(name)\n        return pkgConfig.getParamInt(name)\n    }\n    function writeValue(name, kind, value) {\n        if (!pkgConfig) return\n        if (kind === \"bool\") pkgConfig.updateParamBool(name, value)\n        else if (kind === \"enum\") pkgConfig.updateParamEnum(name, value)\n        else if (kind === \"float\") pkgConfig.updateParamDouble(name, value)\n        else pkgConfig.updateParamInt(name, value)\n        revision++\n    }\n    function saveSettings() { if (pkgConfig) vescCommands.customConfigSet(0, pkgConfig); saved() }\n\n    ScrollView { anchors.fill: parent; clip: true\n        ColumnLayout { x: 16; width: parent.width - 32; spacing: 12\n            Label { text: \"Package settings\"; font.pixelSize: 22; font.bold: true }\n",
    );
    for group in groups {
        output.push_str(&format!(
            "            Label {{ text: {}; font.pixelSize: 18; font.bold: true }}\n",
            qstr(group)
        ));
        for field in fields.iter().filter(|field| field.group == group) {
            let ident = qstr(&field.name);
            let label = if field.label.is_empty() {
                &field.name
            } else {
                &field.label
            };
            let tip = if field.tooltip.is_empty() {
                &field.description
            } else {
                &field.tooltip
            };
            let visible = visibility(field, fields)?;
            output.push_str(&format!("            Frame {{ Layout.fillWidth: true; visible: root.revision >= 0 && ({visible}); padding: 12; background: Rectangle {{ color: \"#ffffff\"; radius: 8; border.color: \"#d5dde2\" }}\n                ColumnLayout {{ anchors.fill: parent; spacing: 6\n                    Label {{ text: {}; Layout.fillWidth: true }}\n", qstr(label)));
            if !tip.is_empty() && tip != label {
                output.push_str(&format!("                    Label {{ text: {}; wrapMode: Text.WordWrap; opacity: 0.7; Layout.fillWidth: true }}\n", qstr(tip)));
            }
            if !field.description.is_empty() {
                output.push_str(&format!("                    Label {{ text: {}; wrapMode: Text.WordWrap; opacity: 0.75; Layout.fillWidth: true }}\n", qstr(&field.description)));
            }
            match field.kind.as_str() {
                "bool" => output.push_str(&format!("                    Switch {{ checked: root.readValue({ident}, \"bool\"); onClicked: root.writeValue({ident}, \"bool\", checked) }}\n")),
                "enum" => {
                    let choices = field.choices.iter().map(|(value,label)| format!("{{value: {}, text: {}}}", value, qstr(label))).collect::<Vec<_>>().join(", ");
                    output.push_str(&format!("                    ComboBox {{ Layout.fillWidth: true; model: [{choices}]; textRole: \"text\"; valueRole: \"value\"; Component.onCompleted: currentIndex = indexOfValue(root.readValue({ident}, \"enum\")); onActivated: root.writeValue({ident}, \"enum\", currentValue) }}\n"));
                }
                _ => {
                    let suffix = if field.unit.is_empty() { String::new() } else { format!(" {}", field.unit) };
                    let min = if field.min.is_empty() { "-2147483648" } else { &field.min };
                    let max = if field.max.is_empty() { "2147483647" } else { &field.max };
                    if field.kind == "float" {
                        let decimals = if field.decimals.is_empty() { String::new() } else { format!("                            decimals: {}\n", field.decimals) };
                        output.push_str(&format!("                    TextField {{\n                        Layout.fillWidth: true\n                        text: String(root.readValue({ident}, \"float\"))\n                        validator: DoubleValidator {{\n                            bottom: {min}\n                            top: {max}\n{decimals}                        }}\n                        onEditingFinished: root.writeValue({ident}, \"float\", Number(text))\n                    }}\n"));
                    } else {
                        let step = field.step.parse::<u64>().ok().filter(|step| *step > 0).map(|step| format!(" stepSize: {step};")).unwrap_or_default();
                        output.push_str(&format!("                    SpinBox {{ Layout.fillWidth: true; from: {}; to: {};{} value: root.readValue({ident}, {}); editable: true; onValueModified: root.writeValue({ident}, {}, value) }}\n", min, max, step, qstr(&field.kind), qstr(&field.kind)));
                    }
                    if !suffix.is_empty() {
                        output.push_str(&format!("                    Label {{ text: {} }}\n", qstr(suffix.trim_start())));
                    }
                }
            }
            if !field.subgroup.is_empty() {
                output.push_str(&format!(
                    "                    Label {{ text: {}; opacity: 0.6 }}\n",
                    qstr(&field.subgroup)
                ));
            }
            output.push_str("                }\n            }\n");
        }
    }
    output.push_str("            Button { text: \"Save settings\"; onClicked: root.saveSettings() }\n        }\n    }\n}\n\n/* Uncompressed VESC schema for this generated panel:\n");
    output.push_str(&xml.replace("*/", "* /"));
    output.push_str("\n*/\n");
    Ok(output)
}

fn visibility(field: &Field, fields: &[Field]) -> Result<String, String> {
    let expression = field.visible_if.trim();
    if expression.is_empty() {
        return Ok("true".to_owned());
    }
    let (name, operation, literal) = if let Some((name, value)) = expression.split_once("==") {
        (name.trim(), "==", Some(value.trim()))
    } else if let Some((name, value)) = expression.split_once("!=") {
        (name.trim(), "!=", Some(value.trim()))
    } else {
        (expression, "", None)
    };
    if !valid_identifier(name) {
        return Err(format!(
            "unsupported visible_if expression {expression:?} on field {:?}; use a field name or `field == value` / `field != value`",
            field.name
        ));
    }
    let dependency = fields
        .iter()
        .find(|candidate| candidate.name == name)
        .ok_or_else(|| {
            format!(
                "visible_if on {:?} refers to unknown field {name:?}",
                field.name
            )
        })?;
    let read = format!("root.readValue({}, {})", qstr(name), qstr(&dependency.kind));
    let Some(literal) = literal else {
        if dependency.kind != "bool" {
            return Err(format!(
                "visible_if on {:?} must reference a boolean field or compare a value",
                field.name
            ));
        }
        return Ok(read);
    };
    let value = match dependency.kind.as_str() {
        "bool" if literal == "true" || literal == "false" => literal.to_owned(),
        "enum" | "unsigned" | "signed" | "float" => literal
            .parse::<f64>()
            .ok()
            .filter(|number| number.is_finite())
            .map(|number| number.to_string())
            .ok_or_else(|| {
                format!(
                    "visible_if on {:?} has an invalid numeric value",
                    field.name
                )
            })?,
        _ => {
            return Err(format!(
                "visible_if on {:?} cannot compare this field type",
                field.name
            ));
        }
    };
    Ok(format!("{read} {operation} {value}"))
}

fn valid_identifier(value: &str) -> bool {
    let mut chars = value.chars();
    chars
        .next()
        .is_some_and(|first| first == '_' || first.is_ascii_alphabetic())
        && chars.all(|ch| ch == '_' || ch.is_ascii_alphanumeric())
}

fn html(fields: &[Field]) -> String {
    let data = fields.iter().map(|field| json!({
        "name":field.name,"label":if field.label.is_empty(){&field.name}else{&field.label},
        "group":field.group,"subgroup":field.subgroup,"description":field.description,
        "tooltip":field.tooltip,"kind":field.kind,"default":field.default,
        "min":field.min,"max":field.max,"unit":field.unit,"scale":field.scale,
        "visible_if":field.visible_if,"step":field.step,"decimals":field.decimals,
        "choices":field.choices.iter().map(|(value,label)|json!({"value":value,"label":label})).collect::<Vec<_>>()
    })).collect::<Vec<_>>();
    let payload = serde_json::to_string(&data)
        .unwrap_or_else(|_| "[]".to_owned())
        .replace('<', "\\u003c");
    format!(
        r#"<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Settings preview</title><style>body{{font:16px/1.5 system-ui,sans-serif;background:#f1f4f5;color:#18272f;margin:0}}main{{max-width:760px;margin:2rem auto;padding:1rem}}h1{{font-size:1.7rem}}section{{background:white;border:1px solid #d5dde2;border-radius:10px;padding:1rem;margin:.8rem 0}}label{{display:block;font-weight:600}}input,select,button{{font:inherit;padding:.55rem;border:1px solid #aab7be;border-radius:6px;max-width:100%}}button{{cursor:pointer;background:white}}.field{{padding:.75rem 0;border-bottom:1px solid #e6ebed}}.help{{color:#52636d;margin:.25rem 0}}small{{color:#52636d}}pre{{overflow:auto;background:#f6f8f9;padding:1rem;border-radius:6px}}</style><main><h1>Settings preview</h1><p>Interactive desktop preview of the generated settings form. Use the QML panel in VESC Tool to edit package settings.</p><button id="reset" type="button">Reset defaults</button><div id="settings"></div><section><h2>Current values</h2><pre id="json"></pre></section></main><script>const fields={payload},root=document.querySelector('#settings');for(const group of [...new Set(fields.map(f=>f.group))]){{const section=document.createElement('section');const heading=document.createElement('h2');heading.textContent=group||'Settings';section.append(heading);for(const field of fields.filter(f=>f.group===group)){{const row=document.createElement('div');row.className='field';row.dataset.name=field.name;const label=document.createElement('label');label.textContent=field.label;const help=document.createElement('p');help.className='help';help.textContent=field.description||field.tooltip;row.append(label);if(field.kind==='bool'){{const input=document.createElement('input');input.type='checkbox';input.checked=field.default==='true';row.append(input)}}else if(field.kind==='enum'){{const select=document.createElement('select');for(const choice of field.choices){{const option=document.createElement('option');option.value=choice.value;option.textContent=choice.label;option.selected=choice.value===field.default;select.append(option)}}row.append(select)}}else{{const input=document.createElement('input');input.type='number';input.value=field.default;input.min=field.min;input.max=field.max;input.step=field.step|| (field.kind==='float'?'any':'1');row.append(input)}}if(field.unit){{const unit=document.createElement('small');unit.textContent=' '+field.unit;row.append(unit)}}if(help.textContent)row.append(help);section.append(row)}}root.append(section)}}function value(field){{const control=root.querySelector('[data-name="'+field.name+'"] input,[data-name="'+field.name+'"] select');if(!control)return null;return field.kind==='bool'?control.checked:field.kind==='enum'?control.value:control.value===''?null:Number(control.value)}}function update(){{const values=Object.fromEntries(fields.map(f=>[f.name,value(f)]));document.querySelector('#json').textContent=JSON.stringify(values,null,2);for(const field of fields){{if(!field.visible_if)continue;const m=field.visible_if.match(/^\s*([A-Za-z_]\w*)\s*(==|!=)?\s*(true|false|-?(?:\d+(?:\.\d*)?|\.\d+))?\s*$/);if(!m)continue;const actual=values[m[1]],expected=m[3]===undefined?true:(m[3]==='true'?true:m[3]==='false'?false:Number(m[3]));root.querySelector('[data-name="'+field.name+'"]')?.toggleAttribute('hidden',m[2]==='!='?actual===expected:actual!==expected)}}}}for(const control of root.querySelectorAll('input,select')){{control.addEventListener('input',update);control.addEventListener('change',update)}}document.querySelector('#reset').addEventListener('click',()=>{{for(const field of fields){{const control=root.querySelector('[data-name="'+field.name+'"] input,[data-name="'+field.name+'"] select');if(!control)continue;if(field.kind==='bool')control.checked=field.default==='true';else control.value=field.default}}update()}});update();</script></html>"#
    )
}

fn qstr(value: &str) -> String {
    serde_json::to_string(value).unwrap_or_else(|_| "\"\"".to_owned())
}

fn write_new(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        std::fs::create_dir_all(parent)
            .map_err(|error| format!("cannot create {}: {error}", parent.display()))?;
    }
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|error| {
            if error.kind() == std::io::ErrorKind::AlreadyExists {
                format!(
                    "{} already exists; choose another output path to preserve existing assets",
                    path.display()
                )
            } else {
                format!("cannot create {}: {error}", path.display())
            }
        })?;
    if let Err(error) = file.write_all(bytes) {
        drop(file);
        let _ = std::fs::remove_file(path);
        return Err(format!("cannot write {}: {error}", path.display()));
    }
    Ok(())
}

fn write_overwrite(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        std::fs::create_dir_all(parent)
            .map_err(|error| format!("cannot create {}: {error}", parent.display()))?;
    }
    std::fs::write(path, bytes).map_err(|error| format!("cannot write {}: {error}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::{html, parse_metadata, qml, write_new, write_overwrite};

    #[test]
    fn parses_wave_three_step_and_decimals_columns() {
        let output =
            b"field\tgain\tGain\tDrive\t\t\t\tfloat\t1.25\t0\t3\t\t1\t\t0.25\t2\n--xml--\n<cfg/>";
        let fields = parse_metadata(output).expect("metadata parses").0;
        assert_eq!(fields[0].step, "0.25");
        assert_eq!(fields[0].decimals, "2");
        let generated = qml(&fields, "<cfg/>").expect("QML generated");
        assert!(generated.contains("decimals: 2"));
    }

    #[test]
    fn emits_qml_spinbox_step_size_and_legacy_empty_metadata() {
        let output =
            b"field\tcount\tCount\tDrive\t\t\t\tunsigned\t2\t0\t20\t\t1\t\t3\t\n--xml--\n<cfg/>";
        let fields = parse_metadata(output).expect("metadata parses").0;
        assert_eq!(fields[0].step, "3");
        assert!(
            qml(&fields, "<cfg/>")
                .expect("QML generated")
                .contains("stepSize: 3")
        );
        let legacy =
            b"field\tcount\tCount\tDrive\t\t\t\tunsigned\t2\t0\t20\t\t1\t\n--xml--\n<cfg/>";
        let field = &parse_metadata(legacy).expect("legacy metadata parses").0[0];
        assert!(field.step.is_empty() && field.decimals.is_empty());
    }

    #[test]
    fn overwrite_writer_replaces_existing_output_while_new_writer_refuses() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("preview.qml");
        std::fs::write(&path, b"old").expect("seed output");
        assert!(write_new(&path, b"new").is_err());
        write_overwrite(&path, b"new").expect("overwrite output");
        assert_eq!(std::fs::read(path).expect("read output"), b"new");
    }

    #[test]
    fn metadata_escapes_round_trip_for_labels_and_descriptions() {
        let output = b"field\tname\tLine\\tbreak\tDrive\tModes\tFirst\\nsecond\\tline\ttip\\\\text\tenum\t1\t0\t2\tA\t1\t\nchoice\tname\t1\tEco\\tmode\n--xml--\n<cfg/>";
        let (fields, xml) = parse_metadata(output).expect("metadata parses");
        assert_eq!(fields[0].label, "Line\tbreak");
        assert_eq!(fields[0].description, "First\nsecond\tline");
        assert_eq!(fields[0].tooltip, "tip\\text");
        assert_eq!(fields[0].choices[0].1, "Eco\tmode");
        assert_eq!(xml, "<cfg/>");
    }

    #[test]
    fn outputs_bind_reads_and_writes_to_vesc_config_params() {
        let sample = b"field\tenabled\tEnabled\tDrive\t\t\t\tbool\ttrue\t\t\t\t1\t\nfield\tmode\tRide mode\tDrive\tModes\tChoose\\tmode\ttip\tenum\t0\t0\t1\t\t1\t\nchoice\tmode\t0\tEco\nchoice\tmode\t1\tTrail\nfield\tgain\tGain\tDrive\t\t\t\tfloat\t1.25\t-2\t2\tA\t100\tmode == 1\nfield\tcount\tCount\tDrive\t\t\t\tunsigned\t2\t0\t20\t\t1\tenabled\nfield\toffset\tOffset\tDrive\t\t\t\tsigned\t-1\t-20\t20\t\t1\t\n--xml--\n<cfg/>";
        let fields = parse_metadata(sample).expect("metadata parses").0;
        let generated = qml(&fields, "<cfg/>").expect("QML generated");
        assert!(generated.contains("getParamEnum(name)"));
        assert!(generated.contains("updateParamEnum(name, value)"));
        assert!(generated.contains("customConfigSet(0, pkgConfig)"));
        assert!(generated.contains("DoubleValidator"));
        assert!(generated.contains("Switch {"));
        assert!(generated.contains("SpinBox {"));
        assert!(generated.contains("root.readValue(\"mode\", \"enum\") == 1"));
        assert!(html(&fields).contains("Interactive desktop preview"));
        let generated_html = html(&fields);
        assert!(generated_html.contains("Reset defaults"));
        assert!(generated_html.contains("#json"));
        if let Ok(path) = std::env::var("VESC_PREVIEW_FIXTURE") {
            std::fs::write(path, generated).expect("write qml formatter fixture");
        }
    }
}

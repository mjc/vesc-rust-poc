use serde_json::{Map, Number, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use tree_sitter::{Node, Parser, Tree};

pub const FLOAT_OUT_BOY_QML: &str = include_str!("../../package/ui.qml");
pub const FLOAT_OUT_BOY_PKGDESC: &str = include_str!("../../package/pkgdesc.qml");

#[derive(Debug, Clone)]
pub struct QmlProperty {
    pub ty: String,
    pub readonly: bool,
    pub value_src: Option<String>,
    pub value_range: Option<Range<usize>>,
}

#[derive(Debug, Default)]
pub struct QmlObject {
    pub type_name: String,
    pub id: Option<String>,
    pub properties: BTreeMap<String, QmlProperty>,
    pub functions: BTreeMap<String, String>,
    pub signals: BTreeSet<String>,
    pub bindings: BTreeMap<String, String>,
}

pub struct ParsedQml<'a> {
    src: &'a str,
    tree: Tree,
    objects: Vec<QmlObject>,
}

impl<'a> ParsedQml<'a> {
    pub fn parse(src: &'a str, label: &str) -> Self {
        let mut parser = Parser::new();
        parser
            .set_language(&tree_sitter_qmljs::LANGUAGE.into())
            .expect("load tree-sitter-qmljs grammar");
        let tree = parser
            .parse(src, None)
            .unwrap_or_else(|| panic!("failed to parse QML source `{label}`"));
        assert!(
            !tree.root_node().has_error(),
            "QML syntax error while parsing `{label}`"
        );
        let mut objects = Vec::new();
        collect_objects(tree.root_node(), src, &mut objects);
        Self { src, tree, objects }
    }

    pub fn root_object(&self) -> &QmlObject {
        self.objects.first().expect("QML root object")
    }

    pub fn object_by_id(&self, id: &str) -> &QmlObject {
        self.objects
            .iter()
            .find(|obj| obj.id.as_deref() == Some(id))
            .unwrap_or_else(|| panic!("missing QML object with id `{id}`"))
    }

    pub fn objects_of_type(&self, type_name: &str) -> Vec<&QmlObject> {
        self.objects
            .iter()
            .filter(|obj| obj.type_name == type_name)
            .collect()
    }

    pub fn parse_js_property(&self, obj: &QmlObject, name: &str) -> Value {
        let prop = obj
            .properties
            .get(name)
            .unwrap_or_else(|| panic!("missing QML property `{name}`"));
        let range = prop
            .value_range
            .as_ref()
            .unwrap_or_else(|| panic!("QML property `{name}` has no initializer"));
        let node = self
            .tree
            .root_node()
            .descendant_for_byte_range(range.start, range.end)
            .unwrap_or_else(|| panic!("missing CST node for property `{name}`"));
        cst_to_json(node, self.src)
            .unwrap_or_else(|err| panic!("QML property `{name}` is not a static JS literal: {err}"))
    }

    pub fn referenced_member_names(&self, object_id: &str) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        collect_member_names(self.tree.root_node(), self.src, object_id, &mut out);
        out
    }

    pub fn function_call_arguments(&self, function_name: &str, callee: &str) -> Vec<Vec<String>> {
        let function = find_function(self.tree.root_node(), self.src, function_name)
            .unwrap_or_else(|| panic!("missing QML function `{function_name}`"));
        let mut calls = Vec::new();
        collect_call_arguments(function, self.src, callee, &mut calls);
        calls
    }
}

fn find_function<'tree>(node: Node<'tree>, src: &str, name: &str) -> Option<Node<'tree>> {
    if node.kind() == "function_declaration"
        && node
            .child_by_field_name("name")
            .is_some_and(|name_node| node_text(name_node, src) == name)
    {
        return Some(node);
    }
    (0..node.child_count()).find_map(|index| find_function(node.child(index)?, src, name))
}

fn collect_call_arguments(node: Node<'_>, src: &str, callee: &str, out: &mut Vec<Vec<String>>) {
    if node.kind() == "call_expression"
        && node
            .child_by_field_name("function")
            .is_some_and(|callee_node| node_text(callee_node, src) == callee)
    {
        if let Some(arguments) = node.child_by_field_name("arguments") {
            out.push(
                (0..arguments.named_child_count())
                    .filter_map(|index| arguments.named_child(index))
                    .map(|argument| node_text(argument, src).trim().to_owned())
                    .collect(),
            );
        }
    }
    for index in 0..node.child_count() {
        if let Some(child) = node.child(index) {
            collect_call_arguments(child, src, callee, out);
        }
    }
}

fn node_text<'a>(node: Node<'_>, src: &'a str) -> &'a str {
    node.utf8_text(src.as_bytes()).expect("valid UTF-8 QML")
}

fn collect_objects(node: Node<'_>, src: &str, out: &mut Vec<QmlObject>) {
    if node.kind() == "ui_object_definition" {
        let type_name = node
            .child_by_field_name("type_name")
            .map(|n| node_text(n, src).trim().to_owned())
            .unwrap_or_default();
        let mut obj = QmlObject {
            type_name,
            ..QmlObject::default()
        };
        if let Some(init) = node.child_by_field_name("initializer") {
            let mut cursor = init.walk();
            for child in init.named_children(&mut cursor) {
                match child.kind() {
                    "ui_property" => {
                        let readonly = {
                            let mut mod_cursor = child.walk();
                            child
                                .children(&mut mod_cursor)
                                .any(|c| node_text(c, src) == "readonly")
                        };
                        let ty = child
                            .child_by_field_name("type")
                            .map(|n| node_text(n, src).trim().to_owned())
                            .unwrap_or_default();
                        if let Some(name_node) = child.child_by_field_name("name") {
                            let name = node_text(name_node, src).trim().to_owned();
                            let value_node = child.child_by_field_name("value");
                            let value_src = value_node.map(|v| node_text(v, src).trim().to_owned());
                            let value_range = value_node.map(|v| v.byte_range());
                            obj.properties.insert(
                                name,
                                QmlProperty {
                                    ty,
                                    readonly,
                                    value_src,
                                    value_range,
                                },
                            );
                        }
                    }
                    "ui_signal" => {
                        if let Some(name_node) = child.child_by_field_name("name") {
                            obj.signals
                                .insert(node_text(name_node, src).trim().to_owned());
                        }
                    }
                    "function_declaration" => {
                        if let Some(name_node) = child.child_by_field_name("name") {
                            let name = node_text(name_node, src).trim().to_owned();
                            obj.functions
                                .insert(name, node_text(child, src).trim().to_owned());
                        }
                    }
                    "ui_binding" => {
                        if let (Some(name_node), Some(val_node)) = (
                            child.child_by_field_name("name"),
                            child.child_by_field_name("value"),
                        ) {
                            let key = node_text(name_node, src).trim().to_owned();
                            let val = node_text(val_node, src).trim().to_owned();
                            if key == "id" {
                                obj.id = Some(val.clone());
                            }
                            obj.bindings.insert(key, val);
                        }
                    }
                    _ => {}
                }
            }
        }
        out.push(obj);
    }

    let mut cursor = node.walk();
    for child in node.children(&mut cursor) {
        collect_objects(child, src, out);
    }
}

fn collect_member_names(node: Node<'_>, src: &str, object_id: &str, out: &mut BTreeSet<String>) {
    if node.kind() == "member_expression"
        && let (Some(obj), Some(prop)) = (
            node.child_by_field_name("object"),
            node.child_by_field_name("property"),
        )
        && obj.kind() == "identifier"
        && node_text(obj, src) == object_id
    {
        out.insert(node_text(prop, src).to_owned());
    }
    let mut cursor = node.walk();
    for child in node.children(&mut cursor) {
        collect_member_names(child, src, object_id, out);
    }
}

fn unwrap_js_expr(mut node: Node<'_>) -> Node<'_> {
    loop {
        match node.kind() {
            "expression_statement" | "parenthesized_expression" => {
                if let Some(inner) = node.named_child(0) {
                    node = inner;
                } else {
                    return node;
                }
            }
            _ => return node,
        }
    }
}

fn unquote_js_string(raw: &str) -> Result<String, String> {
    if raw.len() >= 2 && raw.starts_with('"') && raw.ends_with('"') {
        serde_json::from_str::<String>(raw).map_err(|e| format!("invalid string {raw}: {e}"))
    } else if raw.len() >= 2 && raw.starts_with('\'') && raw.ends_with('\'') {
        let inner = &raw[1..raw.len() - 1];
        let escaped = inner.replace('"', "\\\"").replace("\\'", "'");
        serde_json::from_str::<String>(&format!("\"{escaped}\""))
            .map_err(|e| format!("invalid single-quoted string {raw}: {e}"))
    } else {
        Err(format!("unsupported string literal: {raw}"))
    }
}

fn parse_js_number(raw: &str) -> Result<Number, String> {
    let clean = raw.replace('_', "");
    if let Some(hex) = clean
        .strip_prefix("0x")
        .or_else(|| clean.strip_prefix("0X"))
    {
        let value = u64::from_str_radix(hex, 16)
            .map_err(|e| format!("invalid hex literal `{raw}`: {e}"))?;
        return Ok(Number::from(value));
    }
    if let Ok(value) = clean.parse::<i64>() {
        return Ok(Number::from(value));
    }
    let float_val = clean
        .parse::<f64>()
        .map_err(|e| format!("invalid float literal `{raw}`: {e}"))?;
    Number::from_f64(float_val).ok_or_else(|| format!("non-finite number `{raw}`"))
}

fn cst_to_json(node: Node<'_>, src: &str) -> Result<Value, String> {
    let node = unwrap_js_expr(node);
    match node.kind() {
        "object" => {
            let mut map = Map::new();
            let mut cursor = node.walk();
            for child in node.named_children(&mut cursor) {
                if child.kind() != "pair" {
                    return Err(format!("unsupported object entry `{}`", child.kind()));
                }
                let key_node = child
                    .child_by_field_name("key")
                    .ok_or_else(|| "missing pair key".to_owned())?;
                let val_node = child
                    .child_by_field_name("value")
                    .ok_or_else(|| "missing pair value".to_owned())?;
                let key = match key_node.kind() {
                    "string" => unquote_js_string(node_text(key_node, src))?,
                    "property_identifier" | "identifier" => node_text(key_node, src).to_owned(),
                    other => return Err(format!("unsupported object key `{other}`")),
                };
                map.insert(key, cst_to_json(val_node, src)?);
            }
            Ok(Value::Object(map))
        }
        "array" => {
            let mut items = Vec::new();
            let mut cursor = node.walk();
            for child in node.named_children(&mut cursor) {
                items.push(cst_to_json(child, src)?);
            }
            Ok(Value::Array(items))
        }
        "string" => Ok(Value::String(unquote_js_string(node_text(node, src))?)),
        "number" => Ok(Value::Number(parse_js_number(node_text(node, src))?)),
        "unary_expression" => {
            let raw = node_text(node, src).trim();
            if let Some(rest) = raw.strip_prefix('-') {
                let num = parse_js_number(rest.trim())?;
                if let Some(i) = num.as_i64() {
                    return Ok(Value::Number(Number::from(-i)));
                }
                if let Some(f) = num.as_f64() {
                    return Number::from_f64(-f)
                        .map(Value::Number)
                        .ok_or_else(|| format!("non-finite negated number `{raw}`"));
                }
            }
            Err(format!("unsupported unary expression `{raw}`"))
        }
        "true" => Ok(Value::Bool(true)),
        "false" => Ok(Value::Bool(false)),
        "null" => Ok(Value::Null),
        other => Err(format!(
            "unsupported node `{other}` (`{}`)",
            node_text(node, src)
        )),
    }
}

#[test]
fn qml_parser_ignores_braces_in_comments_and_strings() {
    let fixture = r#"
        import QtQuick 2.15
        Item {
            property string pkgName: "Float } Out Boy"
            // } closing brace in line comment must not terminate Item
            /* } closing brace in block comment */
            function isCompatible(fwRxParams) {
                return fwRxParams.hwTypeStr().toLowerCase() === "vesc";
            }
        }
    "#;
    let parsed = ParsedQml::parse(fixture, "comment_brace_fixture");
    let root = parsed.root_object();
    assert_eq!(
        root.properties
            .get("pkgName")
            .and_then(|p| p.value_src.as_deref()),
        Some("\"Float } Out Boy\"")
    );
    assert!(root.functions.contains_key("isCompatible"));
}

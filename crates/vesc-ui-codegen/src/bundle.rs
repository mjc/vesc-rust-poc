use crate::{CodegenError, ValidatedUiPackage, docs, js, manifest, qml};
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

/// An asset with a digest of its UTF-8 bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GeneratedFile {
    /// Slash-separated path under the assets directory.
    pub relative_path: String,
    /// UTF-8 file contents.
    pub contents: String,
    /// Lowercase hexadecimal SHA-256.
    pub sha256: String,
}
impl GeneratedFile {
    fn new(path: &str, contents: &str) -> Self {
        Self {
            relative_path: path.into(),
            contents: contents.into(),
            sha256: manifest::sha256_hex(contents.as_bytes()),
        }
    }
}

/// All assets for one package.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GeneratedUiBundle {
    /// Main QML entry point.
    pub ui_qml: String,
    /// Packet encoders and decoders.
    pub protocol_js: String,
    /// Referenced components keyed by file name.
    pub components: BTreeMap<String, String>,
    /// Package overview and protocol tables.
    pub readme_md: String,
    /// Metadata and digests of all other assets.
    pub manifest_json: String,
}
impl GeneratedUiBundle {
    /// Render a checked package without touching the filesystem.
    ///
    /// # Errors
    /// Returns a serialization error if rendering fails.
    pub fn generate(validated: &ValidatedUiPackage) -> Result<Self, CodegenError> {
        let package = validated.package();
        let (ui_qml, components) = qml::render(package)?;
        let mut bundle = Self {
            ui_qml,
            components,
            protocol_js: js::render(&package.protocol)?,
            readme_md: docs::render(package),
            manifest_json: String::new(),
        };
        bundle.manifest_json = manifest::render(package, &bundle.assets())?;
        Ok(bundle)
    }

    fn assets(&self) -> Vec<GeneratedFile> {
        let mut files = vec![GeneratedFile::new("README.md", &self.readme_md)];
        files.extend(
            self.components
                .iter()
                .map(|(name, content)| GeneratedFile::new(&format!("components/{name}"), content)),
        );
        files.push(GeneratedFile::new("protocol.js", &self.protocol_js));
        files.push(GeneratedFile::new("ui.qml", &self.ui_qml));
        files
    }

    /// Enumerate all files, including the manifest, sorted by relative path.
    #[must_use]
    pub fn files(&self) -> Vec<GeneratedFile> {
        let mut files = self.assets();
        files.push(GeneratedFile::new("ui-manifest.json", &self.manifest_json));
        files.sort_by(|a, b| a.relative_path.cmp(&b.relative_path));
        files
    }
}

pub(crate) fn safe_path(root: &Path, relative: &str) -> Result<PathBuf, CodegenError> {
    let mut path = root.to_owned();
    if relative == "src/package_lib.bin" {
        return Err(CodegenError::UnsafePath(relative.into()));
    }
    for part in relative.split('/') {
        if part.is_empty() || part == "." || part == ".." || part.contains(['\\', ':', '\0']) {
            return Err(CodegenError::UnsafePath(relative.into()));
        }
        path.push(part);
        if path.is_symlink() {
            return Err(CodegenError::UnsafePath(path));
        }
    }
    Ok(path)
}

/// Write the bundle under `assets_dir`, preserving unrelated package inputs.
///
/// # Errors
/// Rejects unsafe paths and symlink descendants before writing any files.
/// Returns filesystem errors for directories or files that cannot be written.
pub fn stage_generated_bundle(
    bundle: &GeneratedUiBundle,
    assets_dir: &Path,
) -> Result<Vec<PathBuf>, CodegenError> {
    for name in bundle.components.keys() {
        if name.contains('/') || name.contains('\\') {
            return Err(CodegenError::UnsafePath(name.into()));
        }
    }
    let files = bundle.files();
    let paths = files
        .iter()
        .map(|file| safe_path(assets_dir, &file.relative_path))
        .collect::<Result<Vec<_>, _>>()?;
    for (path, file) in paths.iter().zip(files) {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::write(path, file.contents)?;
    }
    Ok(paths)
}

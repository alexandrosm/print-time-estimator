//! Reads printer.cfg, or the config in klippy.log or from Moonraker.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::load;

/// What comes before and after the config in klippy.log.
const LOGGED: &str = "===== Config file =====";
const LOGGED_END: &str = "\n=======================";

/// Klipper's last release, and the commits since then.
pub type Version = [u32; 4];

#[derive(Default)]
pub struct Settings {
    /// Every option by section.
    values: HashMap<String, HashMap<String, String>>,
    /// Included files that weren't found.
    pub missing: Vec<String>,
    /// Only klippy.log has this.
    pub version: Option<Version>,
}

/// Read a version such as 'v0.12.0-272-g13c75ea8'.
fn version(text: &str) -> Option<Version> {
    let text = text.trim_start_matches(['\'', '"', 'v']);
    let mut numbers = text.split(['.', '-', '\'', '\n']).map(|n| n.parse().ok());
    let release = [numbers.next()??, numbers.next()??, numbers.next()??];
    let commits = numbers.next().flatten().unwrap_or(0);
    Some([release[0], release[1], release[2], commits])
}

impl Settings {
    pub fn read(path: &Path) -> Result<Self, String> {
        let text = load(path)?;
        let mut s = Self::default();
        if text.trim_start().starts_with('{') {
            s.add_json(&text).ok_or_else(|| {
                format!(
                    "{}: no printer config in it; save printer/objects/query?configfile",
                    path.display()
                )
            })?;
        } else if let Some((before, config)) = text.rsplit_once(LOGGED) {
            // Klipper writes this at every start, so the last one counts.
            let git = before.rsplit_once("Git version: ");
            s.version = git.and_then(|(_, text)| version(text));
            let config = config.split(LOGGED_END).next().unwrap_or_default();
            s.add_cfg(path, config, &mut Vec::new())?;
        } else {
            s.add_cfg(path, &text, &mut Vec::new())?;
        }
        Ok(s)
    }

    /// Moonraker reports the config both as written and with every default filled in. Reading it as written
    /// shows which limits follow others.
    fn add_json(&mut self, text: &str) -> Option<()> {
        let json: serde_json::Value = serde_json::from_str(text).ok()?;
        for (section, options) in json
            .pointer("/result/status/configfile/config")?
            .as_object()?
        {
            let options = options.as_object()?.iter();
            let text =
                |v: &serde_json::Value| v.as_str().map_or_else(|| v.to_string(), str::to_string);
            self.values.insert(
                section.clone(),
                options.map(|(k, v)| (k.clone(), text(v))).collect(),
            );
        }
        Some(())
    }

    /// Klipper's own rules: later values win, includes apply where they stand, and SAVE_CONFIG values sit at
    /// the end behind `#*#`.
    fn add_cfg(&mut self, path: &Path, text: &str, open: &mut Vec<PathBuf>) -> Result<(), String> {
        let id = fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
        if open.contains(&id) {
            return Err(format!("{} includes itself", path.display()));
        }
        open.push(id);
        let (mut section, mut key) = (String::new(), String::new());
        // Indent of the last option; deeper lines continue its value.
        let mut option_indent = usize::MAX;
        for line in text.lines() {
            let line = line.strip_prefix("#*# ").unwrap_or(line);
            let line = line.split('#').next().unwrap_or_default();
            let line = match line
                .match_indices(';')
                .find(|(i, _)| line[..*i].trim_end().len() < *i || *i == 0)
            {
                Some((i, _)) => &line[..i],
                None => line,
            };
            let body = line.trim();
            let indent = line.len() - line.trim_start().len();
            if body.is_empty() {
                continue;
            }
            if indent > option_indent {
                let options = self.values.get_mut(&section);
                if let Some(value) = options.and_then(|o| o.get_mut(&key)) {
                    value.push('\n');
                    value.push_str(body);
                }
                continue;
            }
            option_indent = usize::MAX;
            if let Some(header) = body
                .strip_prefix('[')
                .and_then(|b| b.rfind(']').map(|i| &b[..i]))
            {
                match header.strip_prefix("include ") {
                    Some(spec) => self.include(path, spec.trim(), open)?,
                    None => section = header.to_string(),
                }
            } else if let Some(i) = body.find([':', '=']) {
                option_indent = indent;
                key = body[..i].trim_end().to_lowercase();
                let options = self.values.entry(section.clone()).or_default();
                options.insert(key.clone(), body[i + 1..].trim().to_string());
            }
            // Klipper lets a section exist without options, as [gcode_arcs] often does.
            if !section.is_empty() {
                self.values.entry(section.clone()).or_default();
            }
        }
        open.pop();
        Ok(())
    }

    fn include(&mut self, from: &Path, spec: &str, open: &mut Vec<PathBuf>) -> Result<(), String> {
        let folder = from.parent().unwrap_or(Path::new("")).to_string_lossy();
        let folder = if folder.is_empty() {
            String::new()
        } else {
            glob::Pattern::escape(&folder) + "/"
        };
        let files = glob::glob(&(folder + spec)).map_err(|e| format!("[include {spec}]: {e}"))?;
        let files: Vec<PathBuf> = files.flatten().collect();
        if files.is_empty() && !spec.contains(['*', '?', '[']) {
            self.missing.push(spec.to_string());
        }
        for file in files {
            self.add_cfg(&file, &load(&file)?, open)?;
        }
        Ok(())
    }

    pub fn has(&self, section: &str) -> bool {
        self.values.contains_key(section)
    }

    pub fn sections(&self) -> impl Iterator<Item = &String> {
        self.values.keys()
    }

    pub fn get(&self, section: &str, key: &str) -> Option<&str> {
        self.values.get(section)?.get(key).map(String::as_str)
    }

    pub fn flag(&self, section: &str, key: &str) -> bool {
        self.get(section, key)
            .is_some_and(|v| matches!(v.to_lowercase().as_str(), "true" | "yes" | "on" | "1"))
    }

    pub fn optional(&self, section: &str, key: &str) -> Result<Option<f64>, String> {
        let read = |v: &str| {
            v.parse()
                .map_err(|_| format!("[{section}] {key}: '{v}' isn't a number"))
        };
        self.get(section, key).map(read).transpose()
    }

    pub fn number(&self, section: &str, key: &str, default: f64) -> Result<f64, String> {
        Ok(self.optional(section, key)?.unwrap_or(default))
    }

    pub fn required(&self, section: &str, key: &str) -> Result<f64, String> {
        self.optional(section, key)?
            .ok_or_else(|| format!("no {key} in [{section}]"))
    }
}

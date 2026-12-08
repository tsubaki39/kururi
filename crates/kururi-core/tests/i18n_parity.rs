use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("workspace root")
        .to_path_buf()
}

fn flatten_toml(val: &toml::Value, prefix: &str, out: &mut BTreeMap<String, String>) {
    match val {
        toml::Value::Table(map) => {
            for (k, v) in map {
                let next = if prefix.is_empty() {
                    k.clone()
                } else {
                    format!("{prefix}.{k}")
                };
                flatten_toml(v, &next, out);
            }
        }
        toml::Value::String(s) => {
            out.insert(prefix.to_owned(), s.clone());
        }
        other => panic!("unexpected non-string value at key '{prefix}': {other:?}"),
    }
}

fn extract_placeholders(s: &str) -> BTreeSet<String> {
    let mut set = BTreeSet::new();
    for (i, _) in s.char_indices() {
        if let Some(rest) = s[i..].strip_prefix("%{")
            && let Some(rel_end) = rest.find('}')
        {
            set.insert(rest[..rel_end].to_owned());
        }
    }
    set
}

fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).expect("read src dir") {
        let path = entry.expect("dir entry").path();
        if path.is_dir() {
            collect_rs_files(&path, out);
        } else if path.extension().and_then(|s| s.to_str()) == Some("rs") {
            out.push(path);
        }
    }
}

/// Extracts every string literal first argument from `t!("...")`, `rust_i18n::t!("...")`, or `tr!("...")`.
fn extract_used_keys(src_dir: &Path) -> BTreeSet<String> {
    let mut files = Vec::new();
    collect_rs_files(src_dir, &mut files);

    let mut keys = BTreeSet::new();
    for file in files {
        let text = fs::read_to_string(&file).expect("read rs file");
        let bytes = text.as_bytes();
        for (i, _) in text.char_indices() {
            let slice = &text[i..];
            let matched_len = if slice.starts_with("rust_i18n::t!(") {
                Some("rust_i18n::t!(".len())
            } else if slice.starts_with("tr!(")
                && (i == 0 || (!bytes[i - 1].is_ascii_alphanumeric() && bytes[i - 1] != b'_'))
            {
                Some("tr!(".len())
            } else if slice.starts_with("t!(")
                && (i == 0
                    || (!bytes[i - 1].is_ascii_alphanumeric()
                        && bytes[i - 1] != b'_'
                        && bytes[i - 1] != b':'))
            {
                Some("t!(".len())
            } else {
                None
            };

            if let Some(mlen) = matched_len {
                let rest = text[i + mlen..].trim_start();
                if let Some(after_quote) = rest.strip_prefix('"')
                    && let Some(end_quote) = after_quote.find('"')
                {
                    let key = &after_quote[..end_quote];
                    if !key.is_empty()
                        && key
                            .chars()
                            .all(|c| c.is_ascii_alphanumeric() || c == '.' || c == '_')
                    {
                        keys.insert(key.to_owned());
                    }
                }
            }
        }
    }
    keys
}

#[test]
fn all_locale_toml_files_have_exact_key_placeholder_and_source_parity() {
    let root = workspace_root();
    let domains = [
        ("core", "crates/kururi-core/src"),
        ("cli", "crates/kururi-cli/src"),
        ("gui", "crates/kururi-gui/src"),
    ];
    let locales = ["zh-CN", "ja-JP", "en-US"];

    for (domain, src_rel) in domains {
        let mut tables: BTreeMap<&str, BTreeMap<String, String>> = BTreeMap::new();
        for loc in locales {
            let path = root.join("locales").join(domain).join(format!("{loc}.toml"));
            let raw = fs::read_to_string(&path)
                .unwrap_or_else(|e| panic!("failed to read {}: {e}", path.display()));
            let parsed: toml::Value = toml::from_str(&raw)
                .unwrap_or_else(|e| panic!("invalid TOML in {}: {e}", path.display()));
            let mut flat = BTreeMap::new();
            flatten_toml(&parsed, "", &mut flat);
            assert!(!flat.is_empty(), "empty locale table in {}", path.display());
            tables.insert(loc, flat);
        }

        let en = &tables["en-US"];
        let en_keys: BTreeSet<&String> = en.keys().collect();

        for loc in ["zh-CN", "ja-JP"] {
            let cur = &tables[loc];
            let cur_keys: BTreeSet<&String> = cur.keys().collect();
            assert_eq!(
                en_keys, cur_keys,
                "key mismatch between en-US and {loc} in locales/{domain}"
            );

            for (k, en_val) in en {
                let loc_val = &cur[k];
                assert!(
                    !loc_val.trim().is_empty(),
                    "empty translation for '{k}' in locales/{domain}/{loc}.toml"
                );
                assert_ne!(
                    loc_val, en_val,
                    "untranslated value (identical to en-US) for '{k}' in locales/{domain}/{loc}.toml"
                );
                assert_eq!(
                    extract_placeholders(en_val),
                    extract_placeholders(loc_val),
                    "placeholder mismatch for '{k}' between en-US and {loc} in locales/{domain}"
                );
            }
        }

        // Verify every key referenced in Rust source exists in TOML and no orphan keys linger
        let used = extract_used_keys(&root.join(src_rel));
        let defined: BTreeSet<String> = en.keys().cloned().collect();

        let missing: Vec<&String> = used.difference(&defined).collect();
        assert!(
            missing.is_empty(),
            "source in {src_rel} references undefined i18n keys: {missing:?}"
        );

        let unused: Vec<&String> = defined.difference(&used).collect();
        assert!(
            unused.is_empty(),
            "unused orphan keys in locales/{domain}/*.toml: {unused:?}"
        );
    }
}

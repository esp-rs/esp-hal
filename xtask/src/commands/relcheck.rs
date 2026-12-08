use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    str::from_utf8,
};

use anyhow::{Context, Result, bail, ensure};
use clap::{Subcommand, ValueEnum as _};
use semver::{Comparator, Op, Version, VersionReq};
use strum::IntoEnumIterator;
use toml_edit::{DocumentMut, Table};

use crate::{
    Package,
    cargo::CargoToml,
    commands::release::plan::Plan,
    metadata::Chip,
    windows_safe_path,
};

#[derive(Debug, Subcommand)]
pub enum RelCheckCmds {
    /// Initialize the local registry
    Init,
    /// Deinitialize the local registry
    Deinit,
    /// Package the release plan's crates into the local registry at their planned versions.
    Update,
    /// Rewrite `esp-*` path dependencies in examples and tests to registry versions, and point
    /// compile-tests at the registry.
    ReplacePathDeps,
    /// Validate workspace esp-rom-sys dependency version policy.
    CheckRomSysPolicy,
}

pub fn run_rel_check(args: RelCheckCmds) -> Result<()> {
    ensure_cargo_local_registry()?;

    match args {
        RelCheckCmds::Init => init_rel_check()?,
        RelCheckCmds::Deinit => deinit_rel_check()?,
        RelCheckCmds::Update => update(&load_plan()?)?,
        RelCheckCmds::ReplacePathDeps => scrap_path_deps(&load_plan()?)?,
        RelCheckCmds::CheckRomSysPolicy => check_rom_sys_policy(Path::new("."))?,
    }

    Ok(())
}

fn load_plan() -> Result<Plan> {
    Plan::from_path(Path::new("release_plan.jsonc"))
}

/// In a GitHub `pull_request` run, write the release plan embedded in the PR
/// body to release_plan.jsonc. A no-op elsewhere: local runs use the file
/// `execute-plan` already wrote.
fn download_release_plan() -> Result<()> {
    let Some(pr) = std::env::var("GITHUB_REF")
        .ok()
        .and_then(|r| pr_number_from_ref(&r))
    else {
        return Ok(());
    };

    let repo = std::env::var("GITHUB_REPOSITORY").unwrap_or_else(|_| crate::UPSTREAM_REPO.into());
    let output = Command::new("gh")
        .args(["pr", "view", &pr.to_string()])
        .args(["--repo", &repo, "--json", "body", "-q", ".body"])
        .output()
        .context("Failed to run `gh pr view`")?;
    ensure!(
        output.status.success(),
        "`gh pr view {pr}` failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let body = String::from_utf8_lossy(&output.stdout);
    let plan = extract_jsonc_block(&body)
        .with_context(|| format!("PR #{pr} body has no jsonc release-plan block"))?;
    std::fs::write("release_plan.jsonc", plan).context("Failed to write release_plan.jsonc")
}

/// The PR number from a `refs/pull/<n>/merge` ref, if `git_ref` is one.
fn pr_number_from_ref(git_ref: &str) -> Option<u64> {
    git_ref
        .strip_prefix("refs/pull/")?
        .split('/')
        .next()?
        .parse()
        .ok()
}

/// The contents of the first ```jsonc fenced block in `text`.
fn extract_jsonc_block(text: &str) -> Option<String> {
    let mut lines = text.lines().map(|l| l.trim_end_matches('\r'));
    lines
        .by_ref()
        .find(|l| l.trim_start().starts_with("```jsonc"))?;
    let block: Vec<&str> = lines.take_while(|l| l.trim() != "```").collect();
    (!block.is_empty()).then(|| block.join("\n"))
}

/// The version an `esp-*` path dependency is rewritten to: the plan's version
/// when the crate is being released, otherwise the newest already in the
/// registry. A frozen crate must never resolve to a working-tree version.
fn choose_replacement_version(
    krate: &Package,
    plan: &Plan,
    registry_versions: &[Version],
) -> Result<Version> {
    if let Some(entry) = plan.packages.iter().find(|entry| &entry.package == krate) {
        return Ok(entry.new_version.clone());
    }

    registry_versions.iter().max().cloned().ok_or_else(|| {
        anyhow::anyhow!("{krate} is not in the plan and has no version in the local registry")
    })
}

/// Ambient `CARGO*` variables stripped, so a nested cargo does not leak its
/// resolver configuration into the invoked one.
fn cargo_env() -> Vec<(String, String)> {
    std::env::vars()
        .filter(|(k, _)| !k.starts_with("CARGO"))
        .collect()
}

/// Run cargo with a clean environment, capturing stderr so a failure (a resolver
/// error included) is surfaced verbatim instead of being retried or swallowed.
fn run_cargo(cmd: &mut Command, what: &str) -> Result<()> {
    let output = cmd
        .env_clear()
        .envs(cargo_env())
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .output()
        .with_context(|| format!("Failed to spawn cargo while {what}"))?;

    ensure!(
        output.status.success(),
        "cargo failed while {what}:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
    Ok(())
}

fn toolchain() -> String {
    "esp".to_string()
}

fn toolchain_folder(toolchain: &str) -> Result<PathBuf> {
    let toolchains = std::process::Command::new("rustup")
        .arg("toolchain")
        .arg("list")
        .arg("-v")
        .output()?;

    if !toolchains.status.success() {
        return Err(anyhow::anyhow!(
            "Unable to run rustup to learn about toolchains."
        ));
    }

    let toolchains = from_utf8(&toolchains.stdout)?.lines();
    let mut parsed: Vec<(String, String)> = Vec::new();
    let re = regex::Regex::new(r#"^(\S+)(?:\s+\([^)]*\))?\s+(\S.*)$"#)?;
    for line in toolchains {
        if let Some(parts) = re.captures(line) {
            let (name, folder) = if parts.len() == 3 {
                (parts[1].to_string(), parts[2].to_string())
            } else {
                (parts[1].to_string(), parts[3].to_string())
            };

            let name = if name.starts_with("stable") {
                "stable".to_string()
            } else if name.starts_with("nightly") {
                if regex::Regex::new(r#"nightly-\d\d\d\d-\d\d-\d\d.*"#)
                    .unwrap()
                    .is_match(&name)
                {
                    name[..18].to_string()
                } else {
                    "nightly".to_string()
                }
            } else if regex::Regex::new(r#"\d+\.\d+-.*"#).unwrap().is_match(&name) {
                let separator_idx = name.chars().position(|c| c == '-').unwrap();
                name[..(separator_idx)].to_string()
            } else {
                name
            };

            parsed.push((name, folder));
        };
    }

    match parsed.iter().find(|(name, _)| name == toolchain) {
        Some((_, folder)) => Ok(PathBuf::from(folder)),
        None => Err(anyhow::anyhow!(
            "Toolchain {toolchain} not found. Found {:?}",
            parsed
        )),
    }
}

fn deinit_rel_check() -> Result<()> {
    let _ = std::fs::remove_dir_all("compile-tests/.cargo");

    if std::fs::exists("target/local-registry")? {
        std::fs::remove_dir_all("target/local-registry")?;
    }
    revert_scrap_path_deps()?;

    Ok(())
}

/// The shared local registry path, canonicalized and Windows-safe as
/// cargo-local-registry wants it. `target/local-registry` must already exist.
fn local_registry_path() -> Result<PathBuf> {
    Ok(windows_safe_path(
        &PathBuf::from("target/local-registry").canonicalize()?,
    ))
}

/// Path to a toolchain's build-std `Cargo.lock`.
fn build_std_lock(toolchain: &str) -> Result<PathBuf> {
    Ok(toolchain_folder(toolchain)?.join("lib/rustlib/src/rust/library/Cargo.lock"))
}

/// `cargo local-registry --no-delete --sync <lock> <registry>` with a clean
/// environment (ambient `CARGO*` stripped so a parent cargo does not leak its
/// resolver config). `cwd` is set when `lock` is relative to a subproject.
fn sync_local_registry(lock: &Path, registry: &Path, cwd: Option<&Path>) -> Result<()> {
    let mut cmd = Command::new("cargo");
    cmd.arg("local-registry")
        .arg("--no-delete")
        .arg("--sync")
        .arg(lock)
        .arg(registry);
    if let Some(cwd) = cwd {
        cmd.current_dir(cwd);
    }
    log::info!("Syncing {} into the local registry", lock.display());
    run_cargo(
        &mut cmd,
        &format!("syncing {} into the local registry", lock.display()),
    )
}

/// A workspace crate in a project's `[dependencies]` that crates.io publishes a
/// matching version of.
struct PublishedDep {
    /// The dependency key, which feature references use.
    name: String,
    /// The crate name, which the index and lockfile use.
    krate: String,
    req: VersionReq,
    index: String,
}

/// The workspace crates in `doc`'s `[dependencies]` with a published version
/// matching their requirement. A crate without one (e.g. one this release
/// introduces) is left out.
fn published_workspace_deps(doc: &DocumentMut) -> Result<Vec<PublishedDep>> {
    let mut published = Vec::new();
    let Some(deps) = doc.get("dependencies").and_then(|d| d.as_table()) else {
        return Ok(published);
    };

    for (name, item) in deps.iter() {
        let krate = item.get("package").and_then(|p| p.as_str()).unwrap_or(name);
        if Package::from_str(krate, true).is_err() {
            continue;
        }
        let Some(req) = crate::firmware::dependency_requirement(doc, name) else {
            continue;
        };
        let req = VersionReq::parse(&req)
            .with_context(|| format!("invalid version requirement `{req}` for {name}"))?;
        let index = crate::firmware::fetch_sparse_index(krate);
        let matched = match &index {
            Some(index) => crate::firmware::max_version_matching(index, &req)?.is_some(),
            None => false,
        };
        let (true, Some(index)) = (matched, index) else {
            log::info!("`{name}` has no published version to seed from; skipping it");
            continue;
        };
        published.push(PublishedDep {
            name: name.to_string(),
            krate: krate.to_string(),
            req,
            index,
        });
    }

    Ok(published)
}

/// The features each of `deps` declares at the version `lock` resolved it to,
/// keyed by dependency name.
fn locked_features(deps: &[PublishedDep], lock: &str) -> Result<HashMap<String, BTreeSet<String>>> {
    let lock = lock.parse::<DocumentMut>()?;
    let packages = lock
        .get("package")
        .and_then(|p| p.as_array_of_tables())
        .context("lockfile has no [[package]] entries")?;

    let mut features = HashMap::new();
    for dep in deps {
        let version = packages
            .iter()
            .filter(|p| p.get("name").and_then(|n| n.as_str()) == Some(dep.krate.as_str()))
            .filter_map(|p| p.get("version")?.as_str()?.parse::<Version>().ok())
            .filter(|v| dep.req.matches(v))
            .max()
            .with_context(|| format!("`{}` is not in the seed lockfile", dep.krate))?;
        features.insert(
            dep.name.clone(),
            crate::firmware::features_for_version(&dep.index, &version)?,
        );
    }

    Ok(features)
}

/// A manifest whose lockfile holds every crate `doc` needs with the given
/// features enabled, at the published versions.
///
/// A dependent's lockfile only holds a dependency's optional deps that one of
/// its own features enables, so the per-chip deps (PACs, blobs) of a frozen
/// line would be missing from the registry. `enable` maps each workspace crate
/// to the features to turn on; one missing from it is dropped, since it has no
/// published match and `update` syncs its dependencies.
fn seed_manifest(doc: &DocumentMut, enable: &HashMap<String, BTreeSet<String>>) -> DocumentMut {
    let mut seed = doc.clone();
    let mut enabled = toml_edit::Array::new();

    if let Some(deps) = seed.get_mut("dependencies").and_then(|d| d.as_table_mut()) {
        let names = deps
            .iter()
            .map(|(name, item)| {
                let real = item.get("package").and_then(|p| p.as_str()).unwrap_or(name);
                (name.to_string(), Package::from_str(real, true).is_ok())
            })
            .collect::<Vec<_>>();

        for (name, is_workspace_crate) in names {
            if !is_workspace_crate {
                continue;
            }
            let Some(features) = enable.get(&name) else {
                deps.remove(&name);
                continue;
            };
            for feature in features {
                enabled.push(format!("{name}/{feature}"));
            }
        }
    }

    let mut features = Table::new();
    features.insert("default", toml_edit::value(enabled));
    seed["features"] = toml_edit::Item::Table(features);
    // `target/` is inside the xtask workspace; the seed must be its own root.
    seed["workspace"] = toml_edit::Item::Table(Table::new());

    seed
}

fn read_manifest(project: &Path) -> Result<DocumentMut> {
    let manifest_path = project.join("Cargo.toml");
    std::fs::read_to_string(&manifest_path)
        .with_context(|| format!("Failed to read {}", manifest_path.display()))?
        .parse::<DocumentMut>()
        .with_context(|| format!("Failed to parse {}", manifest_path.display()))
}

/// `doc` with `[dependencies]` reduced to `dep`.
fn single_dep_manifest(doc: &DocumentMut, dep: &str) -> DocumentMut {
    let mut single = doc.clone();
    if let Some(deps) = single
        .get_mut("dependencies")
        .and_then(|d| d.as_table_mut())
    {
        deps.retain(|name, _| name == dep);
    }
    single
}

/// Sync every dependency of `init-local-registry` into the local registry, each
/// on its own: the newest releases need not resolve together (`esp-radio 0.18`
/// holds `esp-hal` at `~1.1`, `esp-storage 0.10` needs `~1.2` per chip).
///
/// Each is pinned to its newest release, which `*` would miss when that is a
/// pre-release (`esp-radio 1.0.0-beta.1`). `replace-path-deps` points crates
/// outside the plan at the newest version in the registry.
fn seed_latest_releases(project: &Path, registry: &Path) -> Result<()> {
    log::info!("Processing {}", project.display());

    let doc = read_manifest(project)?;
    let deps = doc
        .get("dependencies")
        .and_then(|d| d.as_table())
        .map(|t| t.iter().map(|(name, _)| name.to_string()).collect())
        .unwrap_or_else(Vec::new);
    for dep in deps {
        let mut single = single_dep_manifest(&doc, &dep);
        if let Some(newest) = crate::firmware::fetch_sparse_index(&dep)
            .map(|index| crate::firmware::newest_published(&index))
            .transpose()?
            .flatten()
        {
            single["dependencies"][&dep] = toml_edit::value(format!("={newest}"));
        }
        // Examples and tests use more of a crate outside the plan than its chip
        // features, and each feature can pull in optional dependencies.
        seed(
            &format!("latest-{dep}"),
            &single,
            registry,
            &toolchain(),
            SeedFeatures::All,
        )?;
    }
    Ok(())
}

/// Sync everything the compile-test `project` needs on any chip into the local
/// registry, returning the Xtensa toolchain it pins, if any.
///
/// A pinned project resolves once more with that toolchain: cargo picks
/// dependency versions that the compiler supports, which can be older ones.
fn seed_from_project(project: &Path, registry: &Path) -> Result<Option<String>> {
    log::info!("Processing {}", project.display());

    let name = project
        .file_name()
        .with_context(|| format!("{} has no directory name", project.display()))?
        .to_string_lossy();
    let doc = read_manifest(project)?;
    seed(&name, &doc, registry, &toolchain(), SeedFeatures::Chips)?;

    let pinned = crate::firmware::pinned_xtensa_toolchain(&doc);
    if let Some(pinned) = &pinned {
        seed(
            &format!("{name}-{pinned}"),
            &doc,
            registry,
            pinned,
            SeedFeatures::Chips,
        )?;
    }
    Ok(pinned)
}

/// Which features of its workspace crates a seed enables.
#[derive(Clone, Copy)]
enum SeedFeatures {
    /// The chip features xtask forwards to a compile-test; the manifest names
    /// the rest.
    Chips,
    /// Everything the locked version declares.
    All,
}

/// Sync everything `doc` needs with `features` into the local registry, via a
/// [`seed_manifest`] copy under `target/rel-check-seed/<name>` so the project
/// itself is left untouched.
///
/// The seed resolves twice: features are taken from the versions the first,
/// featureless pass locks. The newest published version of each crate can
/// declare chips that a sibling's pin rules out (`esp-radio 0.18` holds
/// `esp-hal` at `~1.1`), which would make enabling them unresolvable.
fn seed(
    name: &str,
    doc: &DocumentMut,
    registry: &Path,
    toolchain: &str,
    features: SeedFeatures,
) -> Result<()> {
    let deps = published_workspace_deps(doc)?;
    let seed_dir = PathBuf::from("target/rel-check-seed").join(name);
    if std::fs::exists(&seed_dir)? {
        std::fs::remove_dir_all(&seed_dir)?;
    }
    std::fs::create_dir_all(seed_dir.join("src"))?;
    std::fs::write(seed_dir.join("src/main.rs"), "fn main() {}\n")?;

    let featureless = deps
        .iter()
        .map(|dep| (dep.name.clone(), BTreeSet::new()))
        .collect();
    std::fs::write(
        seed_dir.join("Cargo.toml"),
        seed_manifest(doc, &featureless).to_string(),
    )?;
    let mut cmd = Command::new("cargo");
    cmd.arg(format!("+{toolchain}"))
        .arg("generate-lockfile")
        .current_dir(&seed_dir);
    run_cargo(&mut cmd, &format!("resolving the seed `{name}`"))?;

    let mut enable = locked_features(
        &deps,
        &std::fs::read_to_string(seed_dir.join("Cargo.lock"))?,
    )?;
    if let SeedFeatures::Chips = features {
        let chips = Chip::iter().map(|c| c.to_string()).collect::<BTreeSet<_>>();
        for declared in enable.values_mut() {
            declared.retain(|feature| chips.contains(feature));
        }
    }
    std::fs::write(
        seed_dir.join("Cargo.toml"),
        seed_manifest(doc, &enable).to_string(),
    )?;
    // `--workspace` keeps the versions locked above and only adds the optional
    // dependencies the features pull in.
    let mut cmd = Command::new("cargo");
    cmd.arg(format!("+{toolchain}"))
        .arg("update")
        .arg("--workspace")
        .current_dir(&seed_dir);
    run_cargo(&mut cmd, &format!("resolving the featured seed `{name}`"))?;

    sync_local_registry(Path::new("Cargo.lock"), registry, Some(&seed_dir))
}

fn init_rel_check() -> Result<()> {
    download_release_plan()?;

    // cleanup
    if std::fs::exists("target/local-registry")? {
        std::fs::remove_dir_all("target/local-registry")?;
    }
    std::fs::create_dir("target/local-registry")?;
    let registry = local_registry_path()?;

    // prepare latest released versions
    seed_latest_releases(Path::new("init-local-registry"), &registry)?;

    // prepare versions from compile-tests - might not be latest released
    let mut toolchains = BTreeSet::from([toolchain(), "nightly".into(), "stable".into()]);
    for dir in std::fs::read_dir("compile-tests")? {
        let dir = dir?;
        if dir.file_type()?.is_dir() {
            toolchains.extend(seed_from_project(&dir.path(), &registry)?);
        }
    }

    // Sync the build-std lock for every toolchain we build with: `esp` for the
    // registry build itself, `nightly`/`stable` so examples run later via the
    // normal xtask resolve against this same registry, and the compile-tests'
    // pinned Xtensa toolchains.
    for toolchain in &toolchains {
        sync_local_registry(&build_std_lock(toolchain)?, &registry, None)?;
    }

    // and lastly the xtask itself
    sync_local_registry(Path::new("Cargo.lock"), &registry, None)?;

    fill_rust_versions()
}

fn update(plan: &Plan) -> Result<()> {
    if !std::fs::exists("target/local-registry")? {
        bail!("Cannot update - run `init` first.");
    }

    let workspace = Path::new(".");

    // Only the plan's crates are packaged from the working tree; everything else
    // is already in the registry from crates.io, so packaging it here would risk
    // publishing unreleased content under a released version number.
    let plan_versions = plan
        .packages
        .iter()
        .map(|entry| (entry.package, entry.new_version.clone()))
        .collect::<HashMap<_, _>>();

    let mut packages_to_release = plan_versions.keys().copied().collect::<Vec<_>>();
    packages_to_release.sort();
    packages_to_release.dedup();

    let mut package_tomls = packages_to_release
        .iter()
        .map(|pkg| CargoToml::new(workspace, *pkg).map(|cargo_toml| (*pkg, cargo_toml)))
        .collect::<Result<HashMap<_, _>>>()?;

    // Restrict the dependency graph to plan crates so each is packaged after
    // the plan crates it depends on: their `.crate` files must already be in
    // the registry to resolve. Dependencies outside the plan come from
    // crates.io and are already present.
    let mut dep_graph = HashMap::new();
    for (package, toml) in package_tomls.iter_mut() {
        let deps = toml
            .repo_dependencies()
            .into_iter()
            .filter(|dep| plan_versions.contains_key(dep))
            .collect();
        dep_graph.insert(*package, deps);
    }

    // Topological sort the packages into a release order. Note that this is not a stable order,
    // because the source data is a HashMap which does not have a stable insertion order. This is
    // okay, as long as the relationships of the dependencies are kept.
    let sorted = topological_sort(&dep_graph);
    log::info!("Sorted packages: {:?}", sorted);

    let original_config = std::fs::read_to_string(".cargo/config.toml")?;

    for package in sorted.iter() {
        log::info!("Package = {}", package);

        let planned_version = plan_versions
            .get(package)
            .expect("topological sort only contains plan crates");

        let toml_ref = package.toml();
        let Some(ref toml) = *toml_ref else {
            bail!("Cannot package {package}: no Cargo.toml found");
        };
        let package_path = toml.package_path();
        let version_str = toml.version().to_string();
        let version = toml.package_version();

        // The release branch working tree carries the bumped versions, so
        // packaging the tree must yield exactly the planned version. A mismatch
        // means the tree and the plan disagree; refuse rather than publish a
        // wrong version into the registry.
        ensure!(
            &version == planned_version,
            "Working-tree version of {package} is {version}, but the plan releases \
             {planned_version}. The release branch must carry the planned versions."
        );

        if std::fs::exists(format!(
            "target/local-registry/{package}-{version_str}.crate"
        ))? {
            log::warn!("Already exists as version {version_str}");
            continue;
        }

        core::mem::drop(toml_ref);
        package.remove_toml_from_cache();

        log::info!("Updating...");

        // make sure we have a lock file
        let mut cmd = Command::new("cargo");
        cmd.arg("update").current_dir(&package_path);
        run_cargo(&mut cmd, &format!("running `cargo update` for {package}"))?;

        // prepare all the deps we need
        let mut cmd = Command::new("cargo");
        cmd.arg("local-registry")
            .arg("--no-delete")
            .arg("--sync")
            .arg("Cargo.lock")
            .arg("../target/local-registry")
            .current_dir(&package_path);
        run_cargo(&mut cmd, &format!("syncing dependencies for {package}"))?;

        std::fs::write(
            ".cargo/config.toml",
            format!(
                r#"{}
        # {}{}
        [source.crates-io]
        registry = 'sparse+https://index.crates.io/'
        replace-with = 'local-registry'

        [source.local-registry]
        local-registry = '{}'
    "#,
                &original_config,
                "STOP",
                "SHIP",
                windows_safe_path(
                    &std::path::PathBuf::from("target/local-registry")
                        .canonicalize()
                        .unwrap()
                )
                .display()
            ),
        )?;
        let mut cmd = Command::new("cargo");
        cmd.arg("package")
            .arg("--no-verify")
            .arg("--verbose")
            .arg("--allow-dirty")
            .arg("--index=http://crates.io")
            .arg("--target-dir=../target")
            .current_dir(&package_path);
        // A plan crate that fails to package is a hard error. Restore the config
        // before reacting so a failure does not leave the source block behind.
        let packaged = run_cargo(&mut cmd, &format!("packaging {package}"));
        std::fs::write(".cargo/config.toml", &original_config)?;
        packaged?;

        // copy the crate to our registry
        let toml = package.toml();
        let Some(ref toml) = *toml else {
            unreachable!("");
        };
        let krate = toml.manifest["package"]["name"].as_str().unwrap();
        let version = toml.manifest["package"]["version"].as_str().unwrap();
        std::fs::copy(
            PathBuf::from(".")
                .join("target")
                .join("package")
                .join(format!("{}-{}.crate", krate, version)),
            PathBuf::from(format!("target/local-registry/{}-{}.crate", krate, version)),
        )?;

        // copy metadata to the index
        let index_file = PathBuf::from("target/local-registry/index/")
            .join(&krate[..2])
            .join(&krate[2..][..2])
            .join(krate);

        let mut entries = Vec::new();
        if std::fs::exists(&index_file)? {
            let index_file_contents = std::fs::read_to_string(&index_file)?;
            for line in index_file_contents.lines() {
                let item: serde_json::Value = serde_json::de::from_str(line).unwrap();
                if item["vers"] != version {
                    entries.push(item);
                }
            }
        }
        let mut entry: serde_json::Value = serde_json::de::from_str(
            &std::fs::read_to_string(
                PathBuf::from(".")
                    .join("target")
                    .join("package")
                    .join("tmp-registry")
                    .join("index")
                    .join(&krate[..2])
                    .join(&krate[2..][..2])
                    .join(krate),
            )
            .unwrap(),
        )
        .unwrap();
        // `cargo package`'s index entry leaves out `rust_version`; see
        // `fill_rust_versions`.
        entry["rust_version"] = toml.manifest["package"]
            .get("rust-version")
            .and_then(|v| v.as_str())
            .into();
        entries.push(entry);

        let mut contents = String::new();
        for entry in entries {
            contents.push_str(&serde_json::to_string(&entry).unwrap());
            contents.push('\n');
        }
        std::fs::write(&index_file, contents)?;
    }

    fill_rust_versions()
}

/// Copy each version's `rust_version` from crates.io into the local registry
/// index, where cargo-local-registry leaves it out.
///
/// Without it cargo's rust-version-aware resolver cannot tell which releases
/// need a newer compiler, so a compile-test on a pinned older toolchain
/// resolves versions it cannot build. `null` records that crates.io has none,
/// so later passes skip the line.
fn fill_rust_versions() -> Result<()> {
    use tame_index::{
        IndexLocation,
        IndexUrl,
        SparseIndex,
        external::reqwest::blocking::ClientBuilder,
        index::{FileLock, RemoteSparseIndex},
    };

    let mut files = HashMap::new();
    for entry in walkdir::WalkDir::new("target/local-registry/index") {
        let entry = entry?;
        if !entry.file_type().is_file() || entry.file_name() == "config.json" {
            continue;
        }
        let contents = std::fs::read_to_string(entry.path())?;
        if contents
            .lines()
            .any(|line| !line.is_empty() && !line.contains("\"rust_version\""))
        {
            files.insert(
                entry.file_name().to_string_lossy().into_owned(),
                entry.path().to_path_buf(),
            );
        }
    }
    if files.is_empty() {
        return Ok(());
    }
    log::info!("Filling in rust_version for {} crates", files.len());

    let index = SparseIndex::new(IndexLocation::new(IndexUrl::CratesIoSparse))
        .context("Failed to open the crates.io sparse index")?;
    let client = ClientBuilder::new()
        .timeout(std::time::Duration::from_secs(15))
        .build()
        .context("Failed to build an HTTP client for the crates.io index")?;
    let remote = RemoteSparseIndex::new(index, client);
    let results = remote.krates(
        files.keys().cloned().collect(),
        false,
        &FileLock::unlocked(),
    );

    for (name, result) in results {
        let published = result
            .with_context(|| format!("Failed to query the crates.io index for {name}"))?
            .map(|krate| {
                krate
                    .versions
                    .iter()
                    .map(|v| {
                        (
                            v.version.to_string(),
                            v.rust_version.as_deref().map(String::from),
                        )
                    })
                    .collect::<HashMap<_, _>>()
            })
            .unwrap_or_default();

        let path = &files[&name];
        let mut contents = String::new();
        for line in std::fs::read_to_string(path)?
            .lines()
            .filter(|l| !l.is_empty())
        {
            let mut entry: serde_json::Value = serde_json::from_str(line)
                .with_context(|| format!("Failed to parse {}", path.display()))?;
            if entry.get("rust_version").is_none()
                && let Some(rust_version) = entry["vers"].as_str().and_then(|v| published.get(v))
            {
                entry["rust_version"] = rust_version.clone().into();
            }
            contents.push_str(&serde_json::to_string(&entry)?);
            contents.push('\n');
        }
        std::fs::write(path, contents)?;
    }

    Ok(())
}

/// Every version of `krate` present as a `.crate` file in the local registry.
fn registry_versions_of_crate(krate: &str) -> Result<Vec<Version>> {
    let prefix = format!("{krate}-");
    let mut versions = Vec::new();
    for entry in std::fs::read_dir("target/local-registry/")? {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        // `esp-hal-embassy-1.0.0.crate` also starts with `esp-hal-`; the version
        // parse below rejects the leftover crate-name segment, so only exact
        // matches survive.
        let Some(rest) = name.strip_prefix(&prefix) else {
            continue;
        };
        let Some(vstr) = rest.strip_suffix(".crate") else {
            continue;
        };
        if let Ok(v) = vstr.parse::<Version>() {
            versions.push(v);
        }
    }
    Ok(versions)
}

fn ensure_cargo_local_registry() -> Result<()> {
    let check = std::process::Command::new("cargo")
        .arg("local-registry")
        .arg("--help")
        .output();

    match check {
        Ok(out) => {
            if !out.status.success() {
                std::process::Command::new("cargo")
                    .arg("install")
                    .arg("cargo-local-registry")
                    .output()?;
            }
        }
        Err(_) => {
            std::process::Command::new("cargo")
                .arg("install")
                .arg("cargo-local-registry")
                .output()?;
        }
    }

    Ok(())
}

fn revert_scrap_path_deps() -> Result<()> {
    let pkgs = [
        crate::Package::Examples.to_string(),
        crate::Package::HilTest.to_string(),
        crate::Package::HilTestRadio.to_string(),
        crate::Package::QaTest.directory().to_string(),
        crate::Package::CompileTests.directory().to_string(),
    ];

    for pkg in pkgs {
        if let Ok(manifest_paths) = crate::find_packages(Path::new(&pkg)) {
            let manifest_paths = if !manifest_paths.is_empty() {
                manifest_paths
            } else {
                vec![PathBuf::from(&pkg)]
            };

            for manifest_path in manifest_paths {
                if std::fs::exists(manifest_path.join("Cargo.toml$"))? {
                    std::fs::remove_file(manifest_path.join("Cargo.toml"))?;
                    std::fs::rename(
                        manifest_path.join("Cargo.toml$"),
                        manifest_path.join("Cargo.toml"),
                    )?;
                }

                if std::fs::exists(manifest_path.join(".cargo/config.toml$"))? {
                    std::fs::remove_file(manifest_path.join(".cargo/config.toml"))?;
                    std::fs::rename(
                        manifest_path.join(".cargo/config.toml$"),
                        manifest_path.join(".cargo/config.toml"),
                    )?;
                }
            }
        }
    }

    Ok(())
}

fn scrap_path_deps(plan: &Plan) -> Result<()> {
    if !std::fs::exists("target/local-registry")? {
        bail!("Cannot scrap path dependencies - run `init` first.");
    }

    // `examples/qa` is already found by the examples walk. Visiting it again
    // resolves the rewritten manifest instead of the path dependencies.
    let pkgs = [
        crate::Package::Examples.to_string(),
        crate::Package::HilTest.to_string(),
        crate::Package::HilTestRadio.to_string(),
    ];

    let mut probes = HashMap::new();
    for pkg in pkgs {
        if let Ok(manifest_paths) = crate::find_packages(Path::new(&pkg)) {
            let manifest_paths = if !manifest_paths.is_empty() {
                manifest_paths
            } else {
                vec![PathBuf::from(&pkg)]
            };

            for manifest_path in manifest_paths {
                // make sure we have a lock file
                std::fs::remove_file(manifest_path.join("Cargo.lock")).ok();
                let mut cmd = Command::new("cargo");
                cmd.arg(format!("+{}", toolchain()))
                    .arg("metadata")
                    .arg("--format-version=1")
                    .current_dir(&manifest_path);
                run_cargo(
                    &mut cmd,
                    &format!("resolving metadata in {}", manifest_path.display()),
                )?;

                // add dependencies to the local registry
                let mut cmd = Command::new("cargo");
                cmd.arg("local-registry")
                    .arg("--no-delete")
                    .arg("--sync")
                    .arg("Cargo.lock")
                    .arg(windows_safe_path(
                        &std::path::PathBuf::from("target/local-registry")
                            .canonicalize()
                            .unwrap(),
                    ))
                    .current_dir(&manifest_path);
                run_cargo(
                    &mut cmd,
                    &format!("syncing dependencies in {}", manifest_path.display()),
                )?;

                // rename files we are going to change
                std::fs::rename(
                    manifest_path.join("Cargo.toml"),
                    manifest_path.join("Cargo.toml$"),
                )?;
                if std::fs::exists(manifest_path.join(".cargo/config.toml"))? {
                    std::fs::rename(
                        manifest_path.join(".cargo/config.toml"),
                        manifest_path.join(".cargo/config.toml$"),
                    )?;
                }

                // scrap the path dependencies, use version from local registry
                let contents = std::fs::read_to_string(manifest_path.join("Cargo.toml$"))?;
                let mut toml = contents.parse::<toml_edit::DocumentMut>()?;
                let mut rewrites = PathDepRewrites::default();

                for key in DEPENDENCY_TABLES {
                    if let Some(table) = toml.get_mut(key).and_then(|t| t.as_table_like_mut()) {
                        rewrite_path_deps(table, plan, &mut rewrites)?;
                    }
                }
                if let Some(targets) = toml.get_mut("target").and_then(|t| t.as_table_like_mut()) {
                    for (_, target) in targets.iter_mut() {
                        for key in DEPENDENCY_TABLES {
                            if let Some(table) =
                                target.get_mut(key).and_then(|t| t.as_table_like_mut())
                            {
                                rewrite_path_deps(table, plan, &mut rewrites)?;
                            }
                        }
                    }
                }

                let PathDepRewrites {
                    frozen,
                    frozen_versions,
                    planned,
                } = rewrites;
                let mut unresolvable = BTreeSet::new();
                for (krate, version, mut features) in frozen_versions {
                    features.retain(|f| frozen[&krate].contains(f));
                    if !resolves_with_plan(&krate, &version, &features, &planned, &mut probes)? {
                        unresolvable.insert(krate);
                    }
                }
                strip_unpublished_features(&mut toml, &frozen, &unresolvable);

                let processed = format!("#{}{}\n{}", "STOP", "SHIP", toml.to_string());
                std::fs::write(manifest_path.join("Cargo.toml"), processed)?;

                // add the local registry to the config.toml
                let config = std::fs::read_to_string(manifest_path.join(".cargo/config.toml$"))?;
                if !config.contains("local-registry") {
                    std::fs::write(
                        manifest_path.join(".cargo/config.toml"),
                        with_local_registry_source(&config)?,
                    )?;
                }
            }
        }
    }

    fill_rust_versions()?;
    redirect_compile_tests()
}

/// The features `krate` declares at `version` in the local registry index.
fn registry_features(krate: &str, version: &Version) -> Result<BTreeSet<String>> {
    let index_file = PathBuf::from("target/local-registry/index")
        .join(&krate[..2])
        .join(&krate[2..4])
        .join(krate);
    let index = std::fs::read_to_string(&index_file)
        .with_context(|| format!("Failed to read {}", index_file.display()))?;
    crate::firmware::features_for_version(&index, version)
}

const DEPENDENCY_TABLES: [&str; 3] = ["dependencies", "build-dependencies", "dev-dependencies"];

/// What [`rewrite_path_deps`] pointed at the registry in one manifest.
#[derive(Default)]
struct PathDepRewrites {
    /// Crates outside the plan, with the features their release declares.
    frozen: HashMap<String, BTreeSet<String>>,
    /// Crates outside the plan, with their release and the features the
    /// manifest enables on them.
    frozen_versions: Vec<(String, Version, Vec<String>)>,
    /// Plan crates, at their planned versions.
    planned: BTreeMap<String, Version>,
}

/// Point the path dependencies to workspace crates in `table` at registry
/// versions: the plan's version for a crate being released, otherwise the
/// newest in the registry.
fn rewrite_path_deps(
    table: &mut dyn toml_edit::TableLike,
    plan: &Plan,
    rewrites: &mut PathDepRewrites,
) -> Result<()> {
    for (key, dep) in table.iter_mut() {
        let krate = key.get();

        // Path deps only. A git or crates.io crate whose name starts with `esp-`
        // (voice_assistant's `esp-sr`) is not a workspace package; requiring a
        // registry copy aborts the release check.
        let workspace_crate = krate.starts_with("esp-") || Package::from_str(krate, true).is_ok();
        if !workspace_crate
            || !dep
                .as_table_like()
                .is_some_and(|table| table.get("path").is_some())
        {
            continue;
        }

        let registry_versions = registry_versions_of_crate(krate)?;
        // A crate that does not map to a `Package` cannot be in the plan, so it
        // takes the newest registry version like any frozen crate.
        let replacement = match Package::from_str(krate, true) {
            Ok(pkg) => choose_replacement_version(&pkg, plan, &registry_versions)?,
            Err(_) => registry_versions
                .into_iter()
                .max()
                .ok_or_else(|| anyhow::anyhow!("`{krate}` has no version in the local registry"))?,
        };
        let in_plan = Package::from_str(krate, true)
            .is_ok_and(|pkg| plan.packages.iter().any(|entry| entry.package == pkg));
        if in_plan {
            rewrites
                .planned
                .insert(krate.to_string(), replacement.clone());
        } else {
            let features = dep
                .get("features")
                .and_then(|f| f.as_array())
                .map(|f| {
                    f.iter()
                        .filter_map(|f| f.as_str())
                        .map(String::from)
                        .collect()
                })
                .unwrap_or_default();
            rewrites
                .frozen_versions
                .push((krate.to_string(), replacement.clone(), features));
            rewrites
                .frozen
                .insert(krate.to_string(), registry_features(krate, &replacement)?);
        }

        if let Some(table) = dep.as_table_like_mut() {
            table.remove("path");
            table.insert("version", toml_edit::value(replacement.to_string()));
        }
    }
    Ok(())
}

/// Whether `krate` at `version`, with `features`, resolves against the local
/// registry together with the plan crates a project uses (`planned`).
///
/// A crate outside the plan can pin a line of a plan crate that this release
/// moves past (`esp-radio 1.0.0-beta.1` holds `esp-hal` at `~1.2`). Results
/// are cached in `probes`, keyed by the probe manifest.
fn resolves_with_plan(
    krate: &str,
    version: &Version,
    features: &[String],
    planned: &BTreeMap<String, Version>,
    probes: &mut HashMap<String, bool>,
) -> Result<bool> {
    let mut probe = DocumentMut::new();
    let mut package = Table::new();
    package.insert("name", toml_edit::value("rel-check-probe"));
    package.insert("version", toml_edit::value("0.0.0"));
    package.insert("edition", toml_edit::value("2024"));
    probe.insert("package", toml_edit::Item::Table(package));

    let mut deps = Table::new();
    let mut frozen = toml_edit::InlineTable::new();
    frozen.insert("version", format!("={version}").into());
    frozen.insert(
        "features",
        features.iter().collect::<toml_edit::Array>().into(),
    );
    deps.insert(krate, toml_edit::value(frozen));
    for (name, version) in planned {
        deps.insert(name, toml_edit::value(format!("={version}")));
    }
    probe.insert("dependencies", toml_edit::Item::Table(deps));
    probe.insert("workspace", toml_edit::Item::Table(Table::new()));
    let manifest = probe.to_string();

    if let Some(&resolves) = probes.get(&manifest) {
        return Ok(resolves);
    }

    let dir = PathBuf::from("target/rel-check-probe").join(probes.len().to_string());
    if std::fs::exists(&dir)? {
        std::fs::remove_dir_all(&dir)?;
    }
    std::fs::create_dir_all(dir.join("src"))?;
    std::fs::create_dir_all(dir.join(".cargo"))?;
    std::fs::write(dir.join("src/main.rs"), "fn main() {}\n")?;
    std::fs::write(dir.join("Cargo.toml"), &manifest)?;
    std::fs::write(
        dir.join(".cargo/config.toml"),
        with_local_registry_source("")?,
    )?;

    let output = Command::new("cargo")
        .arg(format!("+{}", toolchain()))
        .arg("generate-lockfile")
        .current_dir(&dir)
        .env_clear()
        .envs(cargo_env())
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .output()
        .context("Failed to spawn cargo while probing the local registry")?;
    let resolves = output.status.success();
    if !resolves {
        log::warn!(
            "`{krate}` {version} does not resolve with this release's crates; firmware that \
             needs it is skipped:\n{}",
            String::from_utf8_lossy(&output.stderr)
        );
    }
    probes.insert(manifest, resolves);
    Ok(resolves)
}

/// Drop what `doc` asks of crates outside the plan that their newest release
/// cannot give, and record the gaps in `[package.metadata.rel-check]` so xtask
/// skips the firmware that needs them (see `firmware::rel_check_gap`).
///
/// `frozen` maps each such dependency to the features its release declares; the
/// tree may already use features added since (`esp-radio/bredr`).
/// `unresolvable` names those whose release does not resolve with the plan
/// crates (see [`resolves_with_plan`]): a required one skips the package, an
/// optional one is removed so the package still resolves for the firmware that
/// does not enable it.
fn strip_unpublished_features(
    doc: &mut DocumentMut,
    frozen: &HashMap<String, BTreeSet<String>>,
    unresolvable: &BTreeSet<String>,
) {
    if frozen.is_empty() {
        return;
    }
    let missing = |dep: &str, feature: &str| {
        frozen
            .get(dep.trim_end_matches('?'))
            .is_some_and(|published| !published.contains(feature))
    };

    // A dependency-level feature is always on: the whole package needs it.
    let mut skip = toml_edit::Array::new();
    let mut removed = BTreeSet::new();
    for key in ["dependencies", "build-dependencies", "dev-dependencies"] {
        let Some(deps) = doc.get_mut(key).and_then(|d| d.as_table_like_mut()) else {
            continue;
        };
        for (dep, item) in deps.iter_mut() {
            if unresolvable.contains(dep.get()) {
                let optional = item
                    .get("optional")
                    .and_then(|o| o.as_bool())
                    .unwrap_or(false);
                if optional {
                    removed.insert(dep.get().to_string());
                } else {
                    skip.push(format!(
                        "it needs `{}`, whose newest release does not resolve with this release's \
                         crates",
                        dep.get()
                    ));
                }
            }
            let Some(features) = item
                .as_table_like_mut()
                .and_then(|t| t.get_mut("features"))
                .and_then(|f| f.as_array_mut())
            else {
                continue;
            };
            features.retain(|f| {
                let Some(feature) = f.as_str() else {
                    return true;
                };
                if missing(dep.get(), feature) {
                    skip.push(format!(
                        "it needs `{0}/{feature}`, which the published `{0}` does not declare",
                        dep.get()
                    ));
                    return false;
                }
                true
            });
        }
        for dep in &removed {
            deps.remove(dep);
        }
    }

    // A `[features]` entry is only on when firmware enables it; keep the name
    // valid but empty of the missing feature or removed dependency, and mark it
    // and its dependents. A removed dependency's implicit feature is marked too.
    let mut unavailable = removed.clone();
    if let Some(table) = doc.get_mut("features").and_then(|f| f.as_table_mut()) {
        for (name, values) in table.iter_mut() {
            let Some(values) = values.as_array_mut() else {
                continue;
            };
            let mut enables_missing = false;
            values.retain(|v| {
                let Some(v) = v.as_str() else {
                    return true;
                };
                let (dep, feature) = match v.split_once('/') {
                    Some((dep, feature)) => (dep, Some(feature)),
                    None => (v.strip_prefix("dep:").unwrap_or(v), None),
                };
                let weak = dep.ends_with('?');
                let dep = dep.trim_end_matches('?');
                let drop =
                    removed.contains(dep) || feature.is_some_and(|feature| missing(dep, feature));
                enables_missing |= drop && !weak;
                !drop
            });
            if enables_missing {
                unavailable.insert(name.get().to_string());
            }
        }
        loop {
            let dependents = table
                .iter()
                .filter(|(name, _)| !unavailable.contains(*name))
                .filter(|(_, values)| {
                    values.as_array().is_some_and(|values| {
                        values
                            .iter()
                            .any(|v| v.as_str().is_some_and(|v| unavailable.contains(v)))
                    })
                })
                .map(|(name, _)| name.to_string())
                .collect::<Vec<_>>();
            if dependents.is_empty() {
                break;
            }
            unavailable.extend(dependents);
        }
    }

    let mut marker = Table::new();
    if !skip.is_empty() {
        marker.insert("skip", toml_edit::value(skip));
    }
    if !unavailable.is_empty() {
        marker.insert(
            "unavailable-features",
            toml_edit::value(unavailable.into_iter().collect::<toml_edit::Array>()),
        );
    }
    let mut published = Table::new();
    for (dep, features) in frozen {
        let features = if removed.contains(dep) {
            toml_edit::Array::new()
        } else {
            features.iter().collect()
        };
        published.insert(dep, toml_edit::value(features));
    }
    marker.insert("published-features", toml_edit::Item::Table(published));

    let Some(package) = doc.get_mut("package").and_then(|p| p.as_table_mut()) else {
        return;
    };
    let metadata = package.entry("metadata").or_insert_with(|| {
        let mut metadata = Table::new();
        metadata.set_implicit(true);
        toml_edit::Item::Table(metadata)
    });
    if let Some(metadata) = metadata.as_table_like_mut() {
        metadata.insert("rel-check", toml_edit::Item::Table(marker));
    }
}

/// `config` with crates.io replaced by the local registry.
fn with_local_registry_source(config: &str) -> Result<String> {
    Ok(format!(
        r#"{}

# {}{}
[source.crates-io]
registry = 'sparse+https://index.crates.io/'
replace-with = 'local-registry'

[source.local-registry]
local-registry = '{}'
"#,
        config,
        "STOP",
        "SHIP",
        local_registry_path()?.display()
    ))
}

/// Resolve every compile-test project against the local registry, or a plan
/// crate's unpublished version cannot resolve. Requirements stay untouched,
/// unlike `scrap_path_deps`: the frozen lines' pins are what is under test.
fn redirect_compile_tests() -> Result<()> {
    let root = Path::new(crate::Package::CompileTests.directory());
    for project in crate::find_packages(root)? {
        let config_path = project.join(".cargo/config.toml");
        let backup_path = project.join(".cargo/config.toml$");
        if std::fs::exists(&backup_path)? {
            continue;
        }

        // `init` resolved these against crates.io; a stale lock would hide the
        // plan's semver-compatible releases from the frozen lines.
        std::fs::remove_file(project.join("Cargo.lock")).ok();

        let config = std::fs::read_to_string(&config_path)
            .with_context(|| format!("Failed to read {}", config_path.display()))?;
        std::fs::rename(&config_path, &backup_path)?;
        std::fs::write(&config_path, with_local_registry_source(&config)?)?;
    }

    Ok(())
}

// ---

fn topological_sort(dep_graph: &HashMap<Package, Vec<Package>>) -> Vec<Package> {
    let mut sorted = Vec::new();
    let mut dep_graph = dep_graph.clone();
    while !dep_graph.is_empty() {
        dep_graph.retain(|pkg, deps| {
            deps.retain(|dep| !sorted.contains(dep));

            if deps.is_empty() {
                sorted.push(*pkg);
                false
            } else {
                true
            }
        });
    }

    sorted
}

const EXPECTED: (u64, u64) = (0, 1);
const EXACT_ALLOWLIST: [Package; 1] = [Package::EspRadio];

/// Checks that the esp-rom-sys dependency policy is followed across the workspace.
fn check_rom_sys_policy(workspace: &Path) -> Result<()> {
    let mut errs = Vec::new();
    let mut global_exact: Option<Version> = None;
    let mut count = 0;

    for pkg in Package::iter().filter(|&p| p != Package::Examples) {
        let Ok(mut toml) = CargoToml::new(workspace, pkg) else {
            continue;
        };
        let mut found = false;

        toml.visit_dependencies(|path, _, table| {
            let Some(raw) = get_ver(table, "esp-rom-sys") else {
                return;
            };
            let Ok(req) = VersionReq::parse(&raw) else {
                return errs.push(format!("Bad semver: {raw}"));
            };

            let exact = extract_exact(&req.comparators);
            let is_allowed = EXACT_ALLOWLIST.contains(&pkg);
            found = true;
            count += 1;

            if is_allowed != exact.is_some() {
                errs.push(format!("{pkg}: pin policy mismatch for '{raw}'"));
            }

            if let Some(v) = exact {
                if global_exact.get_or_insert(v.clone()) != &v {
                    errs.push(format!("Conflicting pins: {raw}"));
                }
            }

            let in_line = req
                .comparators
                .iter()
                .all(|c| c.major == EXPECTED.0 && c.minor == Some(EXPECTED.1));
            if !in_line || req.matches(&Version::new(EXPECTED.0, EXPECTED.1 + 1, 0)) {
                errs.push(format!(
                    "{path}: must stay on {}.{}.*",
                    EXPECTED.0, EXPECTED.1
                ));
            }
        });

        if EXACT_ALLOWLIST.contains(&pkg) && !found {
            errs.push(format!("Missing required pin for {pkg:?}"));
        }
    }

    if errs.is_empty() {
        Ok(log::info!("Checked {count} deps, all good."))
    } else {
        bail!("Policy failed:\n- {}", errs.join("\n- "))
    }
}

fn get_ver(table: &Table, target: &str) -> Option<String> {
    table.iter().find_map(|(name, item)| {
        let pkg = item.get("package").and_then(|i| i.as_str()).unwrap_or(name);
        if pkg != target {
            return None;
        }
        item.as_str()
            .or_else(|| item.get("version").and_then(|v| v.as_str()))
            .map(Into::into)
    })
}

fn extract_exact(comps: &[Comparator]) -> Option<Version> {
    let c = comps.first()?;
    (comps.len() == 1 && c.op == Op::Exact).then(|| Version {
        major: c.major,
        minor: c.minor.unwrap_or(0),
        patch: c.patch.unwrap_or(0),
        pre: c.pre.clone(),
        build: Default::default(),
    })
}

#[cfg(all(test, feature = "rel-check"))]
mod tests {
    use super::*;

    fn ver(s: &str) -> Version {
        Version::parse(s).unwrap()
    }

    fn sample_plan() -> Plan {
        let json = r#"{
  "base": "main",
  "slug": "abc123",
  "packages": [
    { "package": "esp-metadata-generated", "semver_checked": false, "current_version": "0.5.1", "new_version": "0.6.0", "tag_name": "esp-metadata-generated-v0.6.0", "bump": { "base": "Minor", "pre": null } },
    { "package": "esp-hal", "semver_checked": true, "current_version": "1.2.0", "new_version": "1.3.0", "tag_name": "esp-hal-v1.3.0", "bump": { "base": "Minor", "pre": null } }
  ]
}"#;
        serde_json::from_str(json).unwrap()
    }

    #[test]
    fn plan_crate_uses_plan_version_over_registry() {
        // The registry carries a newer version, but a plan crate resolves to its
        // planned version.
        let registry = [ver("0.6.5"), ver("0.5.1")];
        let chosen =
            choose_replacement_version(&Package::EspMetadataGenerated, &sample_plan(), &registry)
                .unwrap();
        assert_eq!(chosen, ver("0.6.0"));
    }

    #[test]
    fn frozen_crate_uses_newest_registry_version() {
        let registry = [ver("0.10.0"), ver("0.11.0"), ver("0.9.0")];
        let chosen =
            choose_replacement_version(&Package::EspAlloc, &sample_plan(), &registry).unwrap();
        assert_eq!(chosen, ver("0.11.0"));
    }

    #[test]
    fn frozen_crate_without_registry_versions_errors() {
        assert!(choose_replacement_version(&Package::EspAlloc, &sample_plan(), &[]).is_err());
    }

    fn seed_of(manifest: &str, published: &[(&str, &[&str])]) -> DocumentMut {
        let published = published
            .iter()
            .map(|(name, features)| {
                (
                    name.to_string(),
                    features.iter().map(|f| f.to_string()).collect(),
                )
            })
            .collect();
        seed_manifest(&manifest.parse().unwrap(), &published)
    }

    fn default_features(seed: &DocumentMut) -> Vec<String> {
        seed["features"]["default"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_str().unwrap().to_string())
            .collect()
    }

    const MANIFEST: &str = r#"
[package]
name = "frozen"
version = "0.0.0"

[dependencies]
esp-hal = { version = "~1.1.0", features = ["unstable"] }
esp-log = "*"
static_cell = "2.1.0"
"#;

    #[test]
    fn seed_drops_unpublished_workspace_crates() {
        let seed = seed_of(MANIFEST, &[("esp-hal", &["esp32c5"])]);
        let deps = seed["dependencies"].as_table().unwrap();
        assert!(!deps.contains_key("esp-log"));
        assert!(deps.contains_key("esp-hal"));
        assert!(deps.contains_key("static_cell"));
    }

    #[test]
    fn seed_enables_the_given_features() {
        let seed = seed_of(
            MANIFEST,
            &[("esp-hal", &["esp32c3", "esp32c5", "unstable"])],
        );
        let mut features = default_features(&seed);
        features.sort();
        assert_eq!(
            features,
            ["esp-hal/esp32c3", "esp-hal/esp32c5", "esp-hal/unstable"]
        );
    }

    #[test]
    fn locked_features_follow_the_locked_version() {
        let dep = PublishedDep {
            name: "esp-hal".into(),
            krate: "esp-hal".into(),
            req: VersionReq::parse("*").unwrap(),
            index: [
                r#"{"vers":"1.1.2","features":{"esp32c5":[]}}"#,
                r#"{"vers":"1.2.3","features":{"esp32c5":[],"esp32s31":[]}}"#,
            ]
            .join("\n"),
        };
        let lock = r#"
[[package]]
name = "esp-hal"
version = "1.1.2"
"#;
        let features = locked_features(&[dep], lock).unwrap();
        assert_eq!(features["esp-hal"], BTreeSet::from(["esp32c5".to_string()]));
    }

    fn stripped_with(manifest: &str, unresolvable: &[&str]) -> DocumentMut {
        let mut doc = manifest.parse().unwrap();
        let frozen = HashMap::from([(
            "esp-radio".to_string(),
            BTreeSet::from(["ble".to_string(), "esp32".to_string()]),
        )]);
        let unresolvable = unresolvable.iter().map(|d| d.to_string()).collect();
        strip_unpublished_features(&mut doc, &frozen, &unresolvable);
        doc
    }

    fn stripped(manifest: &str) -> DocumentMut {
        stripped_with(manifest, &[])
    }

    const RADIO_PACKAGE: &str = r#"
[package]
name = "hil-test"

[dependencies]
esp-hal = { version = "1.3.0" }
esp-radio = { version = "1.0.0-beta.1", optional = true }
esp-rtos = { version = "0.5.0", optional = true }

[features]
esp-radio = ["dep:esp-radio", "dep:esp-rtos", "esp-rtos/esp-radio"]
esp-radio-unstable = ["esp-radio/unstable"]
esp32 = ["esp-hal/esp32", "esp-radio?/esp32"]
"#;

    #[test]
    fn unresolvable_optional_crate_is_removed_and_its_users_skipped() {
        let doc = stripped_with(RADIO_PACKAGE, &["esp-radio"]);
        let deps = doc["dependencies"].as_table().unwrap();
        assert!(!deps.contains_key("esp-radio"));
        assert!(deps.contains_key("esp-rtos"));
        assert_eq!(
            doc["features"]["esp-radio"].as_array().unwrap().len(),
            2,
            "only the esp-radio references go"
        );

        // Chip features only weakly reference it, so other firmware still builds.
        assert_eq!(gap(&doc, &["esp32"]), None);
        assert!(gap(&doc, &["esp-radio"]).is_some());
        assert!(gap(&doc, &["esp-radio-unstable"]).is_some());
        assert!(gap(&doc, &["esp-radio/esp32"]).is_some());
    }

    #[test]
    fn unresolvable_required_crate_skips_the_package() {
        let doc = stripped_with(
            r#"
[package]
name = "embassy_coex"

[dependencies]
esp-radio = { version = "1.0.0-beta.1", features = ["ble"] }
"#,
            &["esp-radio"],
        );
        assert!(
            doc["dependencies"]
                .as_table()
                .unwrap()
                .contains_key("esp-radio")
        );
        assert!(gap(&doc, &[]).is_some());
    }

    fn gap(doc: &DocumentMut, features: &[&str]) -> Option<String> {
        let features = features.iter().map(|f| f.to_string()).collect::<Vec<_>>();
        crate::firmware::rel_check_gap(doc, &features)
    }

    #[test]
    fn unpublished_dependency_feature_skips_the_package() {
        let doc = stripped(
            r#"
[package]
name = "discoverable"

[dependencies]
esp-radio = { version = "1.0.0-beta.1", features = ["ble", "bredr"] }
"#,
        );
        let features = doc["dependencies"]["esp-radio"]["features"]
            .as_array()
            .unwrap();
        assert_eq!(features.len(), 1);
        assert!(gap(&doc, &[]).unwrap().contains("`esp-radio/bredr`"));
    }

    #[test]
    fn unpublished_feature_entry_skips_only_firmware_enabling_it() {
        let doc = stripped(
            r#"
[package]
name = "hil-test"

[dependencies]
esp-radio = { version = "1.0.0-beta.1", optional = true }

[features]
esp-radio-ble = ["esp-radio/ble"]
esp-radio-bredr = ["esp-radio/bredr"]
radio-all = ["esp-radio-bredr"]
"#,
        );
        assert!(
            doc["features"]["esp-radio-bredr"]
                .as_array()
                .unwrap()
                .is_empty()
        );
        assert_eq!(gap(&doc, &["esp-radio-ble", "esp-radio/esp32"]), None);
        assert!(gap(&doc, &["esp-radio-bredr"]).is_some());
        assert!(gap(&doc, &["radio-all"]).is_some());
        assert!(gap(&doc, &["esp-radio/bredr"]).is_some());
    }

    #[test]
    fn manifest_without_frozen_crates_is_untouched() {
        let manifest = "[package]\nname = \"x\"\n";
        let mut doc: DocumentMut = manifest.parse().unwrap();
        strip_unpublished_features(&mut doc, &HashMap::new(), &BTreeSet::new());
        assert_eq!(doc.to_string(), manifest);
    }

    #[test]
    fn seed_is_its_own_workspace() {
        let seed = seed_of(MANIFEST, &[]);
        assert!(seed["workspace"].is_table());
        assert!(default_features(&seed).is_empty());
    }
}

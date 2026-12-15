# xtask

Automation using [cargo-xtask](https://github.com/matklad/cargo-xtask).

## Usage

```text
Usage: esp-devtool <COMMAND>

Commands:
  build                 Build examples or HIL tests
  run                   Run an example or qa binary
  check                 Check crates, or try-build examples and tests
  test                  Run HIL tests
  doc                   Build rustdoc for the specified packages and chips
  doc-tests             Run rustdoc tests for the specified chip
  elfs                  Run prebuilt ELFs with probe-rs
  release               Release-related subcommands
  ci                    Perform (parts of) the checks done in CI
  fmt                   Format all packages in the workspace with rustfmt
  clean                 Run cargo clean
  lint                  Lint all packages in the workspace with clippy
  ...
```

`build` / `run` / `check` / `test` take free-form tokens (chip, crate, example, test, or a package
alias like `examples` / `qa` / `tests`) in any order. There is no `--chip` flag: write `esp32c6`,
or `c6` for short.
A crate name is only a token `check` acts on, the other three want firmware: examples or HIL tests.
`--package` exists for callers that want to be explicit and accepts the same names and aliases the
tokens do, so `build qa all esp32c6` and `build all --package qa-test esp32c6` are the same command.

`lint`, `ci`, `doc`, `doc-tests` and `check-global-symbols` take the chip the same way,
as a bare name, shortened or not. The one exception is `semver-check`, which takes `--chips`, it has a subcommand of
its own, and clap cannot tell a trailing chip name from it.

`lint` and `doc` read crates from their tokens too, so `doc esp-hal esp-radio
esp32 esp32c6` documents both crates for both chips. Naming no crate means every crate, naming no
chip means every chip.

```text
cargo xtask build --help
```

```text
Usage: esp-devtool build [OPTIONS] [TOKENS]...
```

### Selecting examples

```text
cargo xtask build uart esp32c6
cargo xtask build examples all esp32c6
cargo xtask build qa all esp32c6
cargo xtask run hello_world
```

`examples` / `qa` / `tests` are package aliases, so `build examples uart` still selects the examples
crate. Omitting the name is not a shortcut for `all`. The command asks which example to act on, so a
caller with no terminal — a script, a CI job, an agent — gets an error naming this argument instead
of a build. The chip name behaves the same way when it is missing.

A name may be a binary name, a relative path (`ota/update`), or a fragment that fits one of them:
`build sdmmc` finds `sdmmc_sd_async`. `-` and `_` are interchangeable, so `run sleep_timer` finds
`sleep-timer`. A name that fits several binaries, or none, opens a selector over every binary the
command can act on, with the name already typed into its filter. Without a terminal, several fits
are an error listing them.

`run`, `test` and `check` infer the chip from a connected device when it is not named. `run` and
`test` use the tool they are about to drive it with, `espflash` and `probe-rs`. `check` drives
nothing, so it takes whichever of the two finds a device, and only looks from a terminal — scripts
and CI jobs keep checking every chip. `build` never looks at hardware at all.

When an example fails, `run` offers a retry. A retry looks for the board again, on every port rather
than the one it flashed, so a devkit swapped in meanwhile is picked up wherever it turns up. A
different chip starts the command over for it.

`check` with no example or test name and nothing connected checks every published crate on every
chip. To build every HIL test for a chip, write `all` or omit the test name: `build tests esp32c6`.

### Compiling a crate

`build` only builds firmware, so a crate goes to `check`: `check esp-hal esp32c6` compiles the crate
for that chip, once per feature case from its `check-configs`. Naming no chip does that for every
chip it supports.

`cargo check` skips codegen and linking, so it will not hand you an artifact. Reach for cargo itself
when you need one, the crates sit outside the root workspace:

```text
cd esp-hal
cargo build --release --target riscv32imac-unknown-none-elf --no-default-features \
    --features esp32c6,unstable,rt
```

## `cargo xtask` vs `esp-devtool`

The binary is named **`esp-devtool`**. `cargo xtask` is just a cargo alias that builds and
runs it from this repo.

Same CLI, two ways to invoke it:

| How | When to use |
|---|---|
| `cargo xtask <command>` | Default while working in this repo. Cargo rebuilds the tool when its sources change. |
| `esp-devtool <command>` | Daily use after a one-time install. Skips the rebuild of the tool itself. |

Install from the repository root:

```text
cargo install-xtask
```

That is an alias for `cargo install --path ./xtask --all-features`. The binary lands in
`~/.cargo/bin/esp-devtool` (must be on `PATH`, which rustup usually already provides).

Reinstall after pulling changes that touch `xtask/` or `esp-metadata/` (new chips, new
drivers, CLI changes). Until you reinstall, `esp-devtool` is the old binary.

```text
esp-devtool fmt
esp-devtool fmt --check
cargo xtask fmt              # same command, rebuilt from source
cargo xfmt                   # cargo alias for `xtask fmt`
```

`fmt-packages` and `format-packages` remain aliases of `fmt`. `lint-packages` remains an alias of
`lint`.

## Releasing crates

To start the release process, run `cargo xrelease plan` to prepare all crates, or `cargo xrelease plan <a space-separated list of crates>` to release a specific crate and its dependencies.

For example, to release `esp-println`, run `cargo xrelease plan esp-println`.

The release is a multi-step process. Each step in the process will tell you what to do next.

### Patch releases

Patch releases are made from backport branches (e.g. `esp-hal-1.1.x`).
Ensure bug-fix PRs are cherry-picked to the backport branch first (label with
`{package}-backport` on `main` to trigger automatic cherry-pick PRs).

The standard `plan` → `execute-plan` → `publish-plan` → `post-release` flow
works from a backport branch — the tooling auto-detects it, scopes to the
single backport package, and forces Patch bumps. No `--allow-non-main` needed.

## Host tests

`cargo xtask host-tests` runs host-side unit tests. CI invokes it for every
package where `Package::has_host_tests` finds a `#[test]` function under
`src/**/*.rs`.

Manifest consistency tests (for example `cargo test chip_coverage`) live in the
`xtask` crate itself. CI covers them with `cd xtask && cargo test --features release`
in the same `host-tests` job. Run that locally the same way.

**Detection is not enough.** Each package with host tests also needs `host-test-configs`
under `[package.metadata.espressif]` in its `Cargo.toml`. Without it, xtask fails with
`Instructions for host testing were not provided in Cargo.toml (\`host-test-configs\`) for: '<package>'`
even though the tests compile with `cargo test -p <package>`.

When adding host tests to a package:

1. Add the tests (`#[test]` in `src/`, and/or `tests/*.rs` integration tests).
2. Add a `host-test-configs` array under `[package.metadata.espressif]` in the crate's `Cargo.toml`
   with the right `cargo test` options (`features`, `cargo-args`, `test-args`, `miri`). Copy a
   similar package if unsure.
3. Verify with `cargo xtask host-tests <package>`.

## Package metadata: `check-configs`, `clippy-configs`, `doc-config`, `semver-config`, `host-test-configs`

Published crates can list CI check, clippy, documentation, and semver cases under
`[package.metadata.espressif]` in their `Cargo.toml`. Each case is one inline table; `features`
and `env` are both optional:

```toml
[package.metadata.espressif]
check-configs = [
    { features = [] },
    {
        features = ["unstable", "rt"],
        env = {
            ESP_HAL_EMBASSY_CONFIG_TIMER_QUEUE = "generic"
        },
    },
    { features = ["unstable", "rt"], append = [
        { if = 'usb_otg_driver_supported', features = ["__usb_otg"] },
    ] },
]
clippy-configs = [
    { features = ["unstable", "rt"] },
]
doc-config = {
    features = ["unstable", "rt"],
    append = [
        { if = 'usb_otg_driver_supported', features = ["__usb_otg"] },
    ],
}
semver-config = {
    features = ["unstable", "rt"],
    append = [
        { if = 'wifi_driver_supported', features = ["wifi"] },
    ],
}
```

- `features` — cargo features to enable for that case (same as before).
- `env` — optional inline table of environment variables passed to the cargo invocation.
  Mainly used for `esp-config` options (`ESP_*` variables). Omit when no overrides are needed.
- `if` — optional somni expression; the whole case is skipped when the condition is false.
- `append` — optional list of partial inline tables. Matching rows add more `features` and/or
  `env` entries. Append rows may specify only `features` or only `env`.

`check-configs` and `clippy-configs` are arrays of cases. `doc-config` and `semver-config` are
single inline tables.

`cargo xtask check` reads `check-configs`; `cargo xtask lint` reads
`clippy-configs`; documentation builds read `doc-config`; semver checks read `semver-config`. If `check-configs` is absent, a single
default case with no features and no env overrides is used. `CI`, `DEFMT_LOG`, and `ESP_LOG`
(check only) are always set by xtask and override duplicate keys from metadata. Documentation
builds and doc-tests always set `RUSTDOCFLAGS` and override
duplicate keys from `doc-config`. Semver checks always set `RUSTDOCFLAGS` and override duplicate
keys from `semver-config`.

Other optional keys under `[package.metadata.espressif]`:

- `host-test-configs` — array of host `cargo test` cases (`features`, `cargo-args`, `test-args`, `miri`); see [Host tests](#host-tests) above.
- `host-features` — array of cargo features enabled when building or checking a host-buildable package on the host target.
- `aliases` — array of short CLI aliases accepted for the package in `cargo xtask` commands (for example `["test", "tests"]` on `hil-test` or `["qa"]` on `qa-test`).

## Test/example metadata use

Each test and example can specify metadata. This metadata is read, interpreted and used by the
`xtask`. It affects how a particular test or example is built, but it does not otherwise modify
the user's system. A test or example can specify one or more sets of metadata, called
"configurations".

Metadata lines come in the form of:

- `//% METADATA_KEY: value` - applies to all configuration.
- `//% METADATA_KEY(config_name_1, config_name_2, ...): value` - applies to specific configurations.

The following metadata keys can be used:

### `//% CHIP_FILTER`

A boolean expression that selects which chips the test or example is built for. If the line is
missing, the file is built for all known chips. A symbol in the expression is either a cfg name
(exactly as it appears in `#[cfg(...)]`, e.g. `i2c_master_driver_supported` or
`dma_can_access_psram`), a key-value cfg name (e.g. `interrupt_controller`), or a chip name
(e.g. `esp32`).

Prefer a capability cfg flag over an explicit chip list: it describes *why* a chip is supported and
automatically picks up new chips that gain the capability. Only fall back to chip names when no cfg
flag captures the requirement.

```
//% CHIP_FILTER: wifi_driver_supported
```

Symbols can be combined with the logical operators `&&`, `||`, `!` and parentheses; an operator is
required between symbols (`foo bar` is invalid, write `foo && bar`). Use `!` to exclude a chip that is
otherwise capable but incompatible with the test/example, and `||` to list specific chips only when a
capability flag does not exist:

```
//% CHIP_FILTER: spi_slave_supports_dma && !esp32
//% CHIP_FILTER: lp_core || ulp_riscv_core
//% CHIP_FILTER: esp32c6 || esp32h2
```

Some cfg symbols carry a string value rather than being simply present or absent (for example,
`#[cfg(interrupt_controller = "clic")]`). These can be compared with `==` and `!=` using quoted
string literals:

```
//% CHIP_FILTER: riscv && interrupt_controller != "clic"
//% CHIP_FILTER: interrupt_controller == "plic"
```

Chips that do not define a key-value symbol are treated as having an empty string value.

The expression is evaluated with [`somni`](https://crates.io/crates/somni-expr). `xtask` turns each
boolean cfg symbol into a `true`/`false` variable and each key-value cfg symbol into a string
variable, then evaluates the expression per chip. If a symbol does not exist, it causes an
evaluation error.

This key is a filter. If a named configuration contains an expression, the named line overwrites the
unnamed line for that configuration. If multiple lines specify the same configuration, the latter one
overwrites the earlier one. This can be used to build different chips with different features:

```
//% CHIP_FILTER: esp32c3 || esp32c6
//% CHIP_FILTER(xtensa): esp32s3
//% FEATURES(riscv):
//% FEATURES(xtensa): psram
```

Here we need to specify an empty `FEATURES(riscv)` otherwise the xtask would only create the
`xtensa` configuration, ignoring the other chips.

### `//% TAG`

Used to sort examples, when running `run-example` without naming a specific example.

This key is a filter. If a named configuration contains a tag, the named line overwrites
the unnamed line for that configuration. If multiple lines specify the same configuration, the
latter one overwrites the earlier one. In general, you probably don't want to use `//% TAG(config)`.

### `//% FEATURES`

A space-separated list of cargo features that will be enabled automatically when
building the test or example. If you need to specify a feature of a dependency,
you can use the `crate-name/feature-name` format.

This key is additive. The unnamed list is added to named lists, and multiple lists with the
same name are merged.

`FEATURES-IF(expr)` adds those features on every existing configuration, only for chips
matching `expr` (the same syntax as `CHIP_FILTER`), and never creates a binary:

```
//% FEATURES-IF(esp32s3): psram
```

### `//% ENV`

Environmental variables to be set, when building the test or example. This is
mainly intended, but not limited to setting esp-config configuration.

One environment variable is specified in a single line. The name and value are separated by `=`.

```
//% ENV(generic_queue): ESP_HAL_EMBASSY_CONFIG_TIMER_QUEUE = generic
//% ENV(generic_queue): ESP_HAL_EMBASSY_CONFIG_GENERIC_QUEUE_SIZE = 16
```

This key is additive. The unnamed list is added to named lists, and multiple lists with the
same name are merged.

`ENV(name)` creates that configuration if it does not exist. `ENV-IF(expr)` sets one
variable on every existing configuration, only for chips matching `expr` (the same syntax
as `CHIP_FILTER`), and never creates a binary. Other env vars are left as they are. If that
variable was already set, this line replaces it for those chips:

```
//% ENV-IF(esp32s3): ESP_HAL_CONFIG_DATA_CACHE_SIZE=32KB
//% ENV-IF(psram_driver_supported && !soc_has_flash): ESP_ALLOC_CONFIG_HEAP_ALGORITHM=LLFF
```

### `//% CARGO-CONFIG`

The value of this key will be passed as a `--config` argument to `cargo`. Any amount
of configuration can be specified this way.

```
//% CARGO-CONFIG: target.'cfg(target_arch = "riscv32")'.rustflags = [ "-Z", "stack-protector=all" ]
//% CARGO-CONFIG: target.'cfg(target_arch = "xtensa")'.rustflags = [ "-Z", "stack-protector=all" ]
```

This key is additive. The unnamed list is added to named lists, and multiple lists with the
same name are merged.

### `//% DEFAULT-FEATURES`

Set to `false` to build with `--no-default-features`. This disables only the default features
of the package that contains the test or example, not the default features of its dependencies.

```
//% DEFAULT-FEATURES: false
```

### `//% SERIAL-TEST`

Set to `true` to run a HIL test with espflash over UART instead of probe-rs, and to enable the
`serial-test` feature of `hil-test`. See [Serial tests](../hil-test/README.md#serial-tests).

```
//% SERIAL-TEST: true
```

### Working with multiple metadata configurations

Processing a file will create one configuration, or however many names (that is, the list of
different parenthesized words next to the metadata key) the xtask encounters.

For example, the following list creates two configurations (`single_integrated` and
`multiple_integrated`). Both configurations will be compiled for all listed chips, with the
`unstable` and `embassy` features enabled. One will select the `single-integrated` timer queue
option, while the other will select `multiple-integrated`.

```
// This is a hypothetical "embassy_test.rs"
//% CHIP_FILTER: esp32 || esp32c2 || esp32c3 || esp32c6 || esp32h2 || esp32s2 || esp32s3
//% FEATURES: unstable embassy
//% ENV(single_integrated):   ESP_HAL_EMBASSY_CONFIG_TIMER_QUEUE = single-integrated
//% ENV(multiple_integrated): ESP_HAL_EMBASSY_CONFIG_TIMER_QUEUE = multiple-integrated
```

You can specify a test or example by file, or by configuration. If the
parameters match multiple files, they will be built or executed in succession.

For example, running `cargo xtask test esp32 embassy_test` will run both
`embassy_test_single_integrated` and `embassy_test_multiple_integrated`, but you can also
run `cargo xtask test esp32 embassy_test_multiple_integrated` to select only one.

To run only some test cases of a binary, add a filter as `binary::filter`. For example,
`cargo xtask test esp32 gpio::pad_hold` runs the test cases of `gpio` whose name contains
`pad_hold`.

In this example, running the `cargo xtask build tests esp32 embassy_test` command creates an
`embassy_test_single_integrated` and an `embassy_test_multiple_integrated` binary.

## MCP server

The xtask includes an [MCP](https://modelcontextprotocol.io/) server that exposes xtask commands as tools for AI agents. It runs over stdio and is built with the `mcp` cargo feature.

### Claude Code

Create `.mcp.json` in the repository root (it is gitignored):

```json
{
  "mcpServers": {
    "esp-hal-xtask": {
      "command": "cargo",
      "args": ["xmcp"]
    }
  }
}
```

### VS Code (GitHub Copilot / Copilot Chat)

Add to `.vscode/mcp.json` (create if it doesn't exist):

```json
{
  "servers": {
    "esp-hal-xtask": {
      "command": "cargo",
      "args": ["xmcp"]
    }
  }
}
```

### Zed

Add to Zed's settings (`settings.json`):

```json
{
  "context_servers": {
    "esp-hal-xtask": {
      "command": {
        "path": "cargo",
        "args": ["xmcp"]
      }
    }
  }
}
```

### Gemini Code Assist (CLI)

Run with `--mcp-server` flag:

```bash
gemini --mcp-server="cargo xmcp"
```

Or add to `~/.gemini/settings.json`:

```json
{
  "mcpServers": {
    "esp-hal-xtask": {
      "command": "cargo",
      "args": ["xmcp"]
    }
  }
}
```

### Other MCP clients

The server is a standard stdio MCP server. Launch it with:

```bash
cargo xmcp
```

Point any MCP-compatible client at this command.

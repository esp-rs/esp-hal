# Compile Tests

The projects here are using fixed versions and are meant to make sure that an upcoming release won't break existing code.

The `hal` project's pins track the current lines and are rewritten when those
crates are released. Frozen `ble_*` / `wifi_*` projects stay on the minor they
were snapshotted at; bump those by hand when you want a new frozen line.

A frozen project whose esp-hal line no longer builds with the current Xtensa
compiler pins an older one with `[package.metadata.espressif] xtensa-toolchain`.
xtask builds its Xtensa chips with the `esp-<version>` toolchain, which the
pre-release workflow installs with espup. Locally, install it with
`espup install --toolchain-version <version> --name esp-<version>`.

Make sure to never check-in `Cargo.lock` files here.

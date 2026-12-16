# Contributing to snes-apu

This crate is a clean-room, `#![no_std]`, zero-dependency, MIT-licensed Rust
implementation of the SNES Sony S-SMP (SPC700) and S-DSP audio subsystem.

## Clean-room policy

All behavior must be derived from public hardware documentation (Sony SPC700
manuals, Anomie's S-DSP and SPC700 hardware docs, Martin Korth's fullsnes
hardware reference) or independent black-box hardware/test measurements. Do not
copy code or proprietary IPL ROM bytes from other emulators or copyrighted
dumps.

## Local checks

Run these before opening a pull request:

```sh
cargo fmt --all --check
cargo clippy --locked --offline --all-targets -- -D warnings
cargo test --locked --offline --all-targets
cargo test --locked --offline --doc
RUSTDOCFLAGS="-D warnings" cargo doc --locked --offline --no-deps
cargo check --locked --offline --lib --target thumbv7em-none-eabihf
```

# Repository Guidance for Agents

## Decision-making principles

- **Long-term code maintainability is the priority.** When choosing between options, prefer the design that is easiest to understand, modify, and verify over months of development — even if it requires a larger one-time refactor.
- **No backward compatibility is required.** APIs, wire formats, module layouts, crate boundaries, and artifact names may all be changed freely. Do not preserve deprecated interfaces, aliases, or compatibility shims solely for compatibility's sake. Remove dead code rather than keeping it "just in case".
- **Prefer a single source of truth.** Eliminate duplicated logic between the firmware and simulator. Code that computes the same result in two places should be unified so that simulation validates the exact code path that runs on hardware.
- **Prefer well-maintained existing implementations over building from scratch.** Before writing custom libraries, runtimes, codecs, or algorithms from scratch, check for mature, well-maintained crates or upstream implementations that satisfy `#![no_std]`, zero-heap, and target requirements. Only build custom code when no suitable maintained option exists or the overhead/dependencies are genuinely unjustified.

## Architecture context

- This repository is a pure-Rust humanoid robot control workstation + firmware monorepo ("Rocky Studio") for a 1/4-scale Dummy 13-derived humanoid ("Rocky Mk1").
- The real-time control kernel (`crates/rk-control::DirectServoKernel`) is `no_std`, `f32`-only, deterministic, and is the single most important piece of code. Keep it hardware-agnostic.
- Host crates: `rk-proto` (wire), `rk-control` (kernel), `rk-model` (URDF/action studio), `rk-sim` (software simulation), `rk-link` (transport), `rk-viewport` (3D), `rk-ui` (egui app), `rk-mcp` (MCP server).
- Firmware lives in a separate Cargo workspace under `firmware-humanoid/`: `rk-fw-core` (shared control application), `rk-esp32s3` (ESP32-S3 Xtensa LX7), and `rk-esp32p4` (ESP32-P4 RISC-V).
- The MCU firmware is a pure Embassy application (no copper-rs). The simulator is a software-only twin: a fixed-dt synchronous harness that reuses the shared control code, with a physics plant and in-memory transport as I/O backends.
- Determinism, fixed 200 Hz ticks, `f32` numeric parity, and replay verification are core requirements. Avoid introducing nondeterministic runtime timing into the replay-verified control path.
- No camera at runtime. Available sensing: joint position + velocity + current (SimpleFOC over I3C on v1, custom current loop on N20) and a 3-axis IMU (LSM6DSV16X primary on v1). Contact is inferred from motor current + IMU, not dedicated foot sensors.
- No runtime host PC and no vision. The PC is used **offline only** for training, optimization, and tooling.

## Conventions

- Use OpenSpec for planning non-trivial changes (propose → apply → sync/archive).
- Delegate independent work (including full OpenSpec change implementation, verification, and sync/archival) to subagents with clear file ownership; no concurrent edits to the same file.
- Verify with `cargo test` across host crates and `cargo test --manifest-path firmware-humanoid/Cargo.toml -p rk-fw-core` before declaring work complete.
- Keep changes focused and justify new dependencies clearly (preferring well-maintained crates over reimplementing non-trivial functionality from scratch).
- Always use the ask tool (`ask_question`) for open questions and to clarify doubts.
- Use professional and concise language in documentation and responses; avoid promotional and marketing style.
- **UI icons:** Never use Unicode text characters/glyphs (e.g. `☰`, `⇄`, `✕`, `«`) as UI icons — they render as missing rectangles (`▯`) on Android's bundled font. Always use vector icons from the icon pack (`theme::paint_*_icon` or proper icon assets).

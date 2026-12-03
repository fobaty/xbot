# AGENTS.md — xbot

> Project-local layer. Global rules live in [`~/dev/global/AGENTS.md`](../global/AGENTS.md) and are loaded automatically in every OpenCode session through `~/.config/opencode/AGENTS.md`. Where both apply, global rules take precedence.

## 1. Global rules (always in effect)

- Engineering governance, token economy, execution pipeline, git discipline, and quality gates: `~/dev/global/AGENTS.md`.
- Skills: `~/dev/global/skills`; custom agents: `~/dev/global/agents`; commands: `~/dev/global/commands`.
- Do not duplicate global rules here. Add only project-specific facts below.

## 2. Project scope containment (absolute)

- This directory is the only workspace. Never read, write, edit, create, move, or delete files outside it, and never `cd` or run commands against external paths.
- Resolve every target path (expand `~`, `..`, symlinks) before a filesystem or shell call; if it escapes this directory, stop and ask the user.
- Never inspect or modify sibling projects under `~/dev/`. Open a separate session for another project.
- Global reference files are read-only context. Any external access requires explicit user approval (`external_directory` permission is `ask`).
- Subagents inherit this boundary.

## 3. Language and documentation

- All first-party code is Rust 2021. The only exception is the temporary pinned third-party C firmware for the STM32F103.
- English only in code comments, doc comments, commit messages and docs.

## 4. Project facts

- Mission: self-balancing two-wheeled robot built from a stock hoverboard.
- Authority: the Pico 2 W owns balance and safety; arming comes from the console (`ARM` heartbeat) or the RC transmitter (option, later); the mission computer only proposes setpoints.
- Single source of truth: `docs/wiring.md` (pins/cables), `robot.toml` (numbers), `docs/protocol.md` (wire bytes), `docs/hardware.md` (inventory).
- Pin and cable facts in `docs/wiring.md` describe the assembled robot; no separate verification status is tracked.
- Host workspace: `cargo fmt --all -- --check`, `cargo check --workspace --all-targets`, `cargo test --workspace`, `cargo clippy --workspace --all-targets -- -D warnings`.
- No `git push`, publish, deploy or powered hardware run without explicit user approval. Bench work starts with wheels lifted and the kill switch reachable.
- No `archive/`, no nested `.git`, no `target/` in git, no duplicated firmware variants.
- No placeholder stubs presented as implemented: implement a layer completely with tests, or do not create it yet.

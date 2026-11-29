# ADR 0001 — Rust 2021 and English-only project text

- Status: Accepted
- Date: 2026-11-29

## Context

A clean rewrite starts from an empty repository. jbot had accumulated
contradictory documents and mixed-language notes.

## Decision

All first-party code uses Rust, edition 2021. The only exception is the
temporary pinned third-party C firmware for the STM32F103. All code comments,
doc comments, commit messages and documentation are written in English.

## Consequences

Tooling and reviews assume a single language and a single edition. Any future
non-Rust first-party component requires a new ADR.

# ADR 0002 — One authoritative file per fact

- Status: Accepted
- Date: 2026-11-29

## Context

The reference project contained conflicting baud rates and pin numbers across
several documents, which made hardware bring-up ambiguous.

## Decision

`docs/wiring.md` owns every pin and cable. `robot.toml` owns every tunable
number. `docs/protocol.md` owns every byte on the wire. `docs/hardware.md` owns
inventory identity and specifications. Other documents cross-reference these
owners instead of copying values.

## Consequences

A diff to a fact happens in one place. A contradiction is a review failure.

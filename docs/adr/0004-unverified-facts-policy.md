# ADR 0004 — Explicit status for unverified hardware facts

- Status: Accepted
- Date: 2026-11-29

## Context

No multimeter measurement or powered run has been performed in this repository.
Recording inherited facts as measured would be false, while omitting them would
leave the project without a candidate pin map.

## Decision

Freeze the hardware facts from the brief as the single candidate truth and mark
each one `UNVERIFIED — bench check required`. A row becomes `VERIFIED` only
after a physical measurement is logged with date and instrument. No powered
run or arming occurs before the verification checklist is complete.

## Consequences

Every document is honest about evidence. Reviewers can see exactly what is
still owed to the bench.

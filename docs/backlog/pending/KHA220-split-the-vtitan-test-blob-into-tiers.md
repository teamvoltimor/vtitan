---
title: Split the vtitan test blob into tiers
priority: p2
section: vtitan
topics:
    - testing
---

The Go tests are one blob: 237 `_test.go` files, only 22 carrying `//go:build` tags; the Python side
has 18451 `def test` functions across 575 files. The only task is `test:capped` — no unit/integration split and
no fast lane, so the whole suite runs on every check.

Goal: default lane fast; integration/slow opt-in via Go build tags and pytest markers.

Follow go-architect §9 and test-designer §2/§12; estate examples: ralvadocket (`//go:build integration`),
tiaportal (`test:short`/`test:integration`), openhands-plc (marker tiers).

Steps:
1. Go: tag the container/DB/network-backed tests `//go:build integration`; add `test:integration`; keep the
   default lane fast.
2. Python: register markers (`slow`, `integration`) in pyproject; default pytest excludes them; cap workers
   (`-n ${TEST_WORKERS:-2}`, never `-n auto`).
3. Keep e2e few and journey-based (test-designer §6).

Gate: `task check` green; default lane measurably faster than the current blob.

---
title: Split the vtitan test blob into tiers
priority: p2
section: vtitan
topics:
    - testing
---

The Go tests are one blob: 237 `_test.go` files, only 22 carrying `//go:build` tags; the Python side carries
~18.4k `def test` functions (623 files contain them). The test tasks (`test`) run everything — no
unit/integration split and no fast lane.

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

## Done 2026-12-18 — lane added; the blob premise was stale (9fc5e726)

Measured at pickup, the suite was already tiered:

- Go: 226 `_test.go` files, 21 tagged (7 `linux`, 6 `hw`, 3 `integration`,
  3 `hw && hwinteractive`, 1 `hw && hwinteractive && linux`, 1 `!race`); the default
  `go test ./...` lane excludes them and runs in 22.7s. The 3 `integration` files are
  the sim parity tests (Go runner vs the Python simulator); the Python side
  self-skips without `VTITAN_SIM_PYTHON`, the obstacles-corpus test skips without its
  gitignored corpus, the native side always runs.
- Python: 94 test files (1474 `def test`), tiered by directory: `tests/unit` 73,
  `tests/ros2` 15 (self-skip without `rclpy`), `tests/hardware` 5 with the `hardware`
  marker auto-applied by `tests/hardware/conftest.py`. `robot:test` already has
  `fast`/`unit`/`all`/`slow`/subsystem scopes; pytest.ini caps workers at
  `-n 6 --dist loadscope` (comment: `-n 8+` crashes xdist on Windows), so the item's
  `-n 2` suggestion would sit below the confirmed ceiling. No Python test warranted
  an `integration` marker, so none was registered.

Change: `go:test:integration` (`go test -tags integration ./...`) in src/go plus its
`goExclusions` entry — the vt anti-drift contract requires every curated-domain task
to be spec'd or excluded, and an opt-in heavy lane is not a quick-check flow.
Measured: the tagged package passes in 0.4s under the lane.

Pre-existing local-only reds found while measuring (identical on a stashed clean
tree; CI stays green because the bag dir is gitignored and `task` is absent on CI,
so both skip there):

1. `internal/vtcli`: `TestSpecTasksExist` (6) and `TestCuratedDomainsCovered` (12)
   fail because the spec references task *aliases* (`simgen:align`,
   `auto-annotator:db:migrate:status`, ...) while `checkSpecTasksExist` and
   `checkCuratedCoverage` match canonical names only — `KnownTask` in the same
   package is already alias-aware. Fix: resolve `TaskInfo.Aliases` in both checkers.
   Latent because the CI workflow is `workflow_dispatch` only.
2. `test/bagreplay` `TestParity_NavigatorVsBag`: `FindBagFile` globs `*.mcap` only;
   the bag here is `run_20260829_140424_0.mcap.zst` (zstd). The dir-exists skip guard
   passes (the dir exists), so the test hard-fails instead of skipping. Clean
   checkouts skip as documented.
3. Local `golangci-lint` 2.16.0 (CI pins v2.13.2) flags G301 at
   `internal/vtcli/recent.go:57` — `recentDirPerm = 0o755` and gosec's `includes`
   enables G301 deliberately. Pre-existing; not touched here.

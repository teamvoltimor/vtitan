---
title: The auto-annotator module path does not match its directory and carries a hyphen
priority: p3
section: vtitan
topics:
    - vtitan
---
`other/apps/auto-annotator/api` declares `module github.com/teamvoltimor/vtitan/auto-annotator/api`: the path drops
`other/apps/` and the last segments carry a hyphen. Every other module mirrors its directory
(`vtitan/src/go`, `vtitan/apps/backend`), so an import tells you where the code lives — this one does not, and
`auto-annotator` is a name no package clause can carry.

Target: the directory and the module path agree and the path has no hyphen — `other/apps/autoannotator` declaring
`github.com/teamvoltimor/vtitan/apps/autoannotator`, matching `apps/backend`.

The hyphenated `cmd/` directories in this repository are not part of it: `bench-harness`, `capture-node`,
`foxglove-bridge`, `imu-node`, `lidar-node`, `motor-node`, `pi-zero`, `sim-runner`, `state-machine`,
`telemetry-node` and the rest are `package main`, never imported.

Exit: one directory move, the module path, the imports and any `go.work`/tooling path updated together; `go build
./...` and `go test ./...` green; the docs that name `auto-annotator` follow. Do it while the module still has one
importer.

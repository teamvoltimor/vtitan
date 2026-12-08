---
title: Move the Go modules off `github.com/ralvarezdev/*` to `go.ralva.dev`
priority: p2
section: vtitan
topics:
    - go-module-host
    - go
---
`src/go/go.mod` still has 6 requires on the old GitHub path, and `other/apps/auto-annotator/api/go.mod` and `other/apps/backend/go.mod` have 2 each. `corekit`, `grpckit`, `resilience`, `svckit`, `termkit` and `tick` are the libraries named for this repo in the 2026-11-07 move; the vanity Worker serves them on `go.ralva.dev`.

Per module: point the `require` at the first `go.ralva.dev` tag, rewrite the imports, `go mod tidy`, then `go build ./... && go vet ./...`.

Was `ralvaskills#m7qa2x`, split here; the `uns-platform` half lives in that repo's backlog.

---
title: 'Lock down Gin trusted proxies, add http.Server timeouts, bound SQLite pool, and bump Go 1.16 module'
priority: p1
section: vtitan
topics:
    - go-hardening
---

Source: cross-org Go production audit (2026-12-25).

Items to address in `vtitan`:
- **Gin trusted proxies & mode**: `other/apps/auto-annotator/api/internal/http/handlers/router.go:14` and `other/apps/backend/internal/edge/router.go:60` create `gin.New()` without `SetTrustedProxies`. Also ensure `gin.SetMode(gin.ReleaseMode)` is called for every entrypoint using `auto-annotator`'s router (`cmd/api/main.go:74` already sets it).
- **`http.Server` timeouts**: `src/go/cmd/foxglovebridge/main.go:98` is missing `ReadHeaderTimeout`, `ReadTimeout`, `WriteTimeout`, and `IdleTimeout`; `other/apps/auto-annotator/api/cmd/api/main.go:79` and `other/apps/backend/cmd/server/main.go:115` are missing `ReadTimeout`, `WriteTimeout`, and `IdleTimeout`.
- **SQLite pool**: `other/apps/auto-annotator/api/domain/store/store.go:36` calls `sql.Open("sqlite", dsn)` without explicit pool bounds (unlike `backend/domain/session/sqlite/recorder.go:69`).
- **Go version**: One module still declares `go 1.16` (alongside `1.27.1`). Bump/retire legacy module when convenient.

Round-2 additions (2026-12-25):
- **WebSocket Origin check (CSWSH)**: `other/apps/backend/internal/edge/ws.go:30` sets `coder/websocket.AcceptOptions{InsecureSkipVerify: true}` (CORS middleware does not protect WebSocket upgrades). Replace with explicit `OriginPatterns`.
- **SQLite**: Consider adopting `go.ralva.dev/lib/db/sqlite` in `other/apps/auto-annotator/api/domain/store/store.go:36`.
- **Request body limits**: Add `MaxBytesHandler` / `bodylimit` on HTTP handlers.
- **Modernization**: Migrate `src/go/internal/simgen/generate/{randomize,generator}.go` from `math/rand` v1 to `math/rand/v2`.

Progress (2026-12-25):
- Done:
  - Replaced `InsecureSkipVerify: true` with `OriginPatterns` (`TELEMETRY_WS_ORIGIN_PATTERNS`, same-origin default) in `other/apps/backend/internal/edge/ws.go` + `internal/config/config.go`.
  - Called `SetTrustedProxies(nil)` in `other/apps/backend/internal/edge/router.go` and `other/apps/auto-annotator/api/internal/http/handlers/router.go`.
  - Added `ReadTimeout`/`IdleTimeout` (with `WriteTimeout: 0` comment for WebSockets) in `backend/cmd/server/main.go` and `src/go/cmd/foxglovebridge/main.go`, and `ReadTimeout`/`WriteTimeout`/`IdleTimeout` in `auto-annotator/api/cmd/api/main.go`.
  - Bounded SQLite pool (`1`/`1`) in `auto-annotator/api/domain/store/store.go`.
  - Migrated `src/go/internal/simgen/generate/{randomize,generator,parking_test}.go` from `math/rand` v1 to `math/rand/v2`.
- Verified: The only `go 1.16` `go.mod` is the vendored Hugo theme (`other/apps/hugo-docs/themes/hugo-book/go.mod`).
- Remaining: Optional `MaxBytesHandler`/`bodylimit` and `go.ralva.dev/lib/db/sqlite` adoption.

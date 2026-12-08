---
title: Keep generated sqlc and protobuf models in gen packages, not db/ and pb/ beside hand-written code
priority: p3
section: vtitan
topics:
    - generated-code
    - sqlc
    - protobuf
---
Generated models are mixed into hand-written packages, and one generated package also holds hand-written code:

- `other/apps/auto-annotator/api/db` — sqlc output plus hand-written `migrate.go`, `migrations/`, `queries/`
- `other/apps/backend/domain/session/sqlite/db` — sqlc output
- `src/go/internal/schema/pb/**/*.pb.go` and `other/apps/auto-annotator/api/domain/compute/grpc/pb/autoannotator/v1/*.pb.go` — protobuf stubs in `pb/`, not `gen/`

`pb/` is a recognised convention but this repo already generates into `gen` (`other/apps/backend/gen`, `src/python/src/gen`), so the two names split the rule. Pick `gen` (or keep `pb` everywhere) and move `migrate.go` out of the generated `db` package so a regenerate cannot overwrite it.

Done when: generated files all live under `gen`, no hand-written file sits in a generated package, and the regen tasks reproduce the tree.

---
title: Rename the Taskfile tasks to the estate names
priority: p3
section: vtitan
topics:
    - tooling
---
A comparison of every active Taskfile on 2026-11-29 found 20 task name(s) here that differ from the estate's Taskfile names: module before verb (repo-tooling-architect `TASKFILE.md` §1) and one word per concept (§2, §3), with two estate choices of 2026-11-29 that override the skill's tables: `web` for the frontend (not `frontend` or `ui`) and `gen` for code generation (not `generate`):

- `auto-annotator:openapi:generate:all` → `auto-annotator:openapi:gen:all`
- `auto-annotator:openapi:generate:backend` → `auto-annotator:openapi:gen:backend`
- `auto-annotator:openapi:generate:frontend` → `auto-annotator:openapi:gen:frontend`
- `auto-annotator:proto:generate` → `auto-annotator:proto:gen`
- `auto-annotator:proto:generate:go` → `auto-annotator:proto:gen:go`
- `auto-annotator:proto:generate:py` → `auto-annotator:proto:gen:py`
- `auto-annotator:sqlc:generate` → `auto-annotator:sqlc:gen`
- `backend:openapi:generate` → `backend:openapi:gen`
- `frontend:api:generate` → `web:api:gen`
- `frontend:build` → `web:build`
- `frontend:dev` → `web:dev`
- `frontend:docker:build` → `web:docker:build`
- `frontend:docker:run` → `web:docker:run`
- `frontend:install` → `web:install`
- `frontend:lint` → `web:lint`
- `frontend:preview` → `web:preview`
- `frontend:typecheck` → `web:typecheck`
- `generate:robot-command-client` → `gen:robot-command-client`
- `hailo:format` → `hailo:fmt`
- `workflow:generate` → `workflow:gen`

Keep each old name one cycle as an alias with `desc: "Deprecated - use <new>"` (TASKFILE.md §7), and update every caller: CI workflows, `ci:local`, other tasks' `task:` calls, README, AGENTS.md and docs.

**Done:** `task --list-all` shows the new names, the old ones only as deprecated aliases, and `git grep` finds no caller of an old name.

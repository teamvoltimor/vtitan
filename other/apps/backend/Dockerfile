# syntax=docker/dockerfile:1
# One image for the telemetry app: the Go backend embeds and serves the built frontend.
FROM node:22.24.0-alpine@sha256:83d923b3c7447fd998cbada9d918d67f64efc7375a104f4ce681f0e8cd496400 AS web
WORKDIR /src/frontend
RUN corepack enable pnpm
# pnpm-workspace.yaml holds the allowBuilds approval for esbuild's postinstall script.
COPY frontend/package.json frontend/pnpm-lock.yaml frontend/pnpm-workspace.yaml ./
RUN --mount=type=cache,target=/root/.pnpm-store \
    pnpm install --frozen-lockfile
COPY frontend/ .
# Same-origin API calls in production; an empty base makes the SPA use relative paths.
ARG VITE_TELEMETRY_BASE=
ENV VITE_TELEMETRY_BASE=${VITE_TELEMETRY_BASE}
RUN pnpm run build

FROM golang:1.27.5-alpine@sha256:e721a25341dede69b3663852da9a94e5e0fba7441ec4408b562b50aff5a41523 AS backend
WORKDIR /src
COPY backend/go.mod backend/go.sum ./
RUN --mount=type=cache,target=/go/pkg/mod \
    go mod download
COPY backend/ .
COPY --from=web /src/frontend/dist ./internal/webui/dist
RUN --mount=type=cache,target=/go/pkg/mod \
    --mount=type=cache,target=/root/.cache/go-build \
    CGO_ENABLED=0 GOOS=linux go build -o /out/server ./cmd/server

FROM alpine:3.25.1@sha256:d9cf96350ec9866cddd85dd2e5aabdde338cd3171de5cac73f2d3f02f3eb21e6
RUN apk add --no-cache ca-certificates \
 && addgroup -g 10001 app && adduser -D -u 10001 -G app app \
 && mkdir -p /data && chown app:app /data
WORKDIR /app
COPY --from=backend /out/server /app/server
ENV TELEMETRY_HTTP_ADDR=:8080 TELEMETRY_GRPC_ADDR=:9010 \
    TELEMETRY_DB_PATH=/data/sessions.db TELEMETRY_SESSIONS_DIR=/data/sessions
USER app
EXPOSE 8080 9010
VOLUME /data
HEALTHCHECK --interval=10s --timeout=5s --retries=5 --start-period=5s \
  CMD wget --spider -q http://localhost:8080/ || exit 1
CMD ["/app/server"]

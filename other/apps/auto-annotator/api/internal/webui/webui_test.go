package webui

import (
	"context"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"
	"testing/fstest"

	"github.com/gin-gonic/gin"
)

// spa is a stand-in for the built SPA: the handler is exercised over this filesystem so
// the tests do not depend on `task web:embed` having run (the embedded tree only holds
// .gitkeep until then).
func spa() fstest.MapFS {
	return fstest.MapFS{
		"index.html":    {Data: []byte("<!doctype html><title>auto-annotator</title>")},
		"assets/app.js": {Data: []byte(strings.Repeat("console.log('bundle');", 200))},
		"favicon.svg":   {Data: []byte("<svg/>")},
	}
}

// newEngine mirrors how the server installs the handler: the SPA sits behind NoRoute,
// with one API route registered so the precedence is exercised too.
func newEngine() *gin.Engine {
	gin.SetMode(gin.TestMode)
	engine := gin.New()
	engine.GET("/api/v1/gallery", func(c *gin.Context) { c.String(http.StatusOK, "api") })
	engine.NoRoute(newHandler(spa()))

	return engine
}

// do issues a request and returns the recorder.
func do(engine *gin.Engine, method, target, acceptEncoding string) *httptest.ResponseRecorder {
	req := httptest.NewRequestWithContext(context.Background(), method, target, http.NoBody)
	if acceptEncoding != "" {
		req.Header.Set("Accept-Encoding", acceptEncoding)
	}
	rec := httptest.NewRecorder()
	engine.ServeHTTP(rec, req)

	return rec
}

func TestRootServesIndex(t *testing.T) {
	t.Parallel()

	rec := do(newEngine(), http.MethodGet, "/", "")
	if rec.Code != http.StatusOK {
		t.Fatalf("GET / = %d, want 200", rec.Code)
	}
	if ct := rec.Header().Get("Content-Type"); !strings.HasPrefix(ct, "text/html") {
		t.Fatalf("GET / content-type = %q, want text/html", ct)
	}
	if cc := rec.Header().Get("Cache-Control"); cc != cacheIndex {
		t.Fatalf("GET / cache-control = %q, want %q", cc, cacheIndex)
	}
}

func TestClientRouteFallsBackToIndex(t *testing.T) {
	t.Parallel()

	rec := do(newEngine(), http.MethodGet, "/runs/42/tasks", "")
	if rec.Code != http.StatusOK {
		t.Fatalf("client route = %d, want 200", rec.Code)
	}
	if ct := rec.Header().Get("Content-Type"); !strings.HasPrefix(ct, "text/html") {
		t.Fatalf("client route content-type = %q, want text/html", ct)
	}
}

func TestAssetIsServedImmutable(t *testing.T) {
	t.Parallel()

	rec := do(newEngine(), http.MethodGet, "/assets/app.js", "")
	if rec.Code != http.StatusOK {
		t.Fatalf("GET /assets/app.js = %d, want 200", rec.Code)
	}
	if cc := rec.Header().Get("Cache-Control"); cc != cacheAssets {
		t.Fatalf("asset cache-control = %q, want %q", cc, cacheAssets)
	}
	if ct := rec.Header().Get("Content-Type"); !strings.HasPrefix(ct, "text/javascript") {
		t.Fatalf("asset content-type = %q, want text/javascript", ct)
	}
}

func TestAPIWinsAndUnknownAPIPathIs404(t *testing.T) {
	t.Parallel()

	engine := newEngine()
	if rec := do(engine, http.MethodGet, "/api/v1/gallery", ""); rec.Body.String() != "api" {
		t.Fatalf("registered API route answered %q, want the handler", rec.Body.String())
	}
	if rec := do(engine, http.MethodGet, "/api/v1/nope", ""); rec.Code != http.StatusNotFound {
		t.Fatalf("unknown API path = %d, want 404 (never the SPA)", rec.Code)
	}
	if rec := do(engine, http.MethodGet, "/healthz", ""); rec.Code != http.StatusNotFound {
		t.Fatalf("health probe missing from fixture = %d, want 404 (never the SPA)", rec.Code)
	}
}

func TestNonGetIs404(t *testing.T) {
	t.Parallel()

	if rec := do(newEngine(), http.MethodPost, "/", ""); rec.Code != http.StatusNotFound {
		t.Fatalf("POST / = %d, want 404", rec.Code)
	}
}

func TestGzipServesCompressedBundle(t *testing.T) {
	t.Parallel()

	rec := do(newEngine(), http.MethodGet, "/assets/app.js", "gzip, deflate")
	if rec.Code != http.StatusOK {
		t.Fatalf("GET /assets/app.js with gzip = %d, want 200", rec.Code)
	}
	if enc := rec.Header().Get("Content-Encoding"); enc != "gzip" {
		t.Fatalf("Content-Encoding = %q, want gzip", enc)
	}
	if vary := rec.Header().Get("Vary"); vary != "Accept-Encoding" {
		t.Fatalf("Vary = %q, want Accept-Encoding", vary)
	}
}

func TestUnbuiltSPAAnswers503(t *testing.T) {
	t.Parallel()

	gin.SetMode(gin.TestMode)
	engine := gin.New()
	// Only .gitkeep, like a fresh clone before `task web:embed`.
	engine.NoRoute(newHandler(fstest.MapFS{".gitkeep": {Data: nil}}))
	rec := do(engine, http.MethodGet, "/", "")
	if rec.Code != http.StatusServiceUnavailable {
		t.Fatalf("unbuilt SPA = %d, want 503", rec.Code)
	}
	if !strings.Contains(rec.Body.String(), "build frontend/") {
		t.Fatalf("unbuilt SPA body = %q, want the build instruction", rec.Body.String())
	}
}

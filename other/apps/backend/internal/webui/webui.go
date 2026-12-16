// Package webui embeds the built telemetry SPA and serves it from the API process,
// so the backend is a single binary and container instead of a Go server plus an
// nginx sidecar.
//
// The Dockerfile builds other/apps/frontend and copies its dist into this package
// before go build. A checkout that has not built the SPA still compiles because the
// embed only needs the directory to exist, and answers 503 instead of a blank page.
package webui

import (
	"bytes"
	"compress/gzip"
	"embed"
	"io/fs"
	"net/http"
	"path"
	"strings"

	"github.com/gin-gonic/gin"
)

const (
	// distDir is the embedded directory name; both the copy step and the embed
	// pattern depend on it.
	distDir = "dist"
	// indexFile is the SPA entry point every client-side route falls back to.
	indexFile = "index.html"
	// assetsPrefix is where Vite writes hashed bundles; those are immutable.
	assetsPrefix = "/assets/"
	// reservedPrefixes are paths owned by the API or legacy clients; an unmatched
	// path under them is a real 404, never the SPA shell.
	reservedPrefixes = "/v1/ /api/ /openapi.yaml"
	// cacheAssets is a year of caching: the filename carries the content hash, so a
	// change produces a new name.
	cacheAssets = "public, max-age=31536000, immutable"
	// cacheIndex keeps index.html fresh, so a deploy is picked up on the next load.
	cacheIndex = "no-cache"
	// compressible lists the text types worth pre-compressing at startup; the bundle
	// is over a megabyte, and the gzip middleware only compresses JSON.
	compressible = ".js .css .html .svg .json .txt .map .webmanifest"
)

//go:embed all:dist
var embedded embed.FS

// distFS is the SPA subtree. fs.Sub cannot fail for a directory baked into the
// binary at build time; a nil here would mean the build itself is broken.
var distFS = mustSub(embedded, distDir)

// mustSub returns the sub-tree of an embedded filesystem or panics: the only way it
// can fail is a typo in the embed pattern, caught the first time the binary runs.
func mustSub(fsys embed.FS, dir string) fs.FS {
	sub, err := fs.Sub(fsys, dir)
	if err != nil {
		panic("webui: embedded " + dir + " is missing: " + err.Error())
	}

	return sub
}

// Handler serves the embedded SPA: a file when it exists, index.html for any other
// GET (the SPA's own router owns those paths), and 404 for anything else. It is
// installed with engine.NoRoute so the registered API routes always win.
func Handler() gin.HandlerFunc {
	return newHandler(distFS)
}

// newHandler is Handler over an arbitrary filesystem, so the tests do not need a built
// SPA: the embedded tree is empty until task web:embed runs.
func newHandler(fsys fs.FS) gin.HandlerFunc {
	files := http.FileServer(http.FS(fsys))
	// gzipped holds the pre-compressed text files, keyed by request path; compressing
	// once at startup beats compressing the same bundle on every request.
	gzipped := precompress(fsys)
	return func(c *gin.Context) {
		if c.Request.Method != http.MethodGet && c.Request.Method != http.MethodHead {
			c.Status(http.StatusNotFound)
			return
		}
		p := c.Request.URL.Path
		clean := path.Clean(strings.TrimPrefix(p, "/"))
		if clean == ".." || strings.HasPrefix(clean, "../") {
			c.Status(http.StatusNotFound)
			return
		}
		if info, err := fs.Stat(fsys, clean); err == nil && !info.IsDir() {
			c.Header("X-Content-Type-Options", "nosniff")
			serveFile(c, files, gzipped, "/"+clean)
			return
		}
		if reservedPath(p) {
			c.Status(http.StatusNotFound)
			return
		}
		c.Header("X-Content-Type-Options", "nosniff")
		serveIndex(c, fsys, gzipped)
	}
}

// reservedPath reports whether p is owned by the API or a legacy client route and
// must never receive the SPA shell.
func reservedPath(p string) bool {
	for prefix := range strings.FieldsSeq(reservedPrefixes) {
		base := strings.TrimSuffix(prefix, "/")
		if p == base || strings.HasPrefix(p, prefix) {
			return true
		}
	}
	return false
}

// serveFile answers an existing file with the cache policy its path earns, adding
// the gzipped form when the client accepts it.
func serveFile(c *gin.Context, files http.Handler, gzipped map[string][]byte, p string) {
	if strings.HasPrefix(p, assetsPrefix) {
		c.Header("Cache-Control", cacheAssets)
	} else {
		c.Header("Cache-Control", cacheIndex)
	}
	if body, ok := gzipped[p]; ok && acceptsGzip(c.GetHeader("Accept-Encoding")) {
		c.Header("Content-Encoding", "gzip")
		c.Header("Vary", "Accept-Encoding")
		c.Header("Content-Type", contentType(p))
		c.Data(http.StatusOK, contentType(p), body)

		return
	}
	files.ServeHTTP(c.Writer, c.Request)
}

// serveIndex answers a client-side route with index.html, or 503 when the SPA was
// never built into this binary.
func serveIndex(c *gin.Context, fsys fs.FS, gzipped map[string][]byte) {
	raw, err := fs.ReadFile(fsys, indexFile)
	if err != nil {
		c.String(
			http.StatusServiceUnavailable,
			"web UI not built: build frontend/ and rebuild the backend",
		)

		return
	}
	c.Header("Cache-Control", cacheIndex)
	c.Header("Content-Type", contentType(indexFile))
	// A small index.html compresses worse than it reads, so precompress may have
	// skipped it; the raw bytes are the fallback either way.
	if body, ok := gzipped["/"+indexFile]; ok && acceptsGzip(c.GetHeader("Accept-Encoding")) {
		c.Header("Content-Encoding", "gzip")
		c.Header("Vary", "Accept-Encoding")
		c.Data(http.StatusOK, contentType(indexFile), body)

		return
	}
	c.Data(http.StatusOK, contentType(indexFile), raw)
}

// precompress gzips every text file under dist once, keyed by its request path.
func precompress(fsys fs.FS) map[string][]byte {
	out := map[string][]byte{}
	exts := strings.Fields(compressible)
	//nolint:errcheck // a missing asset is not a startup failure
	_ = fs.WalkDir(fsys, ".", func(p string, d fs.DirEntry, err error) error {
		if err != nil || d.IsDir() {
			return nil //nolint:nilerr // a missing file is a missing asset, not a startup failure
		}
		if !hasExt(p, exts) {
			return nil
		}
		raw, readErr := fs.ReadFile(fsys, p)
		if readErr != nil {
			return nil //nolint:nilerr // same: skip the asset, keep the rest
		}
		var buf bytes.Buffer
		zw := gzip.NewWriter(&buf)
		if _, wErr := zw.Write(raw); wErr != nil {
			return nil //nolint:nilerr // a failed compression falls back to the raw file
		}
		if cErr := zw.Close(); cErr != nil {
			return nil //nolint:nilerr // same
		}
		if buf.Len() < len(raw) {
			out["/"+p] = buf.Bytes()
		}

		return nil
	})

	return out
}

// hasExt reports whether p ends with one of exts (".js", ".css", ...).
func hasExt(p string, exts []string) bool {
	for _, e := range exts {
		if strings.HasSuffix(p, e) {
			return true
		}
	}

	return false
}

// acceptsGzip mirrors the API's own middleware: a client that lists gzip, directly
// or through a wildcard, gets the compressed form.
func acceptsGzip(header string) bool {
	for part := range strings.SplitSeq(header, ",") {
		if strings.Contains(strings.ToLower(part), "gzip") {
			return true
		}
	}

	return false
}

// contentType maps the few extensions the SPA ships to their media type; anything
// else falls back to octet-stream, which a browser downloads rather than executes.
func contentType(p string) string {
	switch path.Ext(p) {
	case ".html":
		return "text/html; charset=utf-8"
	case ".js", ".mjs":
		return "text/javascript; charset=utf-8"
	case ".css":
		return "text/css; charset=utf-8"
	case ".json", ".map", ".webmanifest":
		return "application/json"
	case ".svg":
		return "image/svg+xml"
	case ".txt":
		return "text/plain; charset=utf-8"
	case ".png":
		return "image/png"
	case ".ico":
		return "image/x-icon"
	case ".woff2":
		return "font/woff2"
	default:
		return "application/octet-stream"
	}
}

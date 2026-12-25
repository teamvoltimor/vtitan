package handlers

import (
	"github.com/gin-gonic/gin"

	"github.com/teamvoltimor/vtitan/auto-annotator/api/internal/http/handlers/routes"
	"github.com/teamvoltimor/vtitan/auto-annotator/api/internal/http/middleware"
	"github.com/teamvoltimor/vtitan/auto-annotator/api/internal/webui"
)

// Router builds the Gin engine with middleware and all routes wired to their
// respective handler structs.
func (a *App) Router() *gin.Engine {
	r := gin.New()
	_ = r.SetTrustedProxies(nil)
	r.Use(
		middleware.RequestID(),
		middleware.Logger(),
		middleware.Recover(),
		middleware.CORS(a.cors),
	)

	r.GET(routes.Liveness, a.system.Liveness)
	r.GET(routes.Readiness, a.system.Readiness)
	r.GET(routes.Health, a.system.Readiness)

	v1 := r.Group(routes.APIv1)
	a.gallery.RegisterRoutes(v1)
	a.annotation.RegisterRoutes(v1)
	a.compute.RegisterRoutes(v1)
	a.system.RegisterRoutes(v1)

	r.NoRoute(webui.Handler())
	return r
}

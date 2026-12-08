---
title: Settle the $ref sibling fields oasdiff reports in the contracts
priority: p3
section: vtitan
topics:
    - openapi
    - contract
---
`oasdiff validate --fail-on WARN` reports five `extra-sibling-fields` warnings in `other/contracts/openapi/openapi.yaml` and the same five in `openapi.bundled.yaml`: `ConfigResponse`, `ErrorResponse`, `HealthResponse`, `RobotSnapshot`, `SessionResponse`, `TopicsSnapshot`, `Pose`, `Robot`, `RobotConfig`, `RobotStatus`, `Velocity`, `Annotation`, `Detection`, `DetectionFrame`, `PipelineStatus`, `ClearanceData`, `NavigationTuning`, `Route`, `Waypoint`, `EnvironmentConfig`, `Scenario`, `SimulationRun`.

In OpenAPI 3.0 a sibling next to `$ref` is ignored, so a description or constraint placed there never reaches the consumer; 3.1 allows it. Confirm which version the spec declares and either wrap the `$ref` in `allOf` or move the siblings into the referenced schema. Fix the source of the bundled copy too, not just the bundle.

Note: `other/apps/frontend/openapi-config.json` is a tool config file, not a spec. `oasdiff validate` reports two errors on it; ignore them.

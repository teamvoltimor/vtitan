---
title: Clear the required-with-default warnings in the auto-annotator spec
priority: p3
section: vtitan
topics:
    - openapi
    - contract
---
`oasdiff validate --fail-on WARN` reports four `required-with-default` warnings in `other/apps/auto-annotator/api/openapi.yaml`: `numAugmentations`, `epochs`, `batch` and `imgsz` are required and also carry a default, so the default can never apply.

Decide per field whether it is optional (drop it from `required`, keep the default) or required (drop the default), then re-run `oasdiff validate --fail-on WARN`.

---
title: Replace git subprocess calls in provenance, doc_audit and sweep_results with dulwich
priority: p3
section: vtitan
topics:
    - sdk
    - git
---
`src/python/scripts/common/provenance.py:26` (`rev-parse --short HEAD`, `status --porcelain`), `src/tools/doc_audit.py:57,118` and `src/tools/sweep_results.py:74` shell out to `git` for read-only metadata.

Action (requires a Python manifest): read it through `dulwich.repo.Repo`, or record why the CLI stays.

Done when: the three tools are in-process or carry a recorded reason.

---
title: "Draw the system architecture in `docs/diagrams`"
priority: p2
section: diagrams
topics:
    - diagrams
---

Audit 2026-12-27 (`~/Dev/active` diagram coverage): this repo has 17 diagram files elsewhere in the repo, 25 inline Mermaid blocks in the docs. There is no dedicated diagram tree — the whole-system view is
missing even where individual pieces are drawn inline.

Work:
- draw the system architecture in `docs/diagrams/`: the system architecture (context + container view) and the key flows the docs already describe; `.d2` for complex layouts, `.mmd`
  otherwise; commit each `.svg` and add `docs/diagrams/README.md`;
- keep inline Mermaid in doc pages inline (GitHub renders it natively) — this item is
  the missing whole-system view, not a move-everything job.
- add the `## Diagrams` rule to `docs/README.md` when the docs tree exists;
Done means: draw the system architecture exists in `docs/diagrams/` with committed renders, and the
README lists every diagram.

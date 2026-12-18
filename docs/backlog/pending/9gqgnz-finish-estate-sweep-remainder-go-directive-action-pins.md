---
title: Finish estate sweep remainder (go directive / action pins)
priority: p2
section: vtitan
topics:
    - tooling
    - sweep
---

## Landed 2026-12-18 (estate sweep, all GPG-signed, unpushed)
- GH Actions SHA pins: `c7ef756d`
- backlog item work: `d57d8824`, `bc81ead4`
- test-split item `g2tqx1` closed: `9fc5e726` (go:test:integration lane +
  goExclusions entry), `87e8aafc` (item moved to done; premise stale — suite
  already tiered, findings recorded in the item)

## Remaining (blocked / needs follow-up)
- GH Actions: 1 tag-pinned `uses:` lines remain (0 in dirty files):
  - .github/workflows/hugo-docs.yml: cloudflare/pages-action@v1
  - procedure: resolve tag via `gh api repos/<o>/<r>/commits/<tag> --jq .sha`, rewrite `uses: <sha> # <tag>`, skip files while dirty; common-ref resolutions in `~/Dev/major-sweep-2026-12-18/gha-sha-plan2.json`

Context: `~/Dev/major-sweep-2026-12-18/HANDOFF-PROMPT.md` + `state-2026-12-18.md`; estate-wide mise record: ralvaskills `ted26f`.

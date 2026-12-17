---
title: Create the NotebookLM source corpus and video overview
priority: p3
section: vtitan
topics:
    - docs
    - video
    - notebooklm
---
Build a grounded source corpus for Gemini Notebook (NotebookLM) with `notebook-source-writer`, then generate the video overview.

Planned corpus under `docs/learning/vtitan/`:
- `00-overview.md`: the WRO 2026 robot and the ideas worth a video.
- `01-robot-pipeline.md`: the robot's perception, control and actuation pipeline, and the vision/API pieces that support it.
- `PROMPTS.md`: upload order, video/audio prompts, study questions and verification checks.

Video ideas:
- "How our WRO robot works"

Acceptance: `scripts/check_corpus.py docs/learning/vtitan --repo .` passes, `PROMPTS.md` has video and audio prompts, and the generated video overview is reviewed for citations, grounded numbers and code references.
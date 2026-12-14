---
title: Offload YOLO training, auto-annotator batch inference, and QAT prep to Colab Pro+ GPUs
priority: p2
section: vtitan
topics:
    - colab
    - ml
    - hailo
---
`other/apps/auto-annotator/ml-service/` and `other/ml/hailo/` (`best.pt`, 640px, 2048-sample calibration/eval, `gmr_gpu_qat.har`) hit the local 6 GiB RTX 4050 ceiling.

Scope:
- Add an optional Colab Pro+ runner (`task train:colab` or `colab run --gpu L4` / `A100`) to train YOLO checkpoints, run bulk auto-annotation, and evaluate float/QAT metrics.
- Pull `best.pt` and ONNX artifacts back while keeping final `.hef` compilation in the local `hailo8_ai_sw_suite_2025-10` Docker container.

Done when: a repeatable `colab run` (or `colab-mcp`) task trains/evaluates a checkpoint on a Colab GPU and writes artifacts back locally without breaking the local Hailo `.hef` build.

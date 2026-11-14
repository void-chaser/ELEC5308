# ELEC5308 Week 11 Lab: Vision-Language Models in Action

**Platform:** Google Colab, **GPU runtime required (T4 or better)**

> ⚠️ **Before you start:** `Runtime → Change runtime type → Hardware accelerator → T4 GPU`.

## What this lab covers
This lab puts Week 11's ideas into your hands:
- **VLMs in action** — using CLIP zero-shot, with no task-specific training, for traffic-sign classification.
- **Fine-tuning** — adapting a classical CNN (ResNet18) and (optionally) a small instruction-tuned VLM with LoRA.
- **Distillation** — compressing a large VLM's "knowledge" into a tiny, fast student network.
- **Comparison with existing models** — ResNet18 vs. CLIP zero-shot vs. your distilled student vs. (optionally) YOLOv8 vs. an open-vocabulary detector - directly testing the "pre-agreed vocabulary trap" from the lecture.

Only the **Mandatory Task** is marked by the Gradescope autograder. Everything else is for your own learning - attempt as much or as little as you like, and we encourage you to compare notes with classmates and your tutor.

## Learning Objectives
By the end of this lab you will be able to:
1. **Apply** a pretrained VLM (CLIP) zero-shot to a classification task with no training, and **compare** its accuracy/latency against a fine-tuned ResNet18 baseline.
2. **Implement** response-based knowledge distillation, training a compact student model from a VLM teacher's soft outputs, and **evaluate** the accuracy–size–latency trade-off.
3. **Apply** parameter-efficient fine-tuning (LoRA) to adapt a small VLM to a driving-specific vision-language task *(optional task)*.
4. **Critically compare** closed-vocabulary (YOLO) vs. open-vocabulary (VLM-based) object detectors on out-of-vocabulary driving scenarios *(optional task)*.


## Submission
At the end of the **Mandatory Task**, the notebook writes `submission/results.json` and `submission/kd_loss.py`, then zips them into `submission.zip`. **Submit `submission.zip` to Gradescope.**

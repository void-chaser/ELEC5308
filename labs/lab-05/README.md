# ELEC5308 Lab 5 — Video Processing and Model Profiling

## Quick Start

```bash
# 1. Open the notebook
jupyter lab lab5.ipynb

# 2. Run all cells: Kernel → Restart & Run All
# 3. Confirm the last cell prints:  Submission saved ✓
# 4. Upload lab5.ipynb to Gradescope
```

## Files

| File | Purpose |
|------|---------|
| `lab5.ipynb` | Student notebook — complete and submit this |
| `lab5_utils.py` | Utility library |

## Tasks

### Task 1 — Mandatory (~30 min)

Profile a pre-trained ViT-B/16 model and produce a `profile_report` dict with:

| Key | Type | Description |
|-----|------|-------------|
| `model_name` | str | `'vit_b_16'` |
| `n_params` | int | Total parameter count |
| `memory_mb` | float | Weight-only memory in MB |
| `mean_latency_ms` | float | Mean single-sample latency |
| `std_latency_ms` | float | Latency standard deviation |
| `throughput_fps` | float | Frames per second |
| `is_realtime` | bool | `True` if FPS ≥ 30 |

### Task 2 — Optional Bonus

Profile ResNet-50 and compare with ViT-B/16.

### Task 3 — Optional Bonus

Profile ViT-B/16 at batch sizes `[1, 2, 4, 8]` and plot throughput vs batch size.

### Marks Breakdown

| Test | Description | Marks |
|------|-------------|-------|
| TC01 | All 7 required keys present with correct types | 20 |
| TC02 | `n_params` exactly 86 567 656 | 20 |
| TC03 | `memory_mb` within ±1 MB of expected (≈ 330.23 MB) | 20 |
| TC04 | `mean_latency_ms` > 0 and in realistic range | 15 |
| TC05 | `throughput_fps` consistent with latency (within 5%) | 15 |
| TC06 | `is_realtime` correctly derived from throughput | 10 |
| TC07 | Interpretation answers Q1 and Q2 present | 0 |
| BC01 | Bonus: Task 2 ResNet report complete | 0 |
| BC02 | Bonus: Task 3 batch results complete | 0 |

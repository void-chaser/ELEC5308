# 🚗 ELEC5308 – Week 3 Lab: Lane and Road Detection

---

## Learning Outcomes

By the end of this lab you will be able to:

1. Implement and tune a classical lane detection pipeline (HSV → Canny → ROI → Hough → BEV).
2. Build and train a U-Net encoder-decoder segmentation model on the TuSimple dataset.
3. Evaluate segmentation quality with IoU, Dice, and mIoU — and explain why pixel accuracy misleads.
4. Compare cross-entropy, weighted CE, focal loss, and soft Dice loss on an imbalanced dataset.
5. Log experiments with CometML for reproducible MLOps.

---

## Lab Structure

| Part | Topic | Approx. time | Marks |
|------|-------|-------------|------|
| 1 | Classical Pipeline | 30 min | 20 |
| 2 *(Extension)* | Deep Learning – U-Net | 40 min | NA |
| 3 *(Extension)* | BEV from Segmentation Mask | 15 min | NA | 

> **AI use is allowed and encouraged.** Log all AI interactions in your AI Journal before submitting.

---
### 📝 Task 1 — Tune and Stress-Test the Classical Pipeline

**1a) Parameter tuning**
Run the cell below on at least **3 different images** from the dataset.
For each image, answer:
- Which pipeline stage is most sensitive to image changes?
- What happens when you set `canny_high` very low (e.g. 30)?

**1b) Failure analysis**
Find at least **two images** where the classical pipeline fails (no lanes
or wrong lanes detected).  For each failure:
1. Identify which stage failed.
2. Explain *why* — connect it to the real-world challenges shown in Slide 27.

**1c) Reflection**
In one paragraph, explain why classical pipelines are unreliable in urban
environments, using specific terms from the lecture.

> Please complete the cell above Part 2 and commit the JSON file it generates. It contains relevant information for the Autograder and should be submitted along the repository to Gradescope.

---
### 📝 Task 2 — Compare Loss Functions

**2a) Run three more training experiments** using:
- `cross_entropy_loss`
- `weighted_cross_entropy_loss`
- `soft_dice_loss` only

For each, record the final test mIoU and Dice.  Use the scaffold below.

**2b) Plot all val-mIoU curves** together using `ld.compare_loss_curves`.

**2c) Analysis** (write in a markdown cell):
- Which loss function performed best on lane pixels (class 1)?
- Was the pixel accuracy always the best metric?  Why or why not?
- Connect your findings to focal loss theory from Slide 46.


---
# Part 3 (Extension) — From Segmentation Mask to Bird's-Eye View


So far we have a pixel-level semantic mask.  A segmentation mask in image
space is useful for evaluation but **cannot directly steer a vehicle** — it
lives in 2D perspective space, not the flat ground plane where control
algorithms operate.

In this extension, we apply IPM to the model's output mask and visualise the
drivable corridor in bird's-eye view — the first step towards path planning.

# 🚗 ELEC5308 - Week 1 Lab: Teaching a Car to Drive with Classic ML

> **Imitation Learning & Behavioural Cloning using `highway-env`**

---

## 📋 Overview

In this lab, you will use [`highway-env`](https://highway-env.farama.org/) - a lightweight highway driving simulator - alongside `scikit-learn`, `gymnasium`, `numpy`, and `matplotlib` to teach a simulated car to drive using **classic machine learning algorithms**.

The approach is called **behavioural cloning** (a form of imitation learning): you will collect labelled driving data from a hand-crafted rule-based policy, train five ML classifiers on that data, and then evaluate them live inside the simulator.

> ⚠️ **Spoiler:** The models won't drive well - and that's entirely the point. You'll discover *why*, and what it reveals about the limits of classic ML in sequential decision-making.

---

## 🎯 Learning Objectives

By the end of this lab, you will be able to:

1. **Explore** the `highway-env` driving simulation environment
2. **Collect** a labelled dataset using a hand-crafted rule-based policy
3. **Train** five classic ML classifiers to imitate that policy
4. **Evaluate** the models *live* inside the simulator
5. **Diagnose** why these approaches fail - and what that reveals about autonomous driving

---

## ⏱️ Lab Schedule - 100 Minutes

Use the following schedule to pace yourself through the session.

| Time | Activity | Notes |
|------|----------|-------|
| `0:00 – 0:05` | 🚀 **Setup & Orientation** | Clone repo, open notebook, run environment setup cell |
| `0:05 – 0:15` | 📦 **Part 1** - Exploring the Environment | Run provided cells; observe observation space and action space |
| `0:15 – 0:25` | 🛠️ **Part 2** - The Rule-Based Teacher Policy | Implement and sanity-check `rule_based_policy()` |
| `0:25 – 0:40` | 🤖 **Part 3** - Training Classic ML Models | Train all 5 classifiers; inspect offline accuracy |
| `0:40 – 0:55` | 🎯 **QUIZ** *(15 minutes)* | Complete the in-class quiz - **2 attempts allowed**; close your notebook, work independently |
| `0:55 – 1:10` | 🏁 **Part 4** - Live Evaluation in the Simulator | Run the evaluation loop; compare models vs the rule-based baseline |
| `1:10 – 1:20` | 🔬 **Part 5** - Distribution Shift | Collect state distributions; save `distribution_shift.png` |
| `1:20 – 1:30` | ✅ **Wrap-up** | Run all cells top-to-bottom, commit AI Journal, submit to Gradescope |
| `1:40 – 2:00` | 🤝 **Networking** *(last 20 minutes)* | Chat with labmates, TAs, and the teaching team - no lab work expected |

> 💡 **Don't stress if you run behind.** You have **24 hours from the end of the lab session** to finalise and submit your milestone on Gradescope.

---

## 🖥️ Getting Started

### 1. Clone This Repository

```bash
git clone <your-repo-url>
cd <repo-folder>
```

### 2. Open in VS Code (Recommended)

Open the folder in [Visual Studio Code](https://code.visualstudio.com/). If prompted, accept the suggested extensions (including the AI Journal Logger - see below).

### 3. Install Dependencies

Run the first cell in the notebook, or manually:

```bash
pip install highway-env gymnasium numpy pandas scikit-learn matplotlib seaborn --quiet
```

---

## 🗺️ Lab Parts

### 📦 Part 1 - Exploring the Environment *(~10 min)*

Run the provided setup cells. You will observe:
- A **5 × 5 kinematic observation matrix** `[presence, x, y, vx, vy]` per vehicle
- **5 discrete actions:** `LANE_LEFT`, `IDLE`, `LANE_RIGHT`, `FASTER`, `SLOWER`
- The effect of random actions (they crash almost immediately!)

**Your task:** Modify the imports cell to use [`loguru`](https://loguru.readthedocs.io/en/stable/) (or any logging package) to replace `print` statements with proper log calls.

---

### 🛠️ Part 2 - The Rule-Based Teacher Policy *(~10 min)*

Study and implement the `rule_based_policy(obs)` function. The decision logic follows this structure:

```
Is there a vehicle < 15 m ahead (same lane)?
  No  ──► FASTER
  Yes ──► Right lane clear?
               Yes ──► LANE_RIGHT
               No  ──► Left lane clear?
                         Yes ──► LANE_LEFT
                         No  ──► SLOWER
```

Run the sanity check cell to verify your implementation.

> 🤔 **Think:** What edge cases will this policy handle poorly?

---

### 🤖 Part 3 - Training Classic ML Models *(~15 min)*

Collect ~60 episodes of driving data and train the following classifiers:

| Model | Key Idea | Needs Scaling? |
|-------|----------|----------------|
| Logistic Regression | Linear decision boundary | ✅ Yes |
| Decision Tree | Axis-aligned splits | ❌ No |
| Random Forest | Ensemble of 100 trees | ❌ No |
| k-NN (k=5) | Nearest neighbours | ✅ Yes |
| SVM (RBF) | Maximum-margin hyperplane | ✅ Yes |

> 💡 Pipelines (`StandardScaler + classifier`) are used so scaling never leaks into the test set.

**Also complete:** Explore the **distribution of actions** in your dataset. (Yes, you can use AI here - but make sure you commit a proper AI Journal! See below.)

---

### 🏁 Part 4 - Live Evaluation in the Simulator *(~15 min)*

Plug each trained model back into the environment and measure:

| Metric | Meaning |
|--------|---------|
| Mean total reward | Higher → better |
| Crash rate (%) | Lower → better |
| Mean episode length | Higher → survives longer |

> 🎯 **Before running:** predict which model will perform best and why. Write it down - you'll compare with the actual result.

---

### 🔬 Part 5 - Why Does It Fail? Distribution Shift *(~10 min)*

Collect and compare the state distributions visited by:
- The training data (rule-based teacher)
- The rule-based policy at evaluation time
- The Random Forest model at evaluation time
- The Decision Tree model at evaluation time

Save `distribution_shift.png` in your repo folder - this is required for autograding (T6).

> **Key insight:** High offline accuracy ≠ good driving. Sequential decision-making under uncertainty is fundamentally different from pattern classification.

---

## ✍️ Discussion Questions - Submit via Canvas

Questions **Q1–Q5** are **not** answered in the notebook. Instead, submit your written responses via the linked **Canvas assignment**.

> 🔗 **[→ Open the Canvas Discussion Assignment](https://canvas.sydney.edu.au/courses/74316)**

Each question is worth **8 points**. Aim for **3–5 sentences per answer** - concise but complete.

| # | Question | Marks |
|---|----------|-------|
| Q1 | **The Accuracy Paradox** - Your Random Forest may score ~90% offline but crash in seconds. Why is offline accuracy misleading here? What would be a better training signal? | 8 |
| Q2 | **The Data Imbalance Trap** - `FASTER` makes up ~75% of labels. What offline accuracy would an always-FASTER model achieve? How would it perform live? | 8 |
| Q3 | **The Teacher's Ceiling** - A behavioural cloning model can at best replicate the rule-based teacher. Can it ever do better? What approach would allow that? | 8 |
| Q4 | **Feature Engineering** - We used a raw 25-D flattened kinematics vector. Suggest 2–3 better hand-crafted features and justify each choice. | 8 |
| Q5 | **Temporal Context** - Classic ML treats each time step independently. How might adding a memory of previous states help? What architectures support this? | 8 |

---

## 🏆 Extensions (Bonus - up to +10 marks)

These are optional and submitted via the Canvas assignment with your discussion responses.

- **Episode sensitivity analysis:** Expand the episode duration to 60 s, 120 s, and beyond. Document the pattern you observe and explain why it occurs.
- **Custom rule-based policy:** Replace the default `rule_based_policy` with your own improved version. Show that your policy achieves a higher mean reward or lower crash rate.
- **Custom logging:** Add structured logging (e.g., `loguru`) throughout the pipeline so that all key metrics and outputs are captured to a log file.

---

## 🤖 AI Journal - Required if You Use AI

This unit uses an **AI Journal** to track your interactions with AI tools (e.g., GitHub Copilot, ChatGPT). If you use any AI assistance during this lab, you **must** install and use the Logger extension.

### Install the VS Code Extension

[![Prompt Logger - VS Code](https://img.shields.io/badge/VS%20Code-Prompt%20Logger-blue?logo=visualstudiocode)](https://marketplace.visualstudio.com/items?itemName=AliShakibaUSYD.prompt-logger-vscode)

> 🔗 **https://marketplace.visualstudio.com/items?itemName=AliShakibaUSYD.prompt-logger-vscode**

### How It Works

1. Install the extension in VS Code (search `Prompt Logger` in the Extensions panel, or click the link above)
2. Every time you use AI, log your prompt and the response via the extension
3. The journal is recorded as JSON in your Git commit messages
4. **Commit your AI Journal** before submitting - it must be present in your repository

> ℹ️ The AI Journal is a **hurdle task** for students who use AI - it is not marked for quality, but it **must be committed** if AI was used at any point during this lab.

---

## ✅ Submission Checklist

Before submitting, confirm all of the following:

- [ ] All cells run **top-to-bottom** without errors (use *Kernel → Restart & Run All* to verify)
- [ ] `distribution_shift.png` is saved in your repository folder
- [ ] `decision_tree.png` is saved in your repository folder  
- [ ] `live_evaluation.png` is saved in your repository folder
- [ ] Discussion answers (Q1–Q5) submitted via the **Canvas assignment**
- [ ] AI Journal committed (if AI was used)
- [ ] Repository submitted on **[Gradescope via Canvas]([https://www.gradescope.com/](https://canvas.sydney.edu.au/courses/74316))** before the deadline

---

## 📊 Marks Summary

| Component | Marks | Mode |
|-----------|-------|------|
| T1 - T6 | 50 | 🤖 Autograded |
| Q1–Q5 - Discussion answers (Canvas) | 40 | ✍️ Manual |
| Extensions (bonus) | +10 | ✍️ Manual |
| **Total** | **90** | |

---

## 🙋 Getting Help

- **During the lab:** Ask your tutor or post on [Ed Discussion](https://edstem.org/)
- **After the lab:** Post on Ed, or bring your question to the next lab/lecture
- **Email:** [elec5308@sydney.edu.au](mailto:elec5308@sydney.edu.au)
- **Office hours:** Check Canvas for Ali's current office hours schedule

---

*ELEC5308 - Intelligent Information Engineering Practice | University of Sydney*

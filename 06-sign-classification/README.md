# 06 · Sign Classification

**Goal:** train a **convolutional neural network** to classify direction signs from the
robot's camera — the perception skill the final project needs to make decisions.

## Approach

- **Data.** Labeled sign images (`labels.txt` + PNGs) captured across two semesters:
  `2025F_imgs/` and `2025S_Gimgs/`.
- **Model.** A Keras `Sequential` CNN (`Conv2D` → `MaxPooling` → `BatchNorm` → `ReLU`
  → `Dense`, with `Dropout`), trained in `classification_training.py` with an
  sklearn `train_test_split`.
- **Output.** The trained network is saved as **`classification_model.keras`** — the
  same file loaded by [stage 07](../07-final-integration) at run time.

## Files

| File | What it is |
|------|-----------|
| `classification_training.py` | Data loading + CNN definition + training |
| `classification_model.keras` | Trained model (the artifact stage 07 consumes) |
| `2025F_imgs/`, `2025S_Gimgs/` | Labeled image datasets (course-provided) |
| `requirements.txt` | Python dependencies |

```bash
pip install -r requirements.txt
python classification_training.py   # retrain → classification_model.keras
```

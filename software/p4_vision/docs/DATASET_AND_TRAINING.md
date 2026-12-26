# Dataset and training configuration

## Data
**Floating Marine Litter (FML) V2**, Lazzerini, Ferreira, Ridolfi (2025), SEANOE,
https://doi.org/10.17882/106148, CC BY 4.0. One class (`litter`). 5,299 images, 16,457 boxes.
The dataset itself is not copied into this package.

The publisher's split leaks across sets, so it was not used. Split by recording date (`fml_by_date`):

| Part | Recording date | Images | Boxes | Images without litter |
|---|---|---|---|---|
| Train | 2024-10-07 | 2,731 | 6,930 | 952 |
| Validation | 2024-10-06 | 1,995 | 6,704 | 690 |
| Test | 2024-10-04 and 2024-11-18 | 573 | 2,823 | 134 |

No exact or pixel-near duplicates were found across parts. A looser similarity hash found 874 similar
pairs across parts, so the parts are not visually independent. File lists:
`../splits/fml_by_date/`.

Number of dataset sites not verified.

**Possible missing labels.** 314 images marked empty may contain unlabelled litter: 152 in train, 152 in
validation and 10 in test. They are candidates (no label, between frames with two or more boxes within 3 s),
not a reviewed count; at least one (`image_20241007_133355_468799`, two cans) was confirmed by eye. They were
retained unchanged during training and evaluation. Litter left unlabelled can be learned as background, and a
correct detection on it counts as false, so the reported metrics may be affected by an unmeasured amount.

**TUD-GV** (Jia et al. 2024, https://doi.org/10.5281/zenodo.13730228, CC BY 4.0;
paper https://doi.org/10.1016/j.watres.2024.122405) was not used to train this model. A short clip
from it serves as a second-dataset check.

## Training (Google Colab, Tesla T4)
- YOLOX-S (depth 0.33, width 0.50), official code at commit `6ddff4824372906469a7fae2dc3206c7aa4bbaee`
  (Apache-2.0, not copied here). Started from the COCO `yolox_s.pth` weights (no stated licence).
- 40 epochs, batch 16, mixed precision, input 640, multiscale range 5, seed 27.
- 3 warm-up epochs, cosine schedule, mosaic and mixup augmentation switched off for the last 10 epochs,
  weight averaging (EMA), weight decay 0.0005.
- Full settings: [training log](../results/train_log.txt). Code: `../colab/`.
- **Epoch 30 — best validated checkpoint among 16 evaluated epochs** (validation mAP@50:95 0.4582;
  epoch 40 gave 0.4362). Epochs not validated have no score.
- The settings table in the log lists a test annotation name by YOLOX default; training evaluated the
  validation list only.

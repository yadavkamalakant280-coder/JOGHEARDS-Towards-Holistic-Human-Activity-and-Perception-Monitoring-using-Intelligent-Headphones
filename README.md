# JOGHEARDS

**Towards Holistic Human Activity and Perception Monitoring using Intelligent Headphones**

JOGHEARDS is a research headphone that combines a **four-microphone array**, **two IMUs** (one per ear cup) and **frontal EEG** (Fp1, Fp2). Its two-stage pipeline serves two tasks from one device:

- **Pedestrian safety**: acoustic + gait → vehicle presence and a pedestrian-aware risk level
- **Human behaviour and wellness**: gait + EEG → activity state, change points and EEG indicators

This repository contains the firmware, the host recording tools, the full analysis pipeline (Google Colab), and the evaluation and paper-export code.

![JOGHEARDS pipeline](figures/JOGHEARDS_pipeline_flowchart.png)

---

## Contents

- [Key features](#key-features)
- [Repository structure](#repository-structure)
- [Hardware](#hardware)
- [Quick start](#quick-start)
- [Dataset layout](#dataset-layout)
- [Pipeline steps](#pipeline-steps)
- [Outputs](#outputs)
- [Results](#results)
- [Known limitations](#known-limitations)
- [Citation](#citation)
- [License](#license)

---

## Key features

- **Cross-radio synchronisation.** A single wire (ESP32 GPIO23 → 1 kΩ → Cyton D17) carries a pseudo-random bit pattern. Matching it aligns the Wi-Fi stream (audio, IMU) and the EEG stream without a shared clock. The pipeline also detects device restarts and falls back to an IMU-based alignment when the wire signal is missing.
- **Loss-tolerant modules.** The modules only use samples that actually arrived:
  - Lomb–Scargle cadence estimation, which handles gaps in the IMU data
  - acoustic features computed per received 10 ms packet
  - EEG epochs anchored to gap-free sync blocks
  - an EEG artefact index that doesn't need regular sample timing
- **Quality-gated attention fusion.** Each module reports a quality score. The fusion layer weights each module by its current quality, so a failing module (for example, an electrode that lost contact) is down-weighted automatically.
- **Honest evaluation.** The evaluation includes:
  - leave-one-participant-out (LOPO) validation
  - participant-cluster bootstrap confidence intervals
  - circular-shift chance levels
  - a long-format result table that records every scored unit

---

## Repository structure

```
JOGHEARDS/
├── firmware/
│   └── wifi_stream.ino          # ESP32 firmware (wifi-v6s): I2S audio, dual IMU, UDP, D17 sync
├── host/
│   ├── sensor_tool.py           # Receives ESP32 UDP stream, writes audio/IMU/status CSV
│   └── eeg_record.py            # Records Cyton EEG (Fp1, Fp2, D17) via BrainFlow
├── notebooks/
│   └── joggerheards_steps1-6.ipynb   # Full pipeline in Google Colab (cells 1–43)
├── pipeline/
│   ├── step1_code.py            # Acquisition check
│   ├── step2_code.py            # Common data layer + synchronisation + labels
│   ├── step3_code.py            # Stage 1 modules (gait, acoustic, EEG)
│   ├── step4_code.py            # Stage 2 quality-gated fusion
│   ├── step5_evaluation.py      # Comparison table, CIs, findings
│   └── step6_paper.py           # Figures, LaTeX and Word tables for the paper
├── figures/                     # Flowchart and paper figures
├── docs/                        # Paper sections (LaTeX) and notes
└── README.md
```

> Adjust the paths above if your copy is organised differently.

---

## Hardware

| Part | Details |
|---|---|
| Microcontroller | ESP32 DevKit V1, dual-core, Wi-Fi (UDP) |
| Microphones | 4 × I2S MEMS (front, back, left, right), 16 kHz, 16-bit, on two I2S buses |
| IMUs | 2 × MPU-6000-series, ±4 g, ±500 dps, 100 Hz, I2C |
| EEG | OpenBCI Cyton, Fp1 + Fp2 (dry), 250 Hz, digital input D17 for sync |
| Sync wire | ESP32 GPIO23 → 1 kΩ → Cyton D17 (common ground) |
| Host | Laptop running `sensor_tool.py` and `eeg_record.py` |

**Packet format.** Every UDP packet has an 18-byte header (magic, type, version, sequence number, ESP32 µs timestamp) and ends with a CRC-16/CCITT. Packet types: `AUDIO`, `IMU`, `STATUS`, `INFO`, `BANDS`.

---

## Quick start

### 1. Flash the firmware

1. Open `firmware/wifi_stream.ino` in the Arduino IDE (ESP32 board package installed).
2. **Set your own Wi-Fi SSID, password and host IP** in the configuration block.
3. Flash it to the ESP32.

> ⚠️ **Do not commit real Wi-Fi credentials.** Keep them in a local, git-ignored header (e.g. `secrets.h`), or replace them with placeholders before pushing.

### 2. Record a session

```bash
pip install brainflow numpy pandas
# Terminal 1: start EEG first
python host/eeg_record.py --port <CYTON_SERIAL_PORT> --out <session_dir>
# Terminal 2: then the ESP32 stream
python host/sensor_tool.py --out <session_dir>
```

Check on the live display that the D17 sync pattern appears in the EEG data. In ground-truth sessions, label events with the hotkeys described in [Dataset layout](#dataset-layout).

### 3. Run the pipeline in Google Colab

1. Upload the dataset folder to Google Drive as `MyDrive/Vehicle_Acoustic_Dataset/`.
2. Open `notebooks/joggerheards_steps1-6.ipynb` in Colab and mount Drive.
3. Run the cells in order (**Runtime → Run all**). After a runtime reset, start again from the first cell of the step you need.
4. All outputs are written to `MyDrive/JOGHEARDS_results/`.

**Requirements:** Python ≥ 3.9 with `numpy`, `pandas`, `scipy`, `scikit-learn`, `matplotlib`, `openpyxl` and `python-docx`. The CNN is written in plain NumPy, so no GPU or PyTorch is needed.

---

## Dataset layout

```
Vehicle_Acoustic_Dataset/
└── S01 … S05/
    ├── GroundTruth/<date>_session/   # scripted session (~5 min) with hotkey labels
    └── RegularData/<date>_S0x/       # unscripted walk (~15 min), no labels
```

| | Ground-truth sessions | Regular sessions |
|---|---|---|
| Participants | 5 (3 male, 2 female) | same 5 |
| Duration | ~5 min each (1,429 s total) | ~15 min each (4,412 s total) |
| Settings | 4 indoor, 1 closed road | public road ×2, closed road, campus, park |
| Labels | pedestrian state, head turn, music, invalid; vehicle approach / closest passage / recede | none |
| Vehicle passes | 112 complete | — |

---

## Pipeline steps

| Step | Notebook cells | What it does | Output folder |
|---|---|---|---|
| 1 Acquisition | 1–6 | Inventory, segment restarts, completeness and pass/fail checks | `step1_acquisition/` |
| 2 Common data layer | 7–13 | D17 clock-offset search, IMU fallback, common timeline, 0.5 s label grid | `step2_common_layer/` |
| 3 Stage 1 modules | 14–21 | Gait (activity, cadence, events, head turns); acoustic (RF/SVM/CNN, passes, direction); EEG (epochs, band power, artefact index) | `step3_modules/` |
| 4 Stage 2 fusion | 22–29 | Quality scores, quality-gated attention, safety and behaviour heads, ablation | `step4_fusion/` |
| 5 Evaluation | 30–36 | Long-format comparison table, bootstrap CIs, results by quality, findings | `step5_evaluation/` |
| 6 Paper package | 37–43 | IEEE-style figures, LaTeX and Word tables, draft results text, zip | `step6_paper/` |

---

## Outputs

The main output is **`comparison_long.csv`**. It has one row per scored unit, covering every module and task, with these columns:

```
participant, module, task, unit, t_start_s, t_end_s, prediction, score,
quality, ground_truth, gt_source, outcome, error, error_unit
```

Every metric in the paper is computed from this table. Use the same columns to compare your own system with JOGHEARDS.

Step 6 also writes `JOGHEARDS_paper_package.zip`, which contains:
- the figures (PDF + 600 dpi PNG)
- `all_tables.tex` and `JOGHEARDS_result_tables.docx`
- `results_numbers.json`
- the evaluation workbook

---

## Results

Leave-one-participant-out, 95 % participant-bootstrap confidence intervals.

| Task | Result |
|---|---|
| D17 synchronisation | 0.83–0.94 bit agreement (≈ 0.5 at wrong offsets) |
| Walking vs standing (gait) | F1 0.972 [0.964, 0.981], accuracy 95.7 % (baseline 77.6 %) |
| Behaviour state, 3 classes (attention fusion) | macro-F1 0.693 [0.625, 0.768], accuracy 69.9 % (baseline 60.5 %) |
| Behaviour: equal-weight fusion | macro-F1 0.671, below gait alone (0.692) |
| Vehicle presence (acoustic) | AUC 0.585 [0.542, 0.624] |
| Pedestrian safety (fused) | AUC 0.582 [0.546, 0.620] |
| EEG artefact, walking vs standing | 13.2 vs 9.9 µV, Cliff's δ = 0.27, p = 3 × 10⁻⁶ |
| Wi-Fi coexistence | More EEG received when the ESP32 is quiet in 8/9 sessions (median +7.4 points, p = 0.02) |

---

## Known limitations

- **Heavy packet loss.** The median share of samples received was 11.6 % for audio and 28.0 % for IMU. Processing on the device is the planned fix.
- **Vehicle detection is near chance.** Outdoor data and labels aligned to audible vehicle sound are needed.
- **No gait-parameter reference.** Step, stride, stance and swing times are not validated.
- **No known-angle trials.** Direction of arrival is not validated, and the microphone geometry in the code (`MIC_XY_M`) is a 9 cm placeholder.
- **Small study.** 5 participants and about 97 minutes of data.

Contributions toward any of these are welcome.

---

## Citation

If you use this code or data, please cite:

```bibtex
@inproceedings{jogheards2027,
  title     = {{JOGHEARDS}: Towards Holistic Human Activity and Perception
               Monitoring using Intelligent Headphones},
  author    = {<Author list>},
  booktitle = {<Venue>},
  year      = {<Year>}
}
```

The system builds on ideas from PAWS (IoTDI 2018), its IoT-J 2019 extension, and WalkEar (PerCom 2025).

---

## License

<Choose a license, e.g. MIT for code and CC BY 4.0 for data, and add a `LICENSE` file.>

## Contact

<Name> · <email> · <institution>
# JOGHEARDS-Towards-Holistic-Human-Activity-and-Perception-Monitoring-using-Intelligent-Headphones

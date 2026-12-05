# JOGHEARDS EEG + ESP32 acquisition (pre-collection revision)

This folder contains the revised acquisition scripts. The gait, acoustic, and EEG processing modules remain independent. The sync wire provides a shared timing reference only; it does not combine features or predictions.

## Files

| File | Role |
|---|---|
| `wifi_stream/wifi_stream.ino` | ESP32 firmware for 4 INMP441 microphones, 2 IMUs, UDP streaming, and GPIO23 sync output |
| `sensor_tool.py` | Existing ESP32 UDP recorder; packet format remains version 5 |
| `eeg_record.py` | Revised Cyton recorder: writes only `eeg1_uV,eeg2_uV` to `eeg.csv`, and writes D17 separately to `sync.csv` |
| `align.py` | New alignment program: matches the ESP32 sync pattern with the Cyton D17 samples and writes `eeg_aligned.csv` and `alignment.json` |
| `README_run_guide.md` | Headphone sensor wiring and recording guide |
| `commands.txt` | Example commands |

## Frontal EEG channels

Only two EEG channels are intended for the JOGHEARDS EEG analysis:

| File column | Cyton input | Electrode position |
|---|---:|---|
| `eeg1_uV` | CH1 | Fp1 |
| `eeg2_uV` | CH2 | Fp2 |

The revised `eeg.csv` has exactly these two columns. Cyton CH3–CH8 are switched off by default. The old default differential channel-8 / horizontal-EOG setup has been removed. No EOG, ECG, heart-rate, or HRV signal is part of this EEG module.

The physical reference and bias/ground connections must be recorded exactly as wired for each approved montage. The original supplied documents disagree (mastoid vs earlobe wording), so this revision deliberately does not assume which location is connected to SRB or BIAS. Enter the actual configuration in the command-line metadata notes.

## ESP32–Cyton synchronization wiring

- ESP32 GPIO23 → 1 kΩ series resistor → OpenBCI Cyton D17
- ESP32 GND → Cyton GND
- The ESP32 outputs a deterministic pseudo-random binary pattern, changing only at 25-IMU-sample boundaries.
- At 100 Hz IMU sampling, one pattern block is nominally 250 ms.
- BrainFlow digital-read mode is requested with Cyton command `/3`.
- The supplied bench guide identifies D17 in BrainFlow `other4` (`other_channels[4]`). Confirm this on the actual dongle/board before participant data collection.

**Electrical safety:** test the sync connection on the bench first. Before connecting a participant, follow institutional biomedical/electrical safety procedures for the complete battery-powered setup, electrode leads, Cyton, ESP32, and laptop. Do not connect or disconnect signal/ground wires while electrodes are attached to a participant. Do not connect the ESP32 to a mains-powered/charging computer during participant recording unless the complete setup has been safety-reviewed and approved. The resistor is not a substitute for an approved isolation design.

## Install

```bash
py -m pip install numpy brainflow
py -c "import numpy; from brainflow.board_shim import BoardShim; print('Python dependencies OK')"
```

The ESP32 logger also needs NumPy. Install SciPy only if using `sensor_tool.py sim`:

```bash
py -m pip install scipy
```

## Bench test before collecting a participant

1. Upload the revised `wifi_stream/wifi_stream.ino` to the ESP32 DevKit V1.
2. Check the Serial Monitor: Wi-Fi connected; both IMUs detected; I2S and IMU rates stable; no DMA/ring/Wi-Fi drops.
3. With no participant connected, test GPIO23 → 1 kΩ → D17 and common ground using the approved bench setup.
4. Run a 30–60 second EEG test and confirm that `sync.csv` shows repeated D17 transitions.
5. Confirm that `eeg.csv` contains exactly two columns, `eeg1_uV` and `eeg2_uV`.
6. Run `align.py`; do not accept a session unless it reports `RESULT : PASS`.
7. Inspect `eeg_meta.json` for high DC offsets, rail occupancy, zeros, and lost samples. A clock-alignment PASS does not certify physiological EEG quality.

## Record a session

Use the same label in both windows. Start the ESP32 logger first or second as convenient, but start both before the experimental activity and retain the shared sync pattern throughout.

Window 1 — EEG:

```bash
py eeg_record.py --port COM5 --label S01_lab_walk_nomusic_pilot_01 --seconds 300 --reference-note "ENTER_ACTUAL_REFERENCE" --bias-note "ENTER_ACTUAL_BIAS"
```

Window 2 — ESP32 audio + IMU:

```bash
py sensor_tool.py record --label S01_lab_walk_nomusic_pilot_01 --mode both --subject S01 --site lab --ped-state walking --music off --notes "pilot 1"
```

For a field session with weaker Wi-Fi, use `--mode bands`; note that this does not save raw audio. For acoustic algorithm development requiring raw waveforms, use `raw` or `both` and verify packet integrity.

Stop the ESP32 logger with Esc, then stop EEG with Ctrl+C. Run:

```bash
py sensor_tool.py process recordings\<ESP32_SESSION>
py sensor_tool.py check recordings\<ESP32_SESSION>
py align.py recordings\<ESP32_SESSION> recordings_eeg\<EEG_SESSION>
```

Only use the synchronized pair for time-aligned analysis when `align.py` reports PASS. Preserve the original `eeg.csv`, `sync.csv`, and ESP32 raw files unchanged.

## Output files

EEG folder:

- `eeg.csv`: exactly `eeg1_uV,eeg2_uV`.
- `sync.csv`: `eeg_sample_index,sync_d17,t_pc_unix`; D17 is separate from the two EEG analysis columns.
- `eeg_meta.json`: montage notes, active/off channels, loss count, channel quality, sync preflight.
- `eeg_aligned.csv`: sample index, two EEG channels, estimated ESP32 time, estimated audio sample index.
- `alignment.json`: matched-edge count, estimated sample rate, fit residuals, and PASS/FAIL.

ESP32 folder:

- `audio.wav`, `audio_blocks.csv`, `imu.csv`, `levels.csv`, `bands_live.csv`, `status.csv`, `metadata.json`, `events.csv` and trial metadata as produced by `sensor_tool.py`.

## Interpretation cautions

- The two CSV EEG columns are the only EEG variables to use for the current JOGHEARDS analysis: `eeg1_uV` = Fp1 and `eeg2_uV` = Fp2.
- Do not infer EEG physiological state from large values until the Cyton gain, electrode contact, reference/bias wiring, and BrainFlow unit scaling have been checked.
- Do not subtract a large DC offset or rescale values just to make a plot look physiological. Preserve raw data and document any justified preprocessing separately.
- `alignment.json` validates clock mapping only. It does not prove EEG signal quality, correct electrode placement, or valid labels.
- The supplied `sensor_tool.py` packet format is retained. This revision does not add gait/acoustic/EEG feature fusion.

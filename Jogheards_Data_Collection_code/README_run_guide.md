# ESP32 microphone + IMU wearable: run guide and data collection

Your hardware: 4 × INMP441 microphones, 2 × MPU6050 boards (they report as MPU-6500), 1 × ESP32 DevKit V1. You need exactly two files:

| File | What it is |
|---|---|
| `wifi_stream/wifi_stream.ino` | Arduino sketch (firmware v6) for the ESP32 |
| `sensor_tool.py` | The only Python file. Commands: `record`, `check`, `process`, `sim` |

## 1. Wiring (unchanged)

| Part | Connection |
|---|---|
| Mic1, Mic2 (I2S0) | BCLK = GPIO26, WS = GPIO25, SD = GPIO33. Mic1 L/R pin to GND, Mic2 L/R pin to 3.3 V |
| Mic3, Mic4 (I2S1) | BCLK = GPIO27, WS = GPIO14, SD = GPIO32. Mic3 L/R pin to GND, Mic4 L/R pin to 3.3 V |
| IMU-L, IMU-R (I2C) | SDA = GPIO21, SCL = GPIO22. IMU-L AD0 to GND (0x68), IMU-R AD0 to 3.3 V (0x69) |
| Power | 3.3 V and GND to all six modules |

## 2. One-time setup

**Python on the PC** (3.10 or newer). In Command Prompt:

```
py --version
py -m pip install numpy
py -m pip install scipy          (only for the `sim` command)
```

**Arduino IDE**
1. Boards Manager: install **esp32 by Espressif Systems, version 3.0 or newer**.
2. Tools → Board → **ESP32 Dev Module**. Tools → Upload Speed → 921600.
3. Open `wifi_stream/wifi_stream.ino` (the folder must be named `wifi_stream`).
4. Edit three lines near the top: `WIFI_SSID`, `WIFI_PASSWORD`, `PC_IP`. Never share the file with your real password in it.
5. Upload, then open Tools → Serial Monitor at **921600** baud.

**Wi-Fi (recommended: your PC's own hotspot).** Settings → Network & Internet → Mobile hotspot, network band **2.4 GHz**. Run `ipconfig`; the hotspot adapter normally shows **192.168.137.1**, which is your `PC_IP`. The first time you record, allow Python through Windows Firewall on Private and Public networks.
A phone hotspot lost about 1% of audio in short stalls in your recordings; a PC-hotspot test lost nothing in 40 s. On a phone hotspot use `--mode bands`.

**The Serial Monitor should show:** `Wi-Fi connected`, two `IMU-L / IMU-R ... WHO_AM_I=0x70` lines, two `alignment` lines, `Stream mode`, then a block of lines every second ending in `result: OK`.

## 3. First run (bench test, 5 minutes)

```
py sensor_tool.py record --label S00_lab_still_nomusic_cal_01 --seconds 30 --mode both
py sensor_tool.py process recordings\<the new folder>
py sensor_tool.py check recordings\<the new folder>
```

Success means the recording ends with `RESULT : OK - no data lost` and the check prints `USABLE`.

## 4. Commands

### record

```
py sensor_tool.py record --label NAME [--seconds N] [--mode raw|bands|both]
```

| Option | Meaning |
|---|---|
| `--label` | Session name. Use the convention in section 5 |
| `--seconds N` | Stop after N seconds (0 = until Esc or Ctrl+C) |
| `--mode raw` | 16 kHz audio (about 138 kB/s). Default |
| `--mode bands` | Only band levels (100–500 Hz and 500–4000 Hz per mic) plus IMU, about 5 kB/s. For field runs and weak Wi-Fi |
| `--mode both` | Raw audio and band levels |
| `--pc-ip IP`, `--esp IP` | Only if the PC has several networks or the ESP32 is not found |
| `--out DIR` | Parent folder for sessions (default `recordings`) |
| `--no-keys` | Disable the optional hotkeys |
| `--subject --site --surface --wind --weather --ped-state --head-motion --music --direction --offset-m --notes` | Optional scenario fields saved to `trial.json`. Not needed |
| `--mic-azimuths 0,180,-90,90` | Mic directions for the level-based bearing (Mic1 front, Mic2 back, Mic3 left, Mic4 right) |
| `--spl-offset-db 120` | Added to dBFS for an approximate dB SPL (datasheet nominal, about ±3 dB) |

Output folder `recordings\<date_time>_<label>\`: `audio.wav` (4 channels), `audio_blocks.csv`, `levels.csv`, `bands_live.csv`, `imu.csv`, `status.csv`, `metadata.json`, `trial.json`, `events.csv`.

Optional hotkeys (you do not need them): `b` begin trial, `e` end trial, `a` approach, `p` closest passage, `r` recede end, `k` sync clap, `h` head turn, `m` music, `u` mark invalid, `0`–`4` pedestrian state, `Esc` stop.

### check

```
py sensor_tool.py check recordings\<session>
py sensor_tool.py check recordings\<session> --mode labelled     (also checks hotkey events)
```

PASS / WARN / FAIL per item, final `USABLE` or `NOT USABLE`. It checks lost audio or band blocks (limit 0.1%), ESP32 counters, IMU quality (limit 99.5% usable), a still start, sync markers, the session name, clipping and microphone balance. Run it after every session.

### process

```
py sensor_tool.py process recordings\<session>
py sensor_tool.py process recordings\<session> --chirp            (also look for a loudspeaker chirp)
```

Writes into the session folder: `markers.csv` (double claps, chirp, IMU taps found automatically), `motion_state.csv` (still, walking or other motion from the IMU, with turning and footstep mask), `bands.csv` (per 64 ms: band levels in dB re 1 LSB², level-based bearing, GCC-PHAT delay and sharpness) and `summary.json`.
Tested on your recordings plus injected test sounds: double claps with a peak of −20 dBFS or louder were found 8 of 8 times, −25 dBFS 5 of 8; a chirp at −30 dBFS peak 3 of 3, with no chirp false alarms in your two real sessions. Check with your own claps: a clap close to the mics should be louder than −20 dBFS.

### sim

```
py sensor_tool.py sim
py sensor_tool.py sim --level-noise 2 --bearing-noise 6 --gyro-bias-resid 1.0
```

Shows how accurately the path angle α and the time to closest approach can be recovered from bearing and loudness changes, for assumed noise. Replace the assumed noise with what you measure in the calibration runs.

## 5. Session names (free metadata)

`S<subject>_<site>_<state>_<music>_<kind>_<number>`, for example `S02_road_walk_nomusic_field_03`.

| Part | Values |
|---|---|
| site | `road`, `closedarea`, `park`, `college`, `indoor`, `lab` |
| state | `still`, `walk`, `fastwalk`, `turn`, `mixed` |
| music | `music`, `nomusic` |
| kind | `cal` (calibration), `neg` (no traffic present), `field`, `pilot` |

## 6. How to collect the datasets

After every run: `process`, then `check`. Keep a session only if it says USABLE; otherwise record it again. Never edit raw files.
**At the start of every run:** stand still for 5 s (gyro bias and gravity), then clap twice close to the microphones. The double clap lets audio and IMU be aligned without PC time.

**D1′ Calibration (once per subject and wearing position, about 1 hour)**
1. Still bias: `py sensor_tool.py record --label S02_lab_still_nomusic_cal_01 --seconds 60 --mode both`
2. Static bearing and mic balance: a phone loudspeaker 1.5 m away plays steady broadband noise. Sit on a stool with 12 floor marks (every 30°). At each mark: turn to it, clap twice, stay still 10 s. `--label S02_lab_still_nomusic_cal_02 --seconds 200 --mode both`. Measure and write down the true angles and the mic positions (cm from the head centre).
3. Rotation: one loudspeaker fixed; rotate the stool a full turn at slow, medium and fast speed, clapping twice at the start and end of each turn. `--label S02_lab_turn_nomusic_cal_03 --seconds 90 --mode both`. A full turn should add up to 360° of yaw.

**D2′ Motion and no-traffic recordings.** In a quiet closed area with no traffic. Run blocks in one place, one block after another, with a double clap between blocks: still 60 s, walking a short loop 60 s, still 60 s, walking with head turns 60 s. Repeat with music on. Aim for at least 3 rounds per condition per subject.

```
py sensor_tool.py record --label S02_closedarea_mixed_nomusic_neg_01 --seconds 240 --mode both
py sensor_tool.py record --label S02_closedarea_mixed_music_neg_02 --seconds 240 --mode both
```

These are your guaranteed-negative recordings. About 30 hours in total are needed to show fewer than 0.1 false alarms per hour; begin with a few hours across at least 3 people.

**D4′ Field recordings (road, park, college).** Long runs in band mode so a weak link cannot lose data. No labels needed.

```
py sensor_tool.py record --label S02_road_walk_nomusic_field_01 --seconds 600 --mode bands
```

Clap twice at the start and end, and keep notes (time, place, weather). Recordings of passers-by are private: do not publish raw field audio.

## 7. Reading the results

`summary.json` contains `state_table`: median band levels, bearing confidence and GCC-PHAT sharpness for each IMU-derived state. **Compare states recorded in the same place, back to back.** A comparison between a quiet room and a road mixes place with walking.
On your road session the table shows only about +2 dB (500–4000 Hz) between still and walking windows and no change in GCC sharpness. On your first session the still windows are near the microphone noise floor, so place and walking are mixed. Neither session shows that walking degrades the cues; the paired blocks in D2′ will.

## 8. Troubleshooting

| Symptom | What to check |
|---|---|
| `No data from the ESP32 in 15 s` | Serial Monitor says Wi-Fi connected? PC on the same hotspot? `PC_IP` correct? Firewall allowed Python? Try `--esp <ESP32 IP>` |
| Version mismatch warning | Upload the matching `wifi_stream.ino` (v6) and use this `sensor_tool.py` |
| Audio lost over 0.1% | Use the PC hotspot (2.4 GHz), stay within a few metres, or `--mode bands` |
| IMU usable below 99.5% | Shorten and twist SDA/SCL wires, check pull-ups |
| Gyro reads 6–7 dps at rest | Normal for these chips; `process` removes it using the still start |
| `py` not found | Use `python`, or reinstall Python with "Add to PATH" |

## 9. Safety and ethics

Get ethics approval before recording anyone outside your research team. Use a closed, supervised area for anything near vehicles, with the person well clear of the lane. The MobiSys call asks authors to identify text written with AI assistance.

---

## 10. EEG acquisition update (JOGHEARDS)

For the current frontal EEG module, use the revised `eeg_record.py` and `align.py` described in `README_EEG_SYNC.md`. The EEG analysis file must contain only `eeg1_uV` (Fp1 / Cyton CH1) and `eeg2_uV` (Fp2 / Cyton CH2). Cyton CH3–CH8 are disabled by default. The former default CH8 differential horizontal-EOG configuration is not used.

The ESP32 sync bit is stored separately in `sync.csv`; it is not an EEG feature and does not constitute multimodal fusion. Run `align.py` after every paired recording and require `RESULT : PASS` before time-aligned analysis. Record the actual reference and bias/ground electrode wiring in `eeg_meta.json`; do not rely on the conflicting reference/bias descriptions in older notes.

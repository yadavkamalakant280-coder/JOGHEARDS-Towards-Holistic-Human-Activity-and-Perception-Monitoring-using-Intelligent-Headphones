#!/usr/bin/env python3
"""
sensor_tool.py - ONE Python tool for the ESP32 wearable with 4 x INMP441 microphones and 2 IMUs.
It works with the Arduino sketch wifi_stream/wifi_stream.ino (firmware v6). Needs numpy; `sim` also needs scipy.

    py sensor_tool.py record  --label S01_lab_still_nomusic_cal_01 --seconds 60 --mode both
    py sensor_tool.py check   recordings\\<session folder>
    py sensor_tool.py process recordings\\<session folder>
    py sensor_tool.py sim

record   Receive the ESP32 stream over Wi-Fi (UDP) and save one session folder: audio.wav, audio_blocks.csv, levels.csv,
         bands_live.csv, imu.csv, status.csv, metadata.json (+ optional hotkey events.csv and trial.json).
         --mode raw (16 kHz audio) | bands (band levels only, about 5 kB/s) | both
check    Pass/fail quality gate for one session (label-free by default). Run it after every session.
process  Label-free data products: markers.csv (claps, chirp, IMU taps), motion_state.csv (still / walking / other
         motion from the IMU), bands.csv (band levels, bearing, GCC-PHAT) and summary.json.
sim      Simulation of how well the path angle and time to closest approach can be recovered (no hardware).

Run `py sensor_tool.py <command> -h` for every option of a command. Sound level units: band levels are dB re 1 LSB^2
of the 16-bit signal; broadband levels are dBFS = 20*log10(RMS/32768).
"""
import argparse
import csv
import json
import math
import os
import re
import socket
import struct
import sys
import tempfile
import time
import wave
import zipfile
from collections import deque
from datetime import datetime

import numpy as np

TOOL_VERSION = "1.0"



# ====================================================================================================
# COMMON / record: packet format and session writer
# ====================================================================================================
# ---------------------------------------------------------------- packet format (version 5)
SYNC = b"\xA5\x5A"
PKT_VERSION = 5
HDR = struct.Struct("<BBBBIqH")                 # 18 bytes
AUDIO_HDR = struct.Struct("<IHBBq")             # 16 bytes
IMU_PAY = struct.Struct("<IIBBH14hBBBB")        # 44 bytes
STATUS_PAY = struct.Struct("<14Ii3Ii4I")        # 92 bytes
INFO_PAY = struct.Struct("<IIBBBBHHI16sBBBBBBH")  # 44 bytes
BANDS_PAY = struct.Struct("<IHBB8h")            # 24 bytes
assert (HDR.size, AUDIO_HDR.size, IMU_PAY.size, STATUS_PAY.size, INFO_PAY.size, BANDS_PAY.size) == (18, 16, 44, 92, 44, 24)
MAX_PAYLOAD = 4096
T_AUDIO, T_IMU, T_STATUS, T_INFO, T_BANDS = 1, 2, 3, 4, 5
BAND_NAMES = ["100_500", "500_4000"]
MODE_NAMES = {0: "raw", 1: "bands", 2: "both"}
CMD_PORT = 5006                                 # ESP32 listens here for HELLO / STOP
HALF = 1 << 31

STATUS_FIELDS = ["uptime_ms", "audioBlocks", "isrBlocks0", "isrBlocks1", "dmaOvf0", "dmaOvf1",
                 "i2sReadErr", "tsMissing", "imuSamples", "imuMissed", "i2cErrL", "i2cErrR",
                 "ringDrops", "ringMaxBytes", "offsetUs_x10",
                 "udpDatagrams", "udpSendErr", "wifiDrops", "rssi",
                 "imuCorruptL", "imuCorruptR", "imuRetries", "imuBusResets"]
CHANNELS = ["Mic1_front", "Mic2_back", "Mic3_left_ear", "Mic4_right_ear"]
IMU_AXES = ["ax", "ay", "az", "temp", "gx", "gy", "gz"]
IMU_QUALITY = {0: "valid", 1: "i2c_fail", 2: "corrupt_esp32", 3: "corrupt_logger", 4: "stale_repeat"}
WHO_AM_I = {0x68: "MPU-6050", 0x70: "MPU-6500", 0x71: "MPU-9250", 0x73: "MPU-9255"}

DC_ALPHA = 0.01          # slow DC tracker: ~1 s time constant at 100 blocks per second
DB_FLOOR_RMS = 0.5       # RMS floor (LSB) before taking the logarithm, same as the firmware display

# Hotkeys -> event names (events.csv). Pedestrian state keys also change the logged state.
EVENT_KEYS = {
    "b": "begin_trial", "e": "end_trial",
    "a": "approach_start", "p": "closest_passage", "r": "recede_end",
    "n": "no_source_marker", "k": "sync_clap",
    "0": "ped_standing", "1": "ped_walking", "2": "ped_fast_walking",
    "3": "ped_walking_head_turn", "4": "ped_stopping",
    "h": "toggle_head_turn", "m": "toggle_music", "u": "toggle_invalid",
}
KEY_HELP = ("Hotkeys:  b begin trial   e end trial   a approach start   p closest passage   r recede end\n"
            "          n no-source marker   k sync clap   h head turn on/off   m music on/off\n"
            "          u mark invalid on/off   0 standing  1 walking  2 fast walking  3 walking+head turns  4 stopping\n"
            "          Esc stop recording")


def _crc_table():
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) if (c & 0x8000) else (c << 1)
        table.append(c & 0xFFFF)
    return table


CRC_TABLE = _crc_table()


def crc16(data):
    c = 0xFFFF
    for b in data:
        c = ((c << 8) & 0xFFFF) ^ CRC_TABLE[((c >> 8) ^ b) & 0xFF]
    return c


def parse_datagram(data, stats):
    """Each UDP datagram holds one or more whole packets. Returns a list of (type, seq, t_us, payload)."""
    out = []
    i = 0
    n = len(data)
    while i + HDR.size + 2 <= n:
        if data[i:i + 2] != SYNC:
            stats["bad_datagrams"] += 1
            break
        _, _, typ, ver, seq, t_us, ln = HDR.unpack_from(data, i)
        end = i + HDR.size + ln
        if ln > MAX_PAYLOAD or end + 2 > n:
            stats["bad_datagrams"] += 1
            break
        (crc_rx,) = struct.unpack_from("<H", data, end)
        if crc16(data[i:end]) != crc_rx:
            stats["crc_errors"] += 1
            break
        if ver != PKT_VERSION:
            stats["version_mismatch"] = stats.get("version_mismatch", 0) + 1
        out.append((typ, seq, t_us, bytes(data[i + HDR.size:end])))
        i = end + 2
    return out


def level_bearing(db, az_deg):
    """Level-weighted vector sum over the mic azimuths (0 = front, +90 = right).
    Returns (bearing_deg, confidence 0..1). Head frame, not stabilised by the gyros."""
    w = 10.0 ** (np.asarray(db, dtype=np.float64) / 20.0)
    az = np.deg2rad(np.asarray(az_deg, dtype=np.float64))
    vx = float(np.sum(w * np.cos(az)))
    vy = float(np.sum(w * np.sin(az)))
    s = float(np.sum(w))
    return math.degrees(math.atan2(vy, vx)), (math.hypot(vx, vy) / s if s > 0 else 0.0)


# ---------------------------------------------------------------- session
class Session:
    def __init__(self, folder, label, spl_offset_db=120.0, mic_az=(0.0, 180.0, -90.0, 90.0),
                 music_on=False):
        self.folder = folder
        self.label = label
        self.spl_offset_db = spl_offset_db
        self.mic_az = list(mic_az)
        self.wav = None
        self.rate = None
        self.frames_written = 0
        self.zero_filled = 0
        self.first_index = None
        self.next_index = None
        self.audio_gaps = []
        self.late_audio = 0
        self.packets = 0
        self.bad_payloads = 0
        self.last_seq = None
        self.seq_lost = 0
        self.seq_late = 0
        self.seq_gap_events = []
        self.info = None
        self.status_first = None
        self.status_last = None
        self.clock_pairs = []                       # (esp t_us, pc unix time) from status packets
        self.imu_rows = 0
        self.imu_file = None
        self.imu_csv = None
        self.imu_prev = [None, None]                # last valid raw tuple per IMU (stale check)
        self.imu_q_counts = [dict.fromkeys(IMU_QUALITY, 0), dict.fromkeys(IMU_QUALITY, 0)]
        self.offsets = []
        self.first_audio_t = None
        self.pc_first_packet = None
        self.last_audio = None                      # (esp t_us of block end, pc receive time)

        # intensity state
        self.dc = None
        self.sec_ms = []                            # per-block mean squares for the 1 s console line
        self.hist = deque()                         # (esp seconds, overall dB) for dL/dt
        self.band_file = None                       # bands_live.csv (created on the first BANDS packet)
        self.band_csv = None
        self.band_rows = 0
        self.band_next_index = None
        self.band_gaps = []
        self.band_lost_blocks = 0
        self.band_first_t = None
        self.band_last_t = None
        self.hist_band = deque()                    # (esp seconds, overall 500-4000 Hz dB) for dL/dt
        self.sec_band = []
        self.band_sum_pow = np.zeros((2, 4))
        self.band_blocks = 0
        self.level_sum_ms = np.zeros(4)
        self.level_blocks = 0

        # event state
        self.event_id = 0
        self.trial_counter = 0
        self.in_trial = False
        self.ped_state = "unknown"
        self.music = bool(music_on)
        self.head_turn = False
        self.invalid = False
        self.event_count = 0

        def opener(name, header):
            f = open(os.path.join(folder, name), "w", newline="")
            w = csv.writer(f)
            w.writerow(header)
            return f, w

        self.blocks_file, self.blocks = opener(
            "audio_blocks.csv", ["sample_index", "frames", "t_i2s0_end_us", "t_i2s1_end_us", "flags", "t_pc_unix"])
        self.status_file, self.status = opener("status.csv", ["t_us", "t_pc_unix"] + STATUS_FIELDS)
        self.levels_file, self.levels = opener(
            "levels.csv",
            ["t_us", "sample_index_end"]
            + [f"rms_dbfs_m{i}" for i in range(1, 5)] + [f"peak_dbfs_m{i}" for i in range(1, 5)]
            + [f"clip_m{i}" for i in range(1, 5)]
            + ["level_all_dbfs", "bearing_deg", "bearing_conf", "trial_id", "marked_invalid"])
        self.events_file, self.events = opener(
            "events.csv",
            ["event_id", "trial_id", "t_pc_unix", "t_esp_us_est", "audio_sample_index_est", "event_type",
             "key", "ped_state", "music", "head_turn", "marked_invalid", "source"])

    # ------------------------------------------------------------ packets
    def handle(self, typ, seq, t_us, payload, t_pc):
        if self.pc_first_packet is None:
            self.pc_first_packet = (t_pc, t_us)
        self.packets += 1
        if self.last_seq is None:
            self.last_seq = seq
        else:
            diff = (seq - self.last_seq) & 0xFFFFFFFF
            if diff == 0 or diff >= HALF:          # duplicate or arrived late (out of order)
                self.seq_late += 1
            else:
                if diff > 1:
                    self.seq_lost += diff - 1
                    if len(self.seq_gap_events) < 500:
                        self.seq_gap_events.append({"after_seq": self.last_seq, "missing": diff - 1})
                self.last_seq = seq

        expected = {T_IMU: IMU_PAY.size, T_STATUS: STATUS_PAY.size, T_INFO: INFO_PAY.size,
                    T_BANDS: BANDS_PAY.size}.get(typ)
        if expected is not None and len(payload) != expected:
            if self.bad_payloads == 0:
                print(f"WARNING: packet type {typ} has {len(payload)} bytes, expected {expected}. "
                      f"Firmware and logger versions differ - upload the matching wifi_stream.ino (v6).")
            self.bad_payloads += 1
            return

        if typ == T_AUDIO:
            self.on_audio(t_us, payload, t_pc)
        elif typ == T_IMU:
            self.on_imu(t_us, payload)
        elif typ == T_STATUS:
            vals = STATUS_PAY.unpack(payload)
            d = dict(zip(STATUS_FIELDS, vals))
            if self.status_first is None:
                self.status_first = d
            self.status_last = d
            self.clock_pairs.append((t_us, t_pc))
            self.status.writerow([t_us, f"{t_pc:.6f}"] + list(vals))
        elif typ == T_BANDS:
            self.on_bands(t_us, payload)
        elif typ == T_INFO and self.info is None:
            (sr, cr, ch, imu_en, bs0, bs1, taps, fpp, baud, fw, whoL, whoR, sda, scl,
             smode, nbands, _res) = INFO_PAY.unpack(payload)
            self.info = {"stream_rate_hz": sr, "capture_rate_hz": cr, "channels": ch,
                         "imu_enabled": bool(imu_en), "bit_shift_i2s0": bool(bs0),
                         "bit_shift_i2s1": bool(bs1), "fir_taps": taps,
                         "frames_per_packet": fpp, "transport": "wifi-udp" if baud == 0 else f"serial {baud}",
                         "firmware": fw.split(b"\0")[0].decode(errors="replace"),
                         "imu_L_whoami": whoL, "imu_R_whoami": whoR,
                         "imu_L_chip": WHO_AM_I.get(whoL, "not detected" if whoL == 0 else f"unknown (0x{whoL:02X})"),
                         "imu_R_chip": WHO_AM_I.get(whoR, "not detected" if whoR == 0 else f"unknown (0x{whoR:02X})"),
                         "i2c_sda_gpio": sda, "i2c_scl_gpio": scl,
                         "stream_mode_at_start": MODE_NAMES.get(smode, str(smode)), "n_bands": nbands}

    def on_audio(self, t_us, payload, t_pc):
        idx, frames, ch, flags, t1 = AUDIO_HDR.unpack_from(payload, 0)
        if len(payload) < AUDIO_HDR.size + frames * ch * 2:
            self.bad_payloads += 1
            return
        samples = np.frombuffer(payload, dtype="<i2", count=frames * ch, offset=AUDIO_HDR.size)
        if self.wav is None:
            self.rate = self.info["stream_rate_hz"] if self.info else frames * 100
            self.wav = wave.open(os.path.join(self.folder, "audio.wav"), "wb")
            self.wav.setnchannels(ch)
            self.wav.setsampwidth(2)
            self.wav.setframerate(self.rate)
            self.first_index = idx
            self.next_index = idx
            self.first_audio_t = t_us
        diff = (idx - self.next_index) & 0xFFFFFFFF
        if diff >= HALF:                 # older than what we already wrote (late packet): skip it
            self.late_audio += 1
            return
        if diff > 0:                     # lost audio: fill with silence to keep the timeline exact
            if diff < self.rate * 60:
                self.wav.writeframes(np.zeros(diff * ch, dtype="<i2").tobytes())
                self.zero_filled += diff
                self.frames_written += diff
            if len(self.audio_gaps) < 500:
                self.audio_gaps.append({"at_index": self.next_index, "missing_frames": diff})
        self.wav.writeframes(samples.tobytes())
        self.frames_written += frames
        self.next_index = (idx + frames) & 0xFFFFFFFF
        self.blocks.writerow([idx, frames, t_us, t1, flags, f"{t_pc:.6f}"])
        self.offsets.append(t1 - t_us)
        self.last_audio = (t_us, t_pc)
        if ch == 4:
            self._levels(samples.reshape(frames, ch), t_us, (idx + frames - 1) & 0xFFFFFFFF)

    def _levels(self, block, t_us, idx_end):
        x = block.astype(np.float64)
        mean = x.mean(axis=0)
        self.dc = mean if self.dc is None else self.dc + DC_ALPHA * (mean - self.dc)
        y = x - self.dc
        ms = (y * y).mean(axis=0)
        rms = np.sqrt(ms)
        peak = np.abs(y).max(axis=0)
        clip = (np.abs(x) >= 32767).sum(axis=0)
        db = 20.0 * np.log10(np.maximum(rms, DB_FLOOR_RMS) / 32768.0)
        pk = 20.0 * np.log10(np.maximum(peak, DB_FLOOR_RMS) / 32768.0)
        all_db = 10.0 * np.log10(max(float(ms.mean()), DB_FLOOR_RMS ** 2) / 32768.0 ** 2)
        bearing, conf = level_bearing(db, self.mic_az)
        self.levels.writerow(
            [t_us, idx_end] + [f"{v:.2f}" for v in db] + [f"{v:.2f}" for v in pk] + [int(c) for c in clip]
            + [f"{all_db:.2f}", f"{bearing:.1f}", f"{conf:.3f}", self.current_trial(), int(self.invalid)])
        self.sec_ms.append(ms)
        self.level_sum_ms += ms
        self.level_blocks += 1
        t_s = t_us / 1e6
        self.hist.append((t_s, all_db))
        while self.hist and t_s - self.hist[0][0] > 3.0:
            self.hist.popleft()

    def on_bands(self, t_us, payload):
        v = BANDS_PAY.unpack(payload)
        idx, frames, _nb, flags = v[0], v[1], v[2], v[3]
        cdb = np.array(v[4:12], dtype=np.float64).reshape(2, 4) / 100.0      # dB re 1 LSB^2, [band][mic]
        if self.band_csv is None:
            self.band_file = open(os.path.join(self.folder, "bands_live.csv"), "w", newline="")
            self.band_csv = csv.writer(self.band_file)
            self.band_csv.writerow(["t_us", "sample_index", "flags"]
                                   + [f"b{n}_m{i}" for n in BAND_NAMES for i in range(1, 5)]
                                   + ["bearing_deg", "bearing_conf", "trial_id", "marked_invalid"])
        if self.band_next_index is not None:
            diff = (idx - self.band_next_index) & 0xFFFFFFFF
            if diff >= HALF:                 # late or duplicate block
                return
            if diff > 0:
                lost = max(diff // max(frames, 1), 1)
                self.band_lost_blocks += lost
                if len(self.band_gaps) < 500:
                    self.band_gaps.append({"at_index": self.band_next_index, "missing_blocks": lost})
        self.band_next_index = (idx + frames) & 0xFFFFFFFF
        bearing, conf = level_bearing(cdb[1], self.mic_az)       # 500-4000 Hz levels
        self.band_csv.writerow([t_us, idx, flags] + [f"{x:.2f}" for x in cdb.reshape(-1)]
                               + [f"{bearing:.1f}", f"{conf:.3f}", self.current_trial(), int(self.invalid)])
        self.band_rows += 1
        if self.band_first_t is None:
            self.band_first_t = t_us
        self.band_last_t = t_us
        pw = 10.0 ** (cdb / 10.0)
        self.band_sum_pow += pw
        self.band_blocks += 1
        self.sec_band.append(cdb)
        t_s = t_us / 1e6
        self.hist_band.append((t_s, 10.0 * math.log10(float(pw[1].mean()))))
        while self.hist_band and t_s - self.hist_band[0][0] > 3.0:
            self.hist_band.popleft()

    def take_levels(self):
        """Last second: (per-mic levels, loudest-mic index, bearing, confidence, unit label), or None.
        Uses the raw-audio levels when present, otherwise the 500-4000 Hz band levels from the ESP32."""
        res = None
        if self.sec_ms:
            ms = np.mean(self.sec_ms, axis=0)
            db = 20.0 * np.log10(np.maximum(np.sqrt(ms), DB_FLOOR_RMS) / 32768.0)
            bearing, conf = level_bearing(db, self.mic_az)
            res = (db, int(np.argmax(db)), bearing, conf, "dBFS")
        elif self.sec_band:
            pw = np.mean([10.0 ** (b[1] / 10.0) for b in self.sec_band], axis=0)
            db = 10.0 * np.log10(pw)
            bearing, conf = level_bearing(db, self.mic_az)
            res = (db, int(np.argmax(db)), bearing, conf, "500-4k dB")
        self.sec_ms = []
        self.sec_band = []
        return res

    @staticmethod
    def _trend(hist):
        if len(hist) < 50:
            return None
        t_end = hist[-1][0]
        pts = [(t, v) for t, v in hist if t_end - t <= 2.0]
        if len(pts) < 50:
            return None
        t = np.array([p[0] for p in pts]) - pts[0][0]
        v = np.array([p[1] for p in pts])
        return float(np.polyfit(t, v, 1)[0])

    def trend_db_per_s(self):
        """Overall level slope (dB/s) over the last 2 s (raw-audio level, else 500-4000 Hz band), or None."""
        t = self._trend(self.hist)
        return t if t is not None else self._trend(self.hist_band)

    def on_imu(self, t_us, payload):
        vals = IMU_PAY.unpack(payload)
        imu_index, audio_idx, ok = vals[0], vals[1], vals[2]
        raw = vals[5:19]
        q_fw = (vals[19], vals[20])
        retries = vals[21]
        if self.imu_csv is None:
            self.imu_file = open(os.path.join(self.folder, "imu.csv"), "w", newline="")
            self.imu_csv = csv.writer(self.imu_file)
            self.imu_csv.writerow(["imu_index", "t_us", "audio_sample_index", "okL", "okR", "qL", "qR", "retries"]
                                  + ["L_" + n for n in IMU_AXES] + ["R_" + n for n in IMU_AXES])
        codes = []
        for side in (0, 1):
            r = tuple(raw[7 * side: 7 * side + 7])
            if q_fw[side] in (1, 2):
                code = q_fw[side]
            elif r[4] == -1 and r[5] == -1 and r[6] == -1:      # all three gyro words = -1: truncated read
                code = 3
            elif self.imu_prev[side] is not None and r == self.imu_prev[side]:
                code = 4
            else:
                code = 0
            if code in (0, 4):
                self.imu_prev[side] = r
            self.imu_q_counts[side][code] += 1
            codes.append(code)
        self.imu_csv.writerow([imu_index, t_us, audio_idx, ok & 1, (ok >> 1) & 1, codes[0], codes[1], retries]
                              + list(raw))
        self.imu_rows += 1

    # ------------------------------------------------------------ events
    def current_trial(self):
        return self.trial_counter if self.in_trial else 0

    def esp_estimate(self, t_pc):
        """Estimate the ESP32 clock and audio sample index at PC time t_pc from the latest audio packet."""
        if self.last_audio is None or self.rate is None or self.next_index is None:
            return None, None
        t_us, t_recv = self.last_audio
        dt = t_pc - t_recv
        return t_us + dt * 1e6, (self.next_index - 1) + dt * self.rate

    def add_event(self, event_type, key="", t_pc=None, source="hotkey"):
        t_pc = time.time() if t_pc is None else t_pc
        if event_type == "begin_trial":
            self.trial_counter += 1
            self.in_trial = True
        elif event_type == "end_trial":
            trial_for_row = self.current_trial()
            self.in_trial = False
        elif event_type.startswith("ped_"):
            self.ped_state = event_type[4:]
        elif event_type == "toggle_music":
            self.music = not self.music
        elif event_type == "toggle_invalid":
            self.invalid = not self.invalid
        elif event_type == "toggle_head_turn":
            self.head_turn = not self.head_turn
        trial_id = trial_for_row if event_type == "end_trial" else self.current_trial()
        t_esp, idx_est = self.esp_estimate(t_pc)
        self.event_id += 1
        self.event_count += 1
        self.events.writerow([self.event_id, trial_id, f"{t_pc:.6f}",
                              "" if t_esp is None else f"{t_esp:.0f}",
                              "" if idx_est is None else f"{idx_est:.0f}",
                              event_type, key, self.ped_state, int(self.music), int(self.head_turn),
                              int(self.invalid), source])
        return {"id": self.event_id, "trial": trial_id, "type": event_type}

    def flush(self):
        for f in (self.blocks_file, self.status_file, self.levels_file, self.events_file, self.imu_file, self.band_file):
            if f:
                f.flush()

    # ------------------------------------------------------------ end of session
    def clock_fit(self):
        if len(self.clock_pairs) < 10:
            return None
        x = np.array([p[0] for p in self.clock_pairs], dtype=np.float64) / 1e6      # ESP seconds
        y = np.array([p[1] for p in self.clock_pairs], dtype=np.float64)            # PC seconds
        slope, intercept = np.polyfit(x - x[0], y - y[0], 1)
        resid = (y - y[0]) - (slope * (x - x[0]) + intercept)
        return {"pairs": len(x), "drift_ppm_pc_vs_esp": round((slope - 1.0) * 1e6, 1),
                "residual_std_ms": round(float(resid.std()) * 1000, 2),
                "note": "residual is dominated by UDP/Wi-Fi arrival jitter; use sync_clap events for exact alignment"}

    def close(self, stats, pc_start, pc_end, esp_addr):
        if self.wav:
            self.wav.close()
        for f in (self.blocks_file, self.status_file, self.levels_file, self.events_file, self.imu_file, self.band_file):
            if f:
                f.close()
        off = np.array(self.offsets, dtype=np.float64) if self.offsets else None
        fw_problems = []
        if self.status_last and self.status_first:
            for k in ("dmaOvf0", "dmaOvf1", "i2sReadErr", "tsMissing", "ringDrops", "wifiDrops"):
                delta = self.status_last[k] - self.status_first[k]
                if delta > 0:
                    fw_problems.append(f"{k} +{delta}")
        expected = self.packets + self.seq_lost
        chipL = self.info["imu_L_chip"] if self.info else None
        chipR = self.info["imu_R_chip"] if self.info else None
        temp_note = ("MPU-6500/9250: raw/333.87 + 21 C;  MPU-6050: raw/340 + 36.53 C")
        imu_quality = {}
        for side, name in ((0, "L"), (1, "R")):
            c = self.imu_q_counts[side]
            n = sum(c.values())
            imu_quality[name] = {IMU_QUALITY[k]: c[k] for k in IMU_QUALITY}
            imu_quality[name]["samples"] = n
            imu_quality[name]["usable_percent"] = round(100.0 * (c[0] + c[4]) / n, 3) if n else None
        mean_ms = (self.level_sum_ms / self.level_blocks) if self.level_blocks else None
        session_db = (20.0 * np.log10(np.maximum(np.sqrt(mean_ms), DB_FLOOR_RMS) / 32768.0)).round(2).tolist() \
            if mean_ms is not None else None
        meta = {
            "label": self.label,
            "logger_version": "5",
            "pc_start": datetime.fromtimestamp(pc_start).isoformat(timespec="seconds"),
            "pc_end": datetime.fromtimestamp(pc_end).isoformat(timespec="seconds"),
            "esp32_address": esp_addr,
            "firmware": self.info,
            "audio": {
                "file": "audio.wav" if self.wav else None,
                "sample_rate_hz": self.rate,
                "channels": CHANNELS,
                "bits": 16,
                "frames_written": self.frames_written,
                "duration_s": round(self.frames_written / self.rate, 3) if self.rate else 0,
                "first_sample_index": self.first_index,
                "zero_filled_frames": self.zero_filled,
                "late_packets_skipped": self.late_audio,
                "gaps": self.audio_gaps,
                "filter_delay_capture_samples": ((self.info["fir_taps"] - 1) // 2)
                    if (self.info and self.info["fir_taps"]) else 0,
                "timestamp_meaning": "audio_blocks.csv t_i2s0_end_us = esp_timer time of the LAST "
                                     "sample of each packet",
            },
            "levels": {
                "file": "levels.csv",
                "definition": "dBFS = 20*log10(RMS/32768) of the 16-bit signal per 10 ms block after removing a slow "
                              "running DC estimate (about 1 s time constant). A full-scale sine reads about -3 dBFS. "
                              "level_all_dbfs = 10*log10(mean of the four mean-squares).",
                "spl_offset_db": self.spl_offset_db,
                "spl_note": "Approximate dB SPL = dBFS + spl_offset_db. 120 follows the INMP441 datasheet nominal "
                            "sensitivity (about -26 dBFS at 94 dB SPL); the dBFS convention leaves roughly +-3 dB, "
                            "and each mic differs by about +-1 dB. Calibrate with a reference calibrator for absolute "
                            "SPL. Differences between mics and changes over time (dL/dt) do not need it.",
                "session_mean_dbfs_per_mic": session_db,
                "bearing_method": "level-weighted vector sum over mic azimuths (0 deg = front, +90 = right), "
                                  "head frame, not gyro-stabilised; a crude indicator only",
                "mic_azimuth_deg": self.mic_az,
            },
            "bands": {
                "file": "bands_live.csv" if self.band_rows else None,
                "rows": self.band_rows,
                "duration_s": round((self.band_last_t - self.band_first_t) / 1e6, 3)
                    if self.band_first_t is not None else 0,
                "lost_blocks": self.band_lost_blocks,
                "gaps": self.band_gaps,
                "bands_hz": [[100, 500], [500, 4000]],
                "unit": "dB re 1 LSB^2 of the 16-bit signal (mean-square over a 10 ms block); columns b100_500_m1..m4 "
                        "and b500_4000_m1..m4. Cascaded 2nd-order Butterworth high-pass + low-pass, so the band edges "
                        "are -3 dB points and the two bands overlap near 500 Hz.",
                "session_mean_db": (10.0 * np.log10(self.band_sum_pow / self.band_blocks)).round(2).tolist()
                    if self.band_blocks else None,
            },
            "timing": {
                "first_audio_t_us": self.first_audio_t,
                "pc_unix_time_at_first_packet": self.pc_first_packet[0] if self.pc_first_packet else None,
                "esp_t_us_at_first_packet": self.pc_first_packet[1] if self.pc_first_packet else None,
                "i2s1_minus_i2s0_us_mean": round(float(off.mean()), 2) if off is not None else None,
                "i2s1_minus_i2s0_us_min": int(off.min()) if off is not None else None,
                "i2s1_minus_i2s0_us_max": int(off.max()) if off is not None else None,
                "clock_fit": self.clock_fit(),
            },
            "integrity": {
                "packets_received": self.packets,
                "packets_lost": self.seq_lost,
                "loss_percent": round(100.0 * self.seq_lost / expected, 3) if expected else 0,
                "packets_late_or_duplicate": self.seq_late,
                "crc_errors": stats["crc_errors"],
                "bad_datagrams": stats["bad_datagrams"],
                "version_mismatch_packets": stats.get("version_mismatch", 0),
                "bad_payloads": self.bad_payloads,
                "gap_events": self.seq_gap_events,
                "firmware_problems": fw_problems,
            },
            "firmware_status_last": self.status_last,
            "imu": {"samples": self.imu_rows, "file": "imu.csv" if self.imu_rows else None,
                    "rate_hz": 100, "chip_L": chipL, "chip_R": chipR,
                    "accel_range_g": 4, "accel_counts_per_g": 8192,
                    "gyro_range_dps": 500, "gyro_counts_per_dps": 65.5,
                    "temp_formula": temp_note,
                    "axes_note": "raw sensor axes, not calibrated (remove gyro bias and accel offsets later)",
                    "quality_codes": {str(k): v for k, v in IMU_QUALITY.items()},
                    "quality": imu_quality,
                    "time": "t_us = esp_timer time of the read (same clock as audio); audio_sample_index = audio "
                            "sample being captured at that moment"},
            "events": {"file": "events.csv", "count": self.event_count, "trials": self.trial_counter},
        }
        with open(os.path.join(self.folder, "metadata.json"), "w") as f:
            json.dump(meta, f, indent=2)
        return meta, fw_problems


# ---------------------------------------------------------------- keyboard (hotkeys)
class KeyReader:
    """Non-blocking single-key reader: msvcrt on Windows, cbreak mode on Linux/macOS terminals."""

    def __init__(self, enabled=True):
        self.enabled = enabled
        self.mode = None
        self._old = None

    def __enter__(self):
        if not self.enabled:
            return self
        try:
            import msvcrt  # noqa: F401
            self.mode = "win"
        except ImportError:
            if sys.stdin.isatty():
                import termios
                import tty
                self._old = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin.fileno())
                self.mode = "posix"
        return self

    def __exit__(self, *exc):
        if self.mode == "posix" and self._old is not None:
            import termios
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old)

    def poll(self):
        keys = []
        if self.mode == "win":
            import msvcrt
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):      # arrow / function key: skip its second code
                    msvcrt.getwch()
                    continue
                keys.append(ch)
        elif self.mode == "posix":
            import select
            while select.select([sys.stdin], [], [], 0)[0]:
                ch = sys.stdin.read(1)
                if not ch:
                    break
                keys.append(ch)
        return keys


# ---------------------------------------------------------------- network helpers
def make_hello_socket(pc_ip):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    if pc_ip:
        s.bind((pc_ip, 0))       # send through the hotspot network card
    s.setblocking(False)
    return s


def send_hello(s, listen_port, esp_ip, pc_ip, mode=None):
    msg = f"HELLO {listen_port}".encode()
    mode_msg = f"MODE {mode.upper()}".encode() if mode else None
    targets = []
    if esp_ip:
        targets.append(esp_ip)
    if pc_ip:
        targets.append(pc_ip.rsplit(".", 1)[0] + ".255")
    targets.append("255.255.255.255")
    for t in targets:
        try:
            s.sendto(msg, (t, CMD_PORT))
            if mode_msg:
                s.sendto(mode_msg, (t, CMD_PORT))
        except OSError:
            pass


def send_stop(s, esp_addr):
    if esp_addr:
        try:
            s.sendto(b"STOP", (esp_addr, CMD_PORT))
        except OSError:
            pass


# ---------------------------------------------------------------- main
def parse_record_args(argv=None):
    ap = argparse.ArgumentParser(prog="sensor_tool.py record", description="Record a sound-intensity + motion session from the ESP32 over Wi-Fi (UDP).")
    ap.add_argument("--label", default="session", help="short name, e.g. dir_001")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this many seconds (0 = until Esc/Ctrl+C)")
    ap.add_argument("--port", type=int, default=5005, help="UDP port this PC listens on (must match PC_UDP_PORT)")
    ap.add_argument("--pc-ip", default=None, help="this PC's hotspot IPv4 address from ipconfig (optional)")
    ap.add_argument("--esp", default=None, help="ESP32 IP from the Serial Monitor (optional)")
    ap.add_argument("--out", default="recordings", help="parent folder for sessions")
    ap.add_argument("--keep-streaming", action="store_true", help="do not send STOP to the ESP32 at the end")
    ap.add_argument("--no-keys", action="store_true", help="disable the hotkeys")
    ap.add_argument("--mode", default="raw", choices=["raw", "bands", "both"],
                    help="what the ESP32 streams: raw audio (default), only band levels (field mode, ~5 kB/s), or both")
    ap.add_argument("--spl-offset-db", type=float, default=120.0,
                    help="dB added to dBFS for an approximate dB SPL (INMP441 nominal; see metadata.json)")
    ap.add_argument("--mic-azimuths", default="0,180,-90,90",
                    help="azimuth of Mic1..Mic4 in degrees, 0 = front, +90 = right (default: front,back,left ear,right ear)")
    g = ap.add_argument_group("scenario (written to trial.json; no vehicle information is recorded)")
    g.add_argument("--subject", default="unknown", help="pseudonymous subject id, e.g. S01")
    g.add_argument("--site", default="unknown",
                   choices=["road", "closed_road", "park", "college", "indoor", "other", "unknown"])
    g.add_argument("--surface", default="unknown", help="e.g. asphalt, concrete, grass")
    g.add_argument("--wind", default="unknown", choices=["calm", "light", "strong", "unknown"])
    g.add_argument("--weather", default="unknown", help="free text, e.g. dry, light rain")
    g.add_argument("--ped-state", default="unknown",
                   choices=["standing", "walking", "fast_walking", "walking_head_turn", "stopping", "unknown"])
    g.add_argument("--head-motion", default="unknown", choices=["none", "natural", "scripted", "unknown"])
    g.add_argument("--music", default="unknown", choices=["off", "on", "unknown"])
    g.add_argument("--direction", default="unknown",
                   choices=["front", "rear", "left", "right", "none", "unknown"],
                   help="side the sound comes from, in the body/road frame (none = no source)")
    g.add_argument("--offset-m", type=float, default=None, help="lateral offset of the source path in metres, if known")
    g.add_argument("--notes", default="", help="free text")
    return ap.parse_args(argv)


def cmd_record(argv=None):
    args = parse_record_args(argv)
    try:
        mic_az = [float(v) for v in args.mic_azimuths.split(",")]
        if len(mic_az) != 4:
            raise ValueError
    except ValueError:
        print("--mic-azimuths needs four comma-separated numbers, e.g. 0,180,-90,90")
        sys.exit(1)

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    try:
        rx.bind(("0.0.0.0", args.port))
    except OSError as e:
        print(f"Could not listen on UDP port {args.port}: {e}")
        print("Is another logger window still running? Close it and try again.")
        sys.exit(1)
    rx.settimeout(0.05)
    try:
        hello = make_hello_socket(args.pc_ip)
    except OSError as e:
        print(f"Could not use --pc-ip {args.pc_ip}: {e}. Check the address with ipconfig.")
        sys.exit(1)

    print(f"Listening on UDP port {args.port}. Looking for the ESP32 "
          f"(it streams to its PC_IP setting, and this logger also sends HELLO)...")
    stats = {"crc_errors": 0, "bad_datagrams": 0}
    pending = []
    pending_t = time.time()
    esp_addr = None
    t_wait = time.time()
    last_hello = 0
    while not pending:
        if time.time() - last_hello > 1.0:
            send_hello(hello, args.port, args.esp, args.pc_ip, args.mode)
            last_hello = time.time()
        try:
            reply, raddr = hello.recvfrom(256)
            if reply.startswith(b"HI"):
                print(f"ESP32 answered from {raddr[0]} ({reply.decode(errors='replace')})")
        except (BlockingIOError, OSError):
            pass
        try:
            data, addr = rx.recvfrom(65535)
            pending_t = time.time()
            pending = parse_datagram(data, stats)
            if pending:
                esp_addr = addr[0]
        except socket.timeout:
            pass
        if time.time() - t_wait > 15:
            print("No data from the ESP32 in 15 s. Check:")
            print("  1. Serial Monitor: does the ESP32 say 'Wi-Fi connected'?")
            print("  2. This PC is connected to the SAME phone hotspot (not LAN or other Wi-Fi).")
            print("  3. PC_IP in the firmware = this PC's IPv4 address from ipconfig.")
            print("  4. Windows Firewall allowed Python (Private AND Public networks).")
            sys.exit(1)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_label = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.label)
    folder = os.path.join(args.out, f"{stamp}_{safe_label}")
    os.makedirs(folder, exist_ok=True)
    trial = {
        "schema": "trial.json v1 (no vehicle information)",
        "label": args.label, "subject_id": args.subject, "site": args.site, "surface": args.surface,
        "wind": args.wind, "weather": args.weather, "ped_state_protocol": args.ped_state,
        "head_motion_protocol": args.head_motion, "music_condition": args.music,
        "source_direction": args.direction, "lateral_offset_m": args.offset_m, "notes": args.notes,
        "mic_azimuth_deg": mic_az, "spl_offset_db": args.spl_offset_db, "stream_mode": args.mode,
    }
    with open(os.path.join(folder, "trial.json"), "w") as f:
        json.dump(trial, f, indent=2)
    sess = Session(folder, args.label, spl_offset_db=args.spl_offset_db, mic_az=mic_az,
                   music_on=(args.music == "on"))
    if args.ped_state != "unknown":
        sess.ped_state = args.ped_state
    print(f"Receiving from ESP32 {esp_addr}. Recording to {folder}   (Esc or Ctrl+C to stop)")
    if not args.no_keys:
        print(KEY_HELP)

    pc_start = time.time()
    last_print = pc_start
    bytes_in = 0
    lost_prev = 0
    recv_prev = 0
    stop_requested = False
    try:
        with KeyReader(enabled=not args.no_keys) as keys:
            for p in pending:
                sess.handle(*p, pending_t)
            while True:
                try:
                    data, addr = rx.recvfrom(65535)
                    t_pc = time.time()
                    bytes_in += len(data)
                    for p in parse_datagram(data, stats):
                        sess.handle(*p, t_pc)
                except socket.timeout:
                    pass
                now = time.time()
                for ch in keys.poll():
                    if ch == "\x1b":
                        stop_requested = True
                    elif ch in EVENT_KEYS:
                        ev = sess.add_event(EVENT_KEYS[ch], ch, now)
                        print(f"  [event {ev['id']}] {ev['type']}  (trial {ev['trial']})")
                if now - last_hello > 2.0:                 # keep the ESP32 pointed at this PC
                    send_hello(hello, args.port, esp_addr, args.pc_ip, args.mode)
                    last_hello = now
                if now - last_print >= 1.0:
                    sess.flush()
                    lv = sess.take_levels()
                    if lv is None:
                        lv_txt = "level --"
                    else:
                        db, loud, bearing, conf, unit = lv
                        lv_txt = (unit + " " + " ".join(f"M{i + 1} {v:6.1f}" for i, v in enumerate(db))
                                  + f" | loudest M{loud + 1} | bearing {bearing:+5.0f} deg (conf {conf:.2f})")
                    trend = sess.trend_db_per_s()
                    trend_txt = "dL/dt  --" if trend is None else f"dL/dt {trend:+5.1f} dB/s"
                    st = sess.status_last or {}
                    bad_imu = (st.get("imuCorruptL", 0) + st.get("imuCorruptR", 0)
                               + st.get("i2cErrL", 0) + st.get("i2cErrR", 0))
                    got = sess.packets - recv_prev
                    lost = sess.seq_lost - lost_prev
                    loss_pct = 100.0 * lost / (got + lost) if (got + lost) else 0.0
                    recv_prev, lost_prev = sess.packets, sess.seq_lost
                    print(f"{now - pc_start:6.1f} s | {bytes_in / (now - last_print) / 1000:5.1f} kB/s | "
                          f"lost {lost:3d} ({loss_pct:4.1f}%) total {sess.seq_lost} | RSSI {st.get('rssi', '-')} | "
                          f"IMU bad {bad_imu} | {lv_txt} | {trend_txt} | trial {sess.current_trial()}")
                    bytes_in = 0
                    last_print = now
                if stop_requested or (args.seconds and now - pc_start >= args.seconds):
                    break
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        if not args.keep_streaming:
            send_stop(hello, esp_addr)

    pc_end = time.time()
    meta, fw_problems = sess.close(stats, pc_start, pc_end, esp_addr)

    integ = meta["integrity"]
    a = meta["audio"]
    print("\n=== session saved ===")
    print(f"folder        : {folder}")
    print(f"audio         : {a['duration_s']} s at {a['sample_rate_hz']} Hz, 4 channels")
    print(f"packets       : received {integ['packets_received']}, lost {integ['packets_lost']} "
          f"({integ['loss_percent']}%), late {integ['packets_late_or_duplicate']}, crc errors {integ['crc_errors']}")
    b = meta["bands"]
    if b["rows"]:
        print(f"band levels   : {b['rows']} blocks ({b['duration_s']} s), lost {b['lost_blocks']} blocks in {len(b['gaps'])} gaps")
    print(f"audio gaps    : {len(a['gaps'])}   zero-filled frames: {a['zero_filled_frames']} "
          f"({a['zero_filled_frames'] / (a['sample_rate_hz'] or 1):.3f} s)")
    print(f"I2S1-I2S0     : {meta['timing']['i2s1_minus_i2s0_us_mean']} us (mean)")
    cf = meta["timing"]["clock_fit"]
    if cf:
        print(f"clock fit     : PC vs ESP32 drift {cf['drift_ppm_pc_vs_esp']} ppm, residual {cf['residual_std_ms']} ms")
    if meta["levels"]["session_mean_dbfs_per_mic"]:
        print("mean level    : " + "  ".join(f"M{i + 1} {v:.1f}" for i, v in
                                              enumerate(meta["levels"]["session_mean_dbfs_per_mic"])) + " dBFS")
    if sess.imu_rows:
        for side in ("L", "R"):
            q = meta["imu"]["quality"][side]
            print(f"IMU-{side} quality  : {q['usable_percent']}% usable of {q['samples']} | "
                  f"i2c_fail {q['i2c_fail']}  corrupt {q['corrupt_esp32'] + q['corrupt_logger']}  "
                  f"stale {q['stale_repeat']}")
    print(f"events        : {meta['events']['count']} ({meta['events']['trials']} trials)")
    if meta["firmware_status_last"]:
        print(f"Wi-Fi signal  : {meta['firmware_status_last']['rssi']} dBm (end of session)")
    st0, st1 = sess.status_first, sess.status_last
    if st0 and st1 and integ["packets_lost"]:
        on_esp = (st1["wifiDrops"] - st0["wifiDrops"]) + (st1["ringDrops"] - st0["ringDrops"])
        in_air = max(integ["packets_lost"] - on_esp, 0)
        print(f"where lost    : {on_esp} on the ESP32 (Wi-Fi too busy for too long), "
              f"{in_air} between ESP32 and PC (radio)")
        print(f"busy retries  : {st1['udpSendErr'] - st0['udpSendErr']} (ESP32 waited for Wi-Fi; not losses)")
    if fw_problems:
        print(f"ESP32 side    : {', '.join(fw_problems)}")
    ok = (integ["packets_lost"] == 0 and integ["crc_errors"] == 0 and not a["gaps"]
          and not meta["bands"]["gaps"] and not fw_problems)
    if ok:
        print("RESULT        : OK - no data lost")
    else:
        why = []
        if integ["packets_lost"]:
            why.append(f"{integ['loss_percent']}% packets lost")
        if a["gaps"]:
            why.append(f"{len(a['gaps'])} audio gaps (filled with silence)")
        if meta["bands"]["gaps"]:
            why.append(f"{len(meta['bands']['gaps'])} band-level gaps")
        if integ["crc_errors"]:
            why.append(f"{integ['crc_errors']} CRC errors")
        if fw_problems:
            why.append("ESP32 counters: " + ", ".join(fw_problems))
        print("RESULT        : PROBLEM - " + "; ".join(why) + " (details in metadata.json)")


# ====================================================================================================
# process: label-free data products
# ====================================================================================================
FS_DEFAULT = 16000
WIN = 2048            # 128 ms
HOP = 1024            # 64 ms
BANDS = [(100.0, 500.0), (500.0, 4000.0)]
GCC_BAND = (300.0, 3500.0)
GCC_MAXLAG = 24


# ---------------------------------------------------------------- loading
def find_session(path):
    if os.path.isdir(path):
        return path, path
    if path.lower().endswith(".zip"):
        tmp = tempfile.mkdtemp()
        with zipfile.ZipFile(path) as z:
            z.extractall(tmp)
        for root, _, files in os.walk(tmp):
            if "metadata.json" in files:
                return root, os.path.dirname(os.path.abspath(path))
    sys.exit(f"No session folder with metadata.json found in {path}")


def read_numeric_csv(path):
    if not os.path.exists(path) or os.path.getsize(path) < 5:
        return None
    d = np.genfromtxt(path, delimiter=",", names=True)
    return d if d.size else None


def read_wav(path):
    with wave.open(path, "rb") as w:
        n, ch, fs = w.getnframes(), w.getnchannels(), w.getframerate()
        data = np.frombuffer(w.readframes(n), dtype="<i2").reshape(-1, ch)
    return data, fs


def level_bearing_vec(db, az_deg):
    w = 10.0 ** (np.asarray(db, dtype=np.float64) / 20.0)
    az = np.deg2rad(np.asarray(az_deg, dtype=np.float64))
    vx = np.sum(w * np.cos(az), axis=-1)
    vy = np.sum(w * np.sin(az), axis=-1)
    s = np.sum(w, axis=-1)
    return np.degrees(np.arctan2(vy, vx)), np.hypot(vx, vy) / np.maximum(s, 1e-12)


def rolling_median_prev(x, w, chunk=50000):
    """Median of the w values before each index (the first w values use what exists)."""
    out = np.empty_like(x)
    n = len(x)
    pad = np.concatenate([np.full(w, np.median(x[:w]) if n >= w else np.median(x)), x])
    for k in range(0, n, chunk):
        seg = pad[k: k + chunk + w]
        view = np.lib.stride_tricks.sliding_window_view(seg, w)[: min(chunk, n - k)]
        out[k: k + len(view)] = np.median(view, axis=1)
    return out


def rolling_median_centered(x, w, chunk=50000):
    h = w // 2
    pad = np.concatenate([np.full(h, x[0]), x, np.full(w - h - 1, x[-1])])
    out = np.empty_like(x)
    n = len(x)
    for k in range(0, n, chunk):
        seg = pad[k: k + chunk + w - 1]
        view = np.lib.stride_tricks.sliding_window_view(seg, w)[: min(chunk, n - k)]
        out[k: k + len(view)] = np.median(view, axis=1)
    return out


# ---------------------------------------------------------------- IMU: motion state
def imu_products(folder, meta, args):
    d = read_numeric_csv(os.path.join(folder, "imu.csv"))
    if d is None:
        return None
    cpg = meta["imu"].get("accel_counts_per_g", 8192)
    cpd = meta["imu"].get("gyro_counts_per_dps", 65.5)
    t = d["t_us"].astype(np.float64)
    t0, t1 = t[0], t[-1]
    grid = np.arange(t0, t1, 10_000.0)                       # uniform 100 Hz
    per_side = {}
    for s in "LR":
        q = d["q" + s]
        valid = np.isin(q, (0, 4))
        if valid.sum() < 50:
            continue
        acc = np.stack([d[f"{s}_{a}"] for a in ("ax", "ay", "az")], axis=1) / cpg
        gyr = np.stack([d[f"{s}_{a}"] for a in ("gx", "gy", "gz")], axis=1) / cpd
        a_i = np.stack([np.interp(grid, t[valid], acc[valid, k]) for k in range(3)], axis=1)
        g_i = np.stack([np.interp(grid, t[valid], gyr[valid, k]) for k in range(3)], axis=1)
        per_side[s] = {"acc": a_i, "gyr": g_i, "valid_t": t[valid]}
    if not per_side:
        return None
    # gyro bias from the quietest stretch (still: |a| std < 0.02 g and gyro std < 0.5 dps for >= 2 s)
    win = 100
    bias = {}
    src = "first still stretch"
    for s, v in per_side.items():
        an = np.linalg.norm(v["acc"], axis=1)
        cand = []
        for k in range(0, len(an) - 200, 50):
            seg = slice(k, k + 200)
            if an[seg].std() < 0.02 and v["gyr"][seg].std(axis=0).max() < 0.5:
                cand.append(v["gyr"][seg].mean(axis=0))
        if cand:
            bias[s] = np.median(np.array(cand), axis=0)
        else:
            src = "lowest-motion stretch (no still stretch found)"
            score = [np.linalg.norm(v["gyr"][k:k + 200].std(axis=0)) for k in range(0, len(an) - 200, 50)]
            k = int(np.argmin(score)) * 50
            bias[s] = v["gyr"][k:k + 200].mean(axis=0)
    # per-sample features
    a_norm = np.mean([np.linalg.norm(v["acc"], axis=1) for v in per_side.values()], axis=0)
    yaw = []
    gmag = []
    for s, v in per_side.items():
        g = v["gyr"] - bias[s]
        gmag.append(np.linalg.norm(g, axis=1))
        up = np.stack([np.convolve(v["acc"][:, k], np.ones(50) / 50, mode="same") for k in range(3)], axis=1)
        up /= np.maximum(np.linalg.norm(up, axis=1, keepdims=True), 1e-9)
        yaw.append(np.sum(g * up, axis=1))
    yaw = np.mean(yaw, axis=0)
    gmag = np.mean(gmag, axis=0)
    # heel strikes: peaks of |a| above its 1 s median
    dev = a_norm - rolling_median_centered(a_norm, 101)
    cand = np.where((dev[1:-1] > args.step_g) & (dev[1:-1] >= dev[:-2]) & (dev[1:-1] > dev[2:]))[0] + 1
    cand = cand[np.argsort(-dev[cand])]
    taken = np.zeros(len(dev), bool)
    steps = []
    for i in cand:
        if not taken[max(0, i - 30): i + 31].any():
            steps.append(i)
            taken[i] = True
    steps = np.array(sorted(steps), dtype=int)
    stepmask = np.zeros(len(dev), bool)
    for i in steps:
        stepmask[max(0, i - 6): i + 7] = True
    # windows: 1 s, hop 0.5 s
    rows = []
    n_w = (len(grid) - win) // 50 + 1
    sample_t = d["t_us"]
    for k in range(n_w):
        a, b = k * 50, k * 50 + win
        c0 = max(0, a + win // 2 - 200)
        c1 = min(len(a_norm), a + win // 2 + 200)
        ctx = a_norm[c0:c1] - a_norm[c0:c1].mean()
        cad, prom = float("nan"), 0.0
        if len(ctx) >= 300:
            sp = np.abs(np.fft.rfft(ctx * np.hanning(len(ctx)))) ** 2
            fr = np.fft.rfftfreq(len(ctx), 0.01)
            band = (fr >= 0.5) & (fr <= 6.0)
            walk = (fr >= 0.8) & (fr <= 3.5)
            if walk.any() and band.any():
                j = np.argmax(np.where(walk, sp, -1))
                cad, prom = float(fr[j]), float(sp[j] / (np.median(sp[band]) + 1e-12))
        acc_std = float(a_norm[a:b].std())
        grms = float(math.sqrt(np.mean(gmag[a:b] ** 2)))
        yaw_abs = float(np.mean(np.abs(yaw[a:b])))
        tw0, tw1 = grid[a], grid[b - 1]
        nvalid = int(np.sum((sample_t >= tw0) & (sample_t <= tw1) & np.isin(d["qL"], (0, 4))))
        vfrac = min(1.0, nvalid / 100.0)
        if vfrac < 0.5:
            state = "uncertain"
        elif acc_std < args.still_g and grms < args.still_dps:
            state = "still"
        elif acc_std >= args.walk_g and 0.8 <= cad <= 3.5 and prom >= args.walk_prom:
            state = "walking"
        else:
            state = "other_motion"
        hs = int(np.sum((steps >= a) & (steps < b))) if state == "walking" else 0
        fm = float(stepmask[a:b].mean()) if state == "walking" else 0.0
        rows.append(((tw0 + tw1) / 2, state, int(yaw_abs > args.turn_dps), cad, prom, acc_std, grms,
                     float(np.mean(yaw[a:b])), hs, fm, vfrac))
    path = os.path.join(args.outdir, "motion_state.csv")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_us", "state", "turning", "cadence_hz", "cadence_prominence", "acc_std_g",
                    "head_motion_intensity_dps", "yaw_rate_dps", "heel_strikes", "footstep_mask_fraction",
                    "imu_valid_fraction"])
        for r in rows:
            w.writerow([f"{r[0]:.0f}", r[1], r[2], "" if math.isnan(r[3]) else f"{r[3]:.2f}", f"{r[4]:.1f}",
                        f"{r[5]:.4f}", f"{r[6]:.2f}", f"{r[7]:.2f}", r[8], f"{r[9]:.3f}", f"{r[10]:.2f}"])
    info = {"windows": len(rows), "gyro_bias_dps": {s: [round(float(x), 2) for x in b] for s, b in bias.items()},
            "bias_source": src, "heel_strikes_total": int(len(steps))}
    return {"rows": rows, "a_norm": a_norm, "grid": grid, "info": info}


def imu_tap_markers(imu, args):
    if imu is None:
        return []
    a, grid = imu["a_norm"], imu["grid"]
    dev = np.abs(a - rolling_median_centered(a, 51))
    pk = np.where((dev[1:-1] > args.tap_g) & (dev[1:-1] >= dev[:-2]) & (dev[1:-1] > dev[2:]))[0] + 1
    pk = [i for n, i in enumerate(pk) if n == 0 or i - pk[n - 1] >= 6]          # >= 60 ms apart
    out, i = [], 0
    while i < len(pk):
        j = i
        while j + 1 < len(pk) and pk[j + 1] - pk[j] <= 60:                      # within 0.6 s
            j += 1
        n = j - i + 1
        if n >= 2:
            out.append((grid[pk[i]], "imu_tap" + str(min(n, 3)), float(dev[pk[i]]), "imu", f"peak {dev[pk[i]]:.2f} g"))
        i = j + 1
    return out


# ---------------------------------------------------------------- audio
def gap_ranges_samples(meta):
    a = meta["audio"]
    first = a.get("first_sample_index") or 0
    return [(g["at_index"] - first, g["at_index"] - first + g["missing_frames"]) for g in a.get("gaps", [])]


def t_first_sample_us(folder, fs):
    d = read_numeric_csv(os.path.join(folder, "audio_blocks.csv"))
    if d is None:
        return None
    d = np.atleast_1d(d)
    return float(d["t_i2s0_end_us"][0]) - (float(d["frames"][0]) - 1) * 1e6 / fs


def audio_markers(data, fs, t_first, gaps, args):
    """Claps: strong broadband high-frequency onsets seen by at least 3 of 4 mics; grouped into clap1/2/3."""
    n = (len(data) // 80) * 80                                  # 5 ms frames
    x = data[:n].astype(np.float64)
    x2 = np.zeros_like(x)
    x2[1:-1] = x[2:] - 2 * x[1:-1] + x[:-2]                      # second difference: removes wind/footstep rumble
    e = (x2 ** 2).reshape(-1, 80, x.shape[1]).mean(axis=1) + 1e-3     # frames x mics
    edb = 10 * np.log10(e)
    tot = 10 * np.log10(e.sum(axis=1))
    med_prev = rolling_median_prev(tot, 200)
    ratio = tot - med_prev
    per_mic = edb - np.array([rolling_median_prev(edb[:, m], 200) for m in range(e.shape[1])]).T
    ok_mics = (per_mic > args.clap_db - 8).sum(axis=1) >= 3
    cand = np.where((ratio > args.clap_db) & ok_mics)[0]
    # onsets: keep the first frame of each burst, refractory 80 ms
    ons = []
    for i in cand:
        if not ons or i - ons[-1] >= 16:
            # a clap decays quickly: 100 ms later energy must be far below the peak
            after = tot[i + 20] if i + 20 < len(tot) else tot[-1]
            if tot[i:i + 3].max() - after > 6:
                ons.append(i)
    # reject onsets that touch lost audio: a zero-filled gap makes the "previous second" meaningless
    big = [(g0, g1) for g0, g1 in gaps if g1 - g0 >= int(0.05 * fs)]

    def near_gap(f):
        a0, a1 = f * 80 - int(0.03 * fs), f * 80 + int(0.03 * fs)              # any gap right at the onset
        if any(a0 < g1 and a1 > g0 for g0, g1 in gaps):
            return True
        b0, b1 = f * 80 - int(1.0 * fs), f * 80 + int(0.1 * fs)               # a big gap spoils the "previous second"
        return any(b0 < g1 and b1 > g0 for g0, g1 in big)

    def clap_like(f):
        seg = np.abs(data[max(0, f * 80 - 80): f * 80 + 400]).astype(np.float64).max(axis=0)
        pk = 20 * np.log10(np.maximum(seg, 1.0) / 32768.0)
        return (pk >= args.clap_min_dbfs).sum() >= 3 and (pk.max() - pk.min()) <= args.clap_spread_db

    ons = [i for i in ons if not near_gap(i) and clap_like(i)]
    out, k = [], 0
    while k < len(ons):
        j = k
        while j + 1 < len(ons) and (ons[j + 1] - ons[j]) * 0.005 <= 0.8:
            j += 1
        cnt = j - k + 1
        i0 = ons[k]
        out.append((t_first + i0 * 80 * 1e6 / fs, "clap" + str(min(cnt, 3)), float(ratio[i0]), "audio",
                    f"+{ratio[i0]:.0f} dB over the previous second, {cnt} burst(s)"))
        k = j + 1
    return out


def chirp_markers(data, fs, t_first, gaps, args):
    """Loudspeaker chirp: normalised cross-correlation (0..1) with the known sweep, averaged over the 4 mics."""
    dur = args.chirp_dur
    L = int(dur * fs)
    t = np.arange(L) / fs
    k = (args.chirp_f1 - args.chirp_f0) / dur
    ref = np.sin(2 * np.pi * (args.chirp_f0 * t + 0.5 * k * t * t)) * np.hanning(L)
    ref /= np.linalg.norm(ref)
    n = 1 << int(math.ceil(math.log2(len(data) + L)))
    R = np.conj(np.fft.rfft(ref, n))
    ncc = np.zeros(len(data))
    for ch in range(data.shape[1]):
        x = data[:, ch].astype(np.float64)
        x -= x.mean()
        c = np.fft.irfft(np.fft.rfft(x, n) * R, n)[: len(x)]
        e = np.concatenate([[0.0], np.cumsum(x * x)])
        local = np.sqrt(np.maximum(e[L:] - e[:-L], 1e-9))                       # energy of x[i:i+L]
        v = np.zeros(len(x))
        v[: len(local)] = c[: len(local)] / local
        ncc += np.abs(v) / data.shape[1]
    out = []
    cand = np.where(ncc >= args.chirp_ncc)[0]
    last = -10 * fs
    i = 0
    while i < len(cand):
        j = i
        while j + 1 < len(cand) and cand[j + 1] - cand[j] < int(0.2 * fs):
            j += 1
        seg = cand[i: j + 1]
        p = int(seg[np.argmax(ncc[seg])])
        i = j + 1
        if p - last < 2 * L or any(g0 - L <= p < g1 for g0, g1 in gaps):
            continue
        out.append((t_first + p * 1e6 / fs, "chirp", float(ncc[p]), "audio", f"normalised correlation {ncc[p]:.2f}"))
        last = p
    return out


def band_products(data, fs, t_first, gaps, az, args):
    """Band levels, level bearing and GCC-PHAT per 64 ms window (offline, from audio.wav)."""
    n_win = (len(data) - WIN) // HOP + 1
    w = np.hanning(WIN)
    sw2 = float(np.sum(w ** 2))
    f = np.fft.rfftfreq(WIN, 1 / fs)
    masks = [(f >= lo) & (f < hi) for lo, hi in BANDS]
    gmask = (f >= GCC_BAND[0]) & (f <= GCC_BAND[1])
    lags = np.arange(-GCC_MAXLAG, GCC_MAXLAG + 1)
    lag_idx = lags % WIN
    rows = []
    chunk = 1500
    for c0 in range(0, n_win, chunk):
        c1 = min(n_win, c0 + chunk)
        idx = (np.arange(c0, c1)[:, None] * HOP + np.arange(WIN)[None, :])
        seg = data[idx].astype(np.float64)                                    # win x WIN x 4
        X = np.fft.rfft(seg * w[None, :, None], axis=1)                       # win x bins x 4
        P = np.abs(X) ** 2
        lev = np.stack([2 * P[:, m, :].sum(axis=1) / (WIN * sw2) for m in masks], axis=1)   # win x band x mic
        db = 10 * np.log10(lev + 1e-3)
        bearing, conf = level_bearing_vec(db[:, 1, :], az)
        gcc = {}
        for name, (i, j) in (("m3m4", (2, 3)), ("m1m2", (0, 1))):
            cs = X[:, :, i] * np.conj(X[:, :, j])
            cs = cs / (np.abs(cs) + 1e-12)
            cs[:, ~gmask] = 0
            cc = np.fft.irfft(cs, n=WIN, axis=1)[:, lag_idx]
            pk = np.argmax(cc, axis=1)
            sharp = cc[np.arange(len(cc)), pk] / (np.median(np.abs(cc), axis=1) + 1e-12)
            gcc[name] = (lags[pk], sharp)
        for r in range(c1 - c0):
            s0 = (c0 + r) * HOP
            bad = int(any(s0 < g1 and s0 + WIN > g0 for g0, g1 in gaps))
            rows.append((t_first + (s0 + WIN / 2) * 1e6 / fs, db[r], bearing[r], conf[r],
                         gcc["m3m4"][0][r], gcc["m3m4"][1][r], gcc["m1m2"][0][r], gcc["m1m2"][1][r], bad))
    path = os.path.join(args.outdir, "bands.csv")
    with open(path, "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["t_us"] + [f"b100_500_m{i}" for i in range(1, 5)] + [f"b500_4000_m{i}" for i in range(1, 5)]
                    + ["bearing_deg", "bearing_conf", "gcc_lag_m3m4", "gcc_sharp_m3m4", "gcc_lag_m1m2",
                       "gcc_sharp_m1m2", "quality"])
        for r in rows:
            wr.writerow([f"{r[0]:.0f}"] + [f"{v:.2f}" for v in r[1].reshape(-1)] + [f"{r[2]:.1f}", f"{r[3]:.3f}",
                        int(r[4]), f"{r[5]:.2f}", int(r[6]), f"{r[7]:.2f}", r[8]])
    return rows


def live_band_rows(folder):
    d = read_numeric_csv(os.path.join(folder, "bands_live.csv"))
    if d is None:
        return None
    d = np.atleast_1d(d)
    lev = np.stack([np.stack([d[f"b{b}_m{i}"] for i in range(1, 5)], axis=1) for b in ("100_500", "500_4000")], axis=1)
    return d["t_us"], lev                                                         # N x band x mic


# ---------------------------------------------------------------- per-state summary
def state_table(motion, band_t, band_lev, band_gcc, band_conf, band_bad):
    if not motion or band_t is None:
        return None
    centers = np.array([r[0] for r in motion["rows"]])
    states = np.array([r[1] for r in motion["rows"]])
    idx = np.clip(np.round((band_t - centers[0]) / 500_000.0).astype(int), 0, len(centers) - 1)
    inside = (band_t >= centers[0] - 500_000) & (band_t <= centers[-1] + 500_000) & (band_bad == 0)
    table = {}
    for st in ("still", "walking", "other_motion"):
        sel = inside & (states[idx] == st)
        if sel.sum() < 20:
            continue
        pw = 10 ** (band_lev[sel] / 10)                               # n x band x mic
        mean_db = 10 * np.log10(pw.mean(axis=2))                     # n x band
        entry = {"seconds": round(float(np.sum(states == st) * 0.5), 1),
                 "band_100_500_db_median": round(float(np.median(mean_db[:, 0])), 1),
                 "band_500_4000_db_median": round(float(np.median(mean_db[:, 1])), 1),
                 "band_500_4000_db_p10_p90": [round(float(np.percentile(mean_db[:, 1], 10)), 1),
                                              round(float(np.percentile(mean_db[:, 1], 90)), 1)],
                 "bearing_conf_median": round(float(np.median(band_conf[sel])), 3)}
        if band_gcc is not None:
            entry["gcc_sharpness_ears_median"] = round(float(np.median(band_gcc[0][sel])), 2)
            entry["gcc_sharpness_front_back_median"] = round(float(np.median(band_gcc[1][sel])), 2)
        table[st] = entry
    return table


# ---------------------------------------------------------------- main
def cmd_process(argv=None):
    ap = argparse.ArgumentParser(prog="sensor_tool.py process", description="Label-free processing of one recorded session.")
    ap.add_argument("session", help="session folder or .zip")
    ap.add_argument("--out", default=None, help="output folder (default: the session folder)")
    ap.add_argument("--mic-azimuths", default="0,180,-90,90")
    ap.add_argument("--clap-db", type=float, default=30.0, help="clap onset: dB above the previous second (default 30)")
    ap.add_argument("--clap-min-dbfs", type=float, default=-30.0, help="clap peak must reach this dBFS on at least 3 mics (default -30)")
    ap.add_argument("--clap-spread-db", type=float, default=15.0, help="max peak difference between mics (default 15): a knock on one mic is not a clap")
    ap.add_argument("--tap-g", type=float, default=2.0, help="IMU tap threshold, g above the local |a| median (default 2.0)")
    ap.add_argument("--chirp", action="store_true", help="also search for the loudspeaker chirp marker")
    ap.add_argument("--chirp-f0", type=float, default=1000.0)
    ap.add_argument("--chirp-f1", type=float, default=4000.0)
    ap.add_argument("--chirp-dur", type=float, default=0.5)
    ap.add_argument("--chirp-ncc", type=float, default=0.35, help="chirp: minimum normalised correlation (default 0.35)")
    ap.add_argument("--step-g", type=float, default=0.15, help="heel-strike prominence in g (default 0.15)")
    ap.add_argument("--still-g", type=float, default=0.02)
    ap.add_argument("--still-dps", type=float, default=10.0)
    ap.add_argument("--walk-g", type=float, default=0.03, help="minimum |a| std in g for 'walking' (default 0.03)")
    ap.add_argument("--walk-prom", type=float, default=3.0, help="step-rate peak / median power for 'walking' (default 3)")
    ap.add_argument("--turn-dps", type=float, default=60.0, help="mean |yaw rate| above this = turning (default 60)")
    ap.add_argument("--no-audio", action="store_true", help="skip everything that needs audio.wav")
    args = ap.parse_args(argv)
    az = [float(v) for v in args.mic_azimuths.split(",")]

    folder, default_out = find_session(args.session)
    args.outdir = args.out or default_out
    os.makedirs(args.outdir, exist_ok=True)
    meta = json.load(open(os.path.join(folder, "metadata.json")))
    print(f"Processing {os.path.basename(folder)} -> {args.outdir}")

    markers = []
    imu = imu_products(folder, meta, args)
    if imu:
        markers += imu_tap_markers(imu, args)
        print(f"motion_state.csv : {imu['info']['windows']} windows | gyro bias {imu['info']['gyro_bias_dps']} dps "
              f"({imu['info']['bias_source']}) | heel strikes {imu['info']['heel_strikes_total']}")
    else:
        print("no usable imu.csv: skipping motion state")

    band_t = band_lev = band_conf = band_bad = None
    band_gcc = None
    wav_path = os.path.join(folder, "audio.wav")
    if os.path.exists(wav_path) and not args.no_audio:
        data, fs = read_wav(wav_path)
        t_first = t_first_sample_us(folder, fs)
        if t_first is None:
            sys.exit("audio_blocks.csv is missing: cannot time-stamp the audio")
        gaps = gap_ranges_samples(meta)
        print(f"audio.wav        : {len(data) / fs:.1f} s, {data.shape[1]} channels, {len(gaps)} lost-audio gaps")
        markers += audio_markers(data, fs, t_first, gaps, args)
        if args.chirp:
            markers += chirp_markers(data, fs, t_first, gaps, args)
        rows = band_products(data, fs, t_first, gaps, az, args)
        band_t = np.array([r[0] for r in rows])
        band_lev = np.array([r[1].reshape(2, 4) for r in rows])
        band_conf = np.array([r[3] for r in rows])
        band_bad = np.array([r[8] for r in rows])
        band_gcc = (np.array([r[5] for r in rows]), np.array([r[7] for r in rows]))
        print(f"bands.csv        : {len(rows)} windows of 64 ms")
    else:
        live = live_band_rows(folder)
        if live is not None:
            band_t, band_lev = live
            band_conf = level_bearing_vec(band_lev[:, 1, :], az)[1]
            band_bad = np.zeros(len(band_t))
            print(f"no audio.wav: using bands_live.csv ({len(band_t)} blocks of 10 ms) for the state table")
        else:
            print("no audio.wav and no bands_live.csv: nothing to analyse acoustically")

    markers.sort(key=lambda m: m[0])
    with open(os.path.join(args.outdir, "markers.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["marker_id", "t_us", "type", "confidence", "source", "detail"])
        for i, m in enumerate(markers, 1):
            w.writerow([i, f"{m[0]:.0f}", m[1], f"{m[2]:.2f}", m[3], m[4]])
    by_type = {}
    for m in markers:
        by_type[m[1]] = by_type.get(m[1], 0) + 1
    print(f"markers.csv      : {len(markers)} markers {by_type}")

    table = state_table(imu, band_t, band_lev, band_gcc, band_conf, band_bad) if band_t is not None else None
    durations = {}
    if imu:
        for r in imu["rows"]:
            durations[r[1]] = durations.get(r[1], 0) + 0.5
    summary = {"session": os.path.basename(folder), "markers": by_type, "state_seconds": durations,
               "turning_seconds": sum(0.5 for r in (imu["rows"] if imu else []) if r[2]),
               "imu": imu["info"] if imu else None, "state_table": table,
               "parameters": {k: v for k, v in vars(args).items() if k not in ("session", "out", "outdir")}}
    with open(os.path.join(args.outdir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print("\nstate seconds:", {k: round(v, 1) for k, v in durations.items()})
    if table:
        print("\nHow the acoustic cues change with the IMU-derived state (dB re 1 LSB^2; sharpness = GCC-PHAT peak/median):")
        for st, e in table.items():
            line = (f"  {st:13s} {e['seconds']:6.1f} s | 100-500 Hz {e['band_100_500_db_median']:5.1f} | 500-4000 Hz "
                    f"{e['band_500_4000_db_median']:5.1f} (p10-p90 {e['band_500_4000_db_p10_p90'][0]:5.1f}..{e['band_500_4000_db_p10_p90'][1]:5.1f}) "
                    f"| bearing conf {e['bearing_conf_median']:.2f}")
            if "gcc_sharpness_ears_median" in e:
                line += f" | GCC sharpness ears {e['gcc_sharpness_ears_median']:.1f}, front/back {e['gcc_sharpness_front_back_median']:.1f}"
            print(line)


# ====================================================================================================
# check: quality gate
# ====================================================================================================
LIMITS = dict(max_audio_lost_pct=0.1, max_band_lost_pct=0.1, min_imu_usable_pct=99.5, max_gap_near_events_ms=20,
              max_trial_s=120, pre_s=5.0, post_s=5.0, max_mic_spread_db=6.0, max_clock_resid_ms=50.0, min_still_s=3.0)
REQUIRED_TRIAL_EVENTS = ["begin_trial", "approach_start", "closest_passage", "recede_end", "end_trial"]
LABEL_TOKENS = {"site": {"road", "closedarea", "park", "college", "indoor", "lab"},
                "state": {"still", "walk", "fastwalk", "turn", "mixed"},
                "music": {"music", "nomusic"},
                "kind": {"cal", "neg", "field", "pilot"}}
res = {"PASS": 0, "WARN": 0, "FAIL": 0}


def say(level, msg):
    res[level] += 1
    print(f"[{level}] {msg}")


def find_folder(path):
    if os.path.isdir(path):
        return path
    if path.lower().endswith(".zip"):
        tmp = tempfile.mkdtemp()
        with zipfile.ZipFile(path) as z:
            z.extractall(tmp)
        for root, _, files in os.walk(tmp):
            if "metadata.json" in files:
                return root
    sys.exit(f"No session folder with metadata.json found in {path}")


def num_csv(path):
    if not os.path.exists(path) or os.path.getsize(path) < 5:
        return None
    d = np.genfromtxt(path, delimiter=",", names=True)
    return np.atleast_1d(d) if d.size else None


def rows_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def cmd_check(argv=None):
    res.update(PASS=0, WARN=0, FAIL=0)
    ap = argparse.ArgumentParser(prog="sensor_tool.py check")
    ap.add_argument("path")
    ap.add_argument("--mode", choices=["labelfree", "labelled"], default="labelfree")
    args = ap.parse_args(argv)
    folder = find_folder(args.path)
    meta = json.load(open(os.path.join(folder, "metadata.json")))
    trial = json.load(open(os.path.join(folder, "trial.json"))) if os.path.exists(os.path.join(folder, "trial.json")) else {}
    a, b = meta["audio"], meta.get("bands", {"rows": 0, "gaps": [], "lost_blocks": 0})
    fs = a["sample_rate_hz"] or 16000
    has_audio, has_bands = a["frames_written"] > 0, b["rows"] > 0
    fwinfo = meta["firmware"] or {}
    dur = a["duration_s"] if has_audio else b.get("duration_s", 0)
    print(f"Session {os.path.basename(folder)}: {dur:.1f} s, firmware {fwinfo.get('firmware')}, "
          f"stream {'raw' if has_audio and not has_bands else 'bands' if has_bands and not has_audio else 'both' if has_audio else 'none'}\n")

    # 1 ---------------- integrity
    if has_audio:
        lost_pct = 100.0 * a["zero_filled_frames"] / max(a["frames_written"], 1)
        big = max([g["missing_frames"] for g in a["gaps"]] or [0]) / fs * 1000
        say("PASS" if lost_pct <= LIMITS["max_audio_lost_pct"] else "FAIL",
            f"audio lost {lost_pct:.3f}% ({a['zero_filled_frames'] / fs:.2f} s in {len(a['gaps'])} gaps, longest {big:.0f} ms); "
            f"limit {LIMITS['max_audio_lost_pct']}%")
    if has_bands:
        lp = 100.0 * b["lost_blocks"] / max(b["rows"] + b["lost_blocks"], 1)
        say("PASS" if lp <= LIMITS["max_band_lost_pct"] else "FAIL",
            f"band-level blocks lost {lp:.3f}% ({b['lost_blocks']} blocks in {len(b['gaps'])} gaps); limit {LIMITS['max_band_lost_pct']}%")
    if not (has_audio or has_bands):
        say("FAIL", "no audio and no band levels were recorded")
    fw = meta["integrity"]["firmware_problems"]
    say("PASS" if not fw else "FAIL", "ESP32 counters: " + (", ".join(fw) if fw else "no ring/Wi-Fi/DMA problems"))
    say("PASS" if meta["integrity"]["crc_errors"] == 0 else "FAIL", f"CRC errors {meta['integrity']['crc_errors']}")
    if meta["integrity"].get("bad_payloads"):
        say("FAIL", f"{meta['integrity']['bad_payloads']} packets had an unexpected size: firmware and logger versions differ")

    # 2 ---------------- IMU
    imu_path = os.path.join(folder, "imu.csv")
    if meta["imu"]["samples"]:
        for s in "LR":
            q = meta["imu"]["quality"][s]
            say("PASS" if q["usable_percent"] >= LIMITS["min_imu_usable_pct"] else "FAIL",
                f"IMU-{s} usable {q['usable_percent']}% (i2c fail {q['i2c_fail']}, corrupt "
                f"{q['corrupt_esp32'] + q['corrupt_logger']}, stale {q['stale_repeat']})")
        d = num_csv(imu_path)
        t = (d["t_us"] - d["t_us"][0]) / 1e6
        st = t < LIMITS["min_still_s"] + 1.0
        acc = np.linalg.norm(np.stack([d["L_ax"][st], d["L_ay"][st], d["L_az"][st]], axis=1) / 8192.0, axis=1)
        gyr = np.stack([d["L_gx"][st], d["L_gy"][st], d["L_gz"][st]], axis=1) / 65.5
        still = acc.std() < 0.02 and gyr.std(axis=0).max() < 0.5
        say("PASS" if still else "WARN",
            "the first seconds are still (needed for gyro bias and gravity)" if still else
            f"the start is NOT still (|a| std {acc.std():.3f} g, gyro std {gyr.std(axis=0).max():.1f} dps): stand still "
            f"for 5 s at the start of every session")
    else:
        say("WARN", "no IMU data in this session")

    # 3 ---------------- markers and motion state from the process command
    mk = rows_csv(os.path.join(folder, "markers.csv"))
    if not os.path.exists(os.path.join(folder, "markers.csv")):
        say("WARN", "markers.csv not found: run  py sensor_tool.py process <session>  first, then check again")
    else:
        kinds = [m["type"] for m in mk]
        strong = [k for k in kinds if k in ("clap2", "clap3", "chirp", "imu_tap2", "imu_tap3")]
        say("PASS" if strong else "WARN",
            f"sync markers found: {len(strong)} ({', '.join(sorted(set(strong)))})" if strong else
            "no double clap, chirp or IMU double tap found: clap twice close to the microphones at the start of every run "
            "so audio and IMU can be aligned without PC time")
    ms = rows_csv(os.path.join(folder, "motion_state.csv"))
    if ms:
        from collections import Counter
        c = Counter(r["state"] for r in ms)
        print(f"[INFO] IMU-derived state (seconds): " + ", ".join(f"{k} {0.5 * v:.0f}" for k, v in c.most_common()))

    # 4 ---------------- session label convention (the free metadata)
    label = trial.get("label", meta.get("label", ""))
    toks = set(re.split(r"[_\-\s]+", label.lower()))
    has_subj = bool(re.search(r"(^|[_\-\s])s\d+($|[_\-\s])", label.lower()))
    miss = [k for k, v in LABEL_TOKENS.items() if not (toks & v)]
    say("PASS" if has_subj and not miss else "WARN",
        f"session label '{label}' follows the convention" if has_subj and not miss else
        f"session label '{label}': " + ("no subject token like S02; " if not has_subj else "") +
        (("missing " + ", ".join(miss) + " token(s); ") if miss else "") +
        "use e.g. S02_road_walk_nomusic_cal_01 (subject_site_state_music_kind_number)")

    # 5 ---------------- levels and clock
    lv = num_csv(os.path.join(folder, "levels.csv"))
    if lv is not None:
        clip = int(sum(lv[f"clip_m{i}"].sum() for i in range(1, 5)))
        say("PASS" if clip == 0 else "FAIL", f"clipped samples: {clip}")
        med = [float(np.median(lv[f"rms_dbfs_m{i}"])) for i in range(1, 5)]
        unit = "dBFS"
    elif has_bands:
        bl = num_csv(os.path.join(folder, "bands_live.csv"))
        med = [float(np.median(bl[f"b500_4000_m{i}"])) for i in range(1, 5)]
        unit = "dB re LSB^2 (500-4000 Hz)"
    else:
        med = None
    if med:
        spread = max(med) - min(med)
        say("PASS" if spread <= LIMITS["max_mic_spread_db"] else "WARN",
            f"median level per mic {', '.join(f'{v:.1f}' for v in med)} {unit} (spread {spread:.1f} dB; above "
            f"{LIMITS['max_mic_spread_db']} dB can be gain mismatch, wind or geometry: run the equal-distance calibration)")
    cf = meta["timing"]["clock_fit"]
    if cf:
        good = cf["residual_std_ms"] <= LIMITS["max_clock_resid_ms"]
        say("PASS" if good else "WARN", f"PC-ESP32 clock fit residual {cf['residual_std_ms']} ms, drift {cf['drift_ppm_pc_vs_esp']} ppm"
            + ("" if good else " (arrival delay varies: align with sync markers, not with PC time)"))

    # 6 ---------------- labelled mode: hotkey events
    ev = rows_csv(os.path.join(folder, "events.csv"))
    if args.mode == "labelled":
        if not ev:
            say("FAIL", "events.csv is empty: no hotkey was pressed")
        else:
            by_trial = {}
            for r in ev:
                by_trial.setdefault(int(r["trial_id"]), []).append(r)
            trials = sorted(k for k in by_trial if k > 0)
            say("PASS" if trials else "FAIL", f"{len(trials)} trial(s) found in events.csv")
            for tid in trials:
                e = by_trial[tid]
                counts = {}
                for r in e:
                    counts[r["event_type"]] = counts.get(r["event_type"], 0) + 1
                problems = [f"{n} x{counts.get(n, 0)}" for n in REQUIRED_TRIAL_EVENTS if counts.get(n, 0) != 1]
                ped = sum(v for k, v in counts.items() if k.startswith("ped_"))
                if ped:
                    problems.append(f"pedestrian state changed {ped}x inside the trial (one condition per trial)")
                tt = [float(r["t_pc_unix"]) for r in e]
                if max(tt) - min(tt) > LIMITS["max_trial_s"]:
                    problems.append(f"trial lasts {max(tt) - min(tt):.0f} s (limit {LIMITS['max_trial_s']} s)")
                say("PASS" if not problems else "FAIL", f"trial {tid}: " + ("complete" if not problems else "; ".join(problems)))
                ap_ = [r for r in e if r["event_type"] == "approach_start" and r["audio_sample_index_est"]]
                rc = [r for r in e if r["event_type"] == "recede_end" and r["audio_sample_index_est"]]
                if ap_ and rc and has_audio:
                    i0 = min(float(r["audio_sample_index_est"]) for r in ap_) - LIMITS["pre_s"] * fs
                    i1 = max(float(r["audio_sample_index_est"]) for r in rc) + LIMITS["post_s"] * fs
                    inside = [g for g in a["gaps"] if i0 <= g["at_index"] <= i1]
                    worst = max([g["missing_frames"] for g in inside] or [0]) / fs * 1000
                    say("PASS" if worst <= LIMITS["max_gap_near_events_ms"] else "FAIL",
                        f"trial {tid}: lost audio in the labelled pass window: longest gap {worst:.0f} ms "
                        f"(limit {LIMITS['max_gap_near_events_ms']} ms)")
            m = re.search(r"off(\d+(?:\.\d+)?)", label)
            if m and trial.get("lateral_offset_m") is not None and abs(float(m.group(1)) - float(trial["lateral_offset_m"])) > 1e-6:
                say("FAIL", f"label says offset {m.group(1)} m but --offset-m was {trial['lateral_offset_m']}")
    elif ev:
        print(f"[INFO] events.csv has {len(ev)} hotkey events (not required in label-free mode; use --mode labelled to check them)")

    print(f"\nSUMMARY: {res['PASS']} pass, {res['WARN']} warn, {res['FAIL']} fail")
    print("RESULT: " + ("USABLE - keep this session" if res["FAIL"] == 0 else "NOT USABLE: fix the FAIL items and record it again"))
    sys.exit(1 if res["FAIL"] else 0)


# ====================================================================================================
# sim: path-estimate simulation
# ====================================================================================================
SIM_K = 20.0 / math.log(10.0)          # 8.686 dB per neper


def simulate(args, b, rng):
    n = int(args.window * args.rate)
    t = np.arange(n) / args.rate
    x = args.start - args.speed * t
    r = np.hypot(x, b)
    level = -20.0 * np.log10(r) + rng.normal(0, args.level_noise, n)
    theta = np.arctan2(b, x) + np.deg2rad(rng.normal(0, args.bearing_noise, n)) + np.deg2rad(args.gyro_bias_resid) * t
    # truth at the window midpoint
    tm = t.mean()
    xm = args.start - args.speed * tm
    rm = math.hypot(xm, b)
    alpha = math.atan2(b, xm)
    truth = {"alpha": math.degrees(alpha), "tau": rm / (args.speed * math.cos(alpha)),
             "t_cpa": xm / args.speed, "b_over_v": b / args.speed}
    return t, level, theta, truth


def est_rates(t, level, theta):
    dL = np.polyfit(t, level, 1)[0]
    dth = np.polyfit(t, np.unwrap(theta), 1)[0]
    if dL <= 1e-3:
        return None
    tau = SIM_K / dL
    alpha = math.atan(SIM_K * dth / dL)                      # sign: magnitude only
    return {"alpha": abs(math.degrees(alpha)), "tau": tau, "t_cpa": tau * math.cos(alpha) ** 2,
            "b_over_v": tau * abs(math.sin(alpha) * math.cos(alpha))}


def est_fit(t, level, theta, sig_l, sig_th):
    from scipy.optimize import least_squares
    # unknowns: L0, X0 (s), B (s): r/v = sqrt((X0 - t)^2 + B^2); level = L0 - 20 log10(r/v); theta = atan2(B, X0 - t)
    def resid(p):
        L0, X0, B = p
        d = np.hypot(X0 - t, B)
        return np.concatenate([(L0 - 20 * np.log10(d) - level) / sig_l,
                               np.unwrap(np.arctan2(B, X0 - t) - theta) / sig_th])
    best = None
    for X0 in (t[-1] + 0.5, t[-1] + 2.0, t[-1] + 5.0):
        for B in (0.05, 0.3, 1.0):
            try:
                sol = least_squares(resid, [level.mean(), X0, B], bounds=([-200, t[-1] + 0.02, 0.0], [200, 200, 100]))
            except Exception:
                continue
            if best is None or sol.cost < best.cost:
                best = sol
    if best is None:
        return None
    L0, X0, B = best.x
    tm = t.mean()
    xm = X0 - tm
    alpha = math.atan2(B, xm)
    return {"alpha": math.degrees(alpha), "tau": math.hypot(xm, B) / math.cos(alpha), "t_cpa": xm, "b_over_v": B}


def cmd_sim(argv=None):
    try:
        import scipy  # noqa: F401
    except ImportError:
        sys.exit("sim needs scipy:  py -m pip install scipy")
    ap = argparse.ArgumentParser(prog="sensor_tool.py sim", description="Simulate alpha / tau estimation from bearing rate and loudness growth.")
    ap.add_argument("--offsets", type=float, nargs="+", default=[2.0, 4.0, 8.0], help="lateral offsets of the path in m")
    ap.add_argument("--speed", type=float, default=14.0, help="source speed in m/s")
    ap.add_argument("--start", type=float, default=40.0, help="distance along the road at the window start in m")
    ap.add_argument("--window", type=float, default=2.0, help="evidence window in s")
    ap.add_argument("--rate", type=float, default=15.625, help="estimates per second (64 ms hop)")
    ap.add_argument("--level-noise", type=float, default=1.0, help="level noise std per estimate, dB")
    ap.add_argument("--bearing-noise", type=float, default=3.0, help="bearing noise std per estimate, degrees")
    ap.add_argument("--gyro-bias-resid", type=float, default=0.0, help="residual gyro-bias drift in the bearing, deg/s")
    ap.add_argument("--speed-prior-error", type=float, default=0.3, help="relative error of the speed prior used for b (default 30%%)")
    ap.add_argument("--trials", type=int, default=300)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args(argv)
    rng = np.random.default_rng(args.seed)
    sl, st = args.level_noise, math.radians(args.bearing_noise)
    print(f"speed {args.speed} m/s, start {args.start} m, window {args.window} s ({int(args.window * args.rate)} estimates), "
          f"noise {args.level_noise} dB / {args.bearing_noise} deg, residual gyro bias {args.gyro_bias_resid} deg/s, {args.trials} trials\n")
    print("offset | truth: alpha  tau  t_cpa  b/v |  A rates: alpha (mean+-sd)  tau err  fail |  B fit: alpha (mean+-sd)  tau err   t_cpa err  fail")
    stats = {}
    for b in args.offsets:
        resA, resB, fa, fb, truth = [], [], 0, 0, None
        for _ in range(args.trials):
            t, level, theta, truth = simulate(args, b, rng)
            a = est_rates(t, level, theta)
            f = est_fit(t, level, theta, sl, st)
            if a is None: fa += 1
            else: resA.append(a)
            if f is None: fb += 1
            else: resB.append(f)
        stats[b] = (truth, resB)
        def sd(rs, k): return np.array([r[k] for r in rs])
        A_al, B_al = sd(resA, "alpha"), sd(resB, "alpha")
        print(f"{b:5.1f} m |   {truth['alpha']:5.1f}° {truth['tau']:4.1f}s {truth['t_cpa']:4.1f}s {truth['b_over_v']:5.2f} | "
              f"       {A_al.mean():5.1f}° ± {A_al.std():4.1f}°   {np.mean(sd(resA, 'tau') - truth['tau']):+5.2f}s  {100 * fa / args.trials:3.0f}% | "
              f"      {B_al.mean():5.1f}° ± {B_al.std():4.1f}°   {np.mean(sd(resB, 'tau') - truth['tau']):+5.2f}s   "
              f"{np.mean(sd(resB, 't_cpa') - truth['t_cpa']):+5.2f}s  {100 * fb / args.trials:3.0f}%")
    # close vs far from b = (b/v) * speed prior
    lo, hi = min(args.offsets), max(args.offsets)
    thr = math.sqrt(lo * hi)
    ok = []
    for b in (lo, hi):
        truth, res = stats[b]
        bhat = np.array([r["b_over_v"] for r in res]) * args.speed * (1 + rng.uniform(-args.speed_prior_error, args.speed_prior_error, len(res)))
        ok.append(np.mean((bhat < thr) if b == lo else (bhat >= thr)))
    print(f"\nclose ({lo} m) vs far ({hi} m) with the trajectory fit and a speed prior within +-{100 * args.speed_prior_error:.0f}%: "
          f"accuracy {100 * np.mean(ok):.0f}% (threshold {thr:.1f} m)")
    print("Rates estimator A is biased when the range changes a lot inside the window; fit B is the one to use.")



COMMANDS = {"record": cmd_record, "process": cmd_process, "check": cmd_check, "sim": cmd_sim}

USAGE = """sensor_tool.py %s - ESP32 microphone + IMU wearable tool

  py sensor_tool.py record  --label <name> [--seconds N] [--mode raw|bands|both] [...]   record one session
  py sensor_tool.py check   <session folder or .zip> [--mode labelfree|labelled]         quality gate
  py sensor_tool.py process <session folder or .zip> [--chirp] [...]                     markers, motion, bands
  py sensor_tool.py sim     [--level-noise 1 --bearing-noise 3 ...]                      path-estimate simulation

Add -h after a command for all its options, e.g.  py sensor_tool.py record -h""" % TOOL_VERSION


def main():
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"):
        print(USAGE)
        return
    if sys.argv[1] not in COMMANDS:
        print(f"Unknown command '{sys.argv[1]}'.\n\n{USAGE}")
        sys.exit(2)
    COMMANDS[sys.argv[1]](sys.argv[2:])


if __name__ == "__main__":
    main()

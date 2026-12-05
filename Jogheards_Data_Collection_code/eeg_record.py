#!/usr/bin/env python3
"""Record the two frontal EEG channels and the Cyton D17 sync bit.

Output per session:
  eeg.csv  : exactly eeg1_uV,eeg2_uV (CH1=Fp1, CH2=Fp2)
  sync.csv : eeg_sample_index,sync_d17,t_pc_unix
  eeg_meta.json : acquisition settings and quality diagnostics

The ESP32 sync wire is GPIO23 -> 1 kOhm -> Cyton D17, with ESP32 GND to Cyton GND.
The BrainFlow Cyton descriptor used by this code maps D17 to other_channels[4]
(column name other4), as documented by the supplied bench test. Verify this mapping
on the actual board/BrainFlow version before collecting participant data.
"""
import argparse
import csv
import json
import os
import sys
import time
from datetime import datetime

import numpy as np

try:
    from brainflow.board_shim import BoardShim, BrainFlowInputParams, BoardIds
except ImportError:
    sys.exit("BrainFlow is missing. Install with: py -m pip install brainflow numpy")

REPORT_EVERY_S = 5.0
RAIL_LIMIT_UV = 175000.0


def main():
    ap = argparse.ArgumentParser(description="Record Fp1/Fp2 EEG and Cyton D17 sync separately.")
    ap.add_argument("--port", required=True, help="OpenBCI dongle COM port, e.g. COM5")
    ap.add_argument("--label", default="eeg", help="Use the same session label as sensor_tool.py")
    ap.add_argument("--seconds", type=float, default=0, help="Duration; 0 means Ctrl+C")
    ap.add_argument("--out", default="recordings_eeg", help="Output parent directory")
    ap.add_argument("--off", default="3,4,5,6,7,8",
                    help="Cyton channels to turn off; default leaves only CH1 and CH2 active")
    ap.add_argument("--sync-other-index", type=int, default=4,
                    help="Index in BrainFlow other_channels for D17; supplied bench guide says 4 (other4)")
    ap.add_argument("--no-sync", action="store_true", help="Record EEG without D17 sync (not suitable for aligned sessions)")
    ap.add_argument("--reference-note", default="NOT_RECORDED_CONFIRM_PHYSICAL_WIRING",
                    help="Describe the actual reference electrode connection for metadata")
    ap.add_argument("--bias-note", default="NOT_RECORDED_CONFIRM_PHYSICAL_WIRING",
                    help="Describe the actual bias electrode connection for metadata")
    ap.add_argument("--synthetic", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument(
    "--bipolar",
    default="none",
    choices=["none", "8"],
    help="Bipolar configuration: none or 8"
    )
    ap.add_argument("--subject", type=str)
    args = ap.parse_args()

    if args.bipolar != "none":
        board.config_board(f"/{args.bipolar}")
    
    board_id = BoardIds.SYNTHETIC_BOARD if args.synthetic else BoardIds.CYTON_BOARD
    descr = BoardShim.get_board_descr(board_id)
    fs = float(descr["sampling_rate"])
    eeg_channels = list(descr.get("eeg_channels", []))
    if len(eeg_channels) < 2:
        sys.exit("The selected board descriptor does not expose two EEG channels.")
    ch1, ch2 = eeg_channels[0], eeg_channels[1]
    other_channels = list(descr.get("other_channels", []))
    sync_channel = None
    if not args.no_sync:
        if args.sync_other_index < 0 or args.sync_other_index >= len(other_channels):
            sys.exit(f"D17 sync channel index {args.sync_other_index} is unavailable; descriptor has "
                     f"{len(other_channels)} other channels. Check the Cyton/BrainFlow mapping.")
        sync_channel = other_channels[args.sync_other_index]

    off = []
    for item in args.off.split(","):
        if item.strip():
            try:
                ch = int(item.strip())
            except ValueError:
                sys.exit("--off must be comma-separated Cyton channel numbers, e.g. 3,4,5,6,7,8")
            if not 1 <= ch <= 8:
                sys.exit("--off channels must be in the range 1..8")
            if ch not in off:
                off.append(ch)
    if 1 in off or 2 in off:
        sys.exit("CH1 and CH2 must remain active for Fp1 and Fp2.")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_label = "".join(c if c.isalnum() or c in "-_" else "_" for c in args.label)
    folder = os.path.join(args.out, f"{stamp}_{safe_label}")
    os.makedirs(folder, exist_ok=True)

    BoardShim.disable_board_logger()
    params = BrainFlowInputParams()
    params.serial_port = args.port
    board = BoardShim(board_id, params)
    prepared = False
    streaming = False
    eeg_file = sync_file = None
    n_total = 0
    lost = 0
    last_pkg = None
    sync_changes = 0
    sync_first = None
    sync_last = None
    sync_seen = False
    eeg_window = []
    
    fatal_message = None
    off_replies = {}
    mode_reply = "not requested"

    try:
        print(f"Connecting to OpenBCI Cyton on {args.port} ...")
        board.prepare_session()
        prepared = True

        # Disable unused Cyton EEG inputs. Only CH1/CH2 are retained for analysis.
        if not args.synthetic:
            for ch in off:
                reply = board.config_board(str(ch))
                off_replies[str(ch)] = str(reply).strip()
                print(f"Cyton CH{ch} OFF: {off_replies[str(ch)]!r}")

            if not args.no_sync:
                # OpenBCI command /3 selects digital-read mode; D17 is expected in other4.
                mode_reply = str(board.config_board("/3")).strip()
                print(f"Cyton digital-read mode reply: {mode_reply!r}")

        eeg_path = os.path.join(folder, "eeg.csv")
        sync_path = os.path.join(folder, "sync.csv")
        eeg_file = open(eeg_path, "w", newline="", encoding="utf-8")
        eeg_writer = csv.writer(eeg_file)
        eeg_writer.writerow(["eeg1_uV", "eeg2_uV"])
        if not args.no_sync:
            sync_file = open(sync_path, "w", newline="", encoding="utf-8")
            sync_writer = csv.writer(sync_file)
            sync_writer.writerow(["eeg_sample_index", "sync_d17", "t_pc_unix"])
        else:
            sync_writer = None

        board.start_stream(45000)
        streaming = True
        t_start = time.time()
        print(f"Recording: {folder}")
        print("EEG columns: eeg1_uV=Fp1/CH1, eeg2_uV=Fp2/CH2")
        print("Only Cyton CH1 and CH2 are intended to remain active; CH3-CH8 are disabled by default.")
        if not args.no_sync:
            print(f"D17 sync source: BrainFlow other[{args.sync_other_index}] (expected other4).")
        print("Every 5 s: elapsed | sample rate | lost samples | Fp1/Fp2 mean and SD | D17 transitions")

        report_at = time.time() + REPORT_EVERY_S
        sync_preflight_done = False
        while True:
            time.sleep(0.2)
            data = board.get_board_data()
            if data.shape[1]:
                # Keep the user's EEG analysis file restricted to the two requested columns.
                eeg = data[[ch1, ch2], :]
                for j in range(data.shape[1]):
                    eeg_writer.writerow([f"{eeg[0, j]:.6f}", f"{eeg[1, j]:.6f}"])
                    if sync_writer is not None:
                        raw_sync = float(data[sync_channel, j])
                        bit = 1 if raw_sync > 0.5 else 0
                        pc_t = float(data[descr["timestamp_channel"], j])
                        sample_idx = n_total + j
                        sync_writer.writerow([sample_idx, bit, f"{pc_t:.6f}"])
                        if sync_last is not None and bit != sync_last:
                            sync_changes += 1
                        if sync_first is None:
                            sync_first = bit
                        sync_last = bit
                n_total += data.shape[1]
                eeg_window.append(eeg.copy())

                pkg_ch = descr.get("package_num_channel")
                if pkg_ch is not None:
                    for p in data[pkg_ch].astype(int).tolist():
                        if last_pkg is not None:
                            step = (p - last_pkg) % 256
                            if step > 1:
                                lost += step - 1
                        last_pkg = p

            now = time.time()
            elapsed = now - t_start
            if not args.no_sync and not sync_preflight_done and elapsed >= 5.0:
                sync_preflight_done = True
                if sync_changes < 2:
                    fatal_message = ("D17 sync preflight failed: fewer than two transitions in the first 5 s. "
                                     "Check GPIO23->1 kOhm->D17, common ground, Cyton digital mode, and other4 mapping. "
                                     "Do not use this recording for aligned analysis.")
                    print("ERROR: " + fatal_message)
                    break
                sync_seen = True
                print(f"D17 preflight passed ({sync_changes} transitions in first 5 s).")

            if now >= report_at and eeg_window:
                x = np.concatenate(eeg_window, axis=1)
                eeg_window = []
                stats = []
                for k, name in enumerate(("Fp1", "Fp2")):
                    v = x[k]
                    rail_pct = 100.0 * float(np.mean(np.abs(v) >= RAIL_LIMIT_UV))
                    stats.append(f"{name} mean={np.mean(v):.0f} SD={np.std(v):.1f}uV rail={rail_pct:.2f}%")
                rate = n_total / max(elapsed, 1e-6)
                print(f"{elapsed:6.1f}s | {rate:6.1f}/s | lost={lost} | "
                      + " | ".join(stats) + f" | D17 transitions={sync_changes}")
                eeg_file.flush()
                if sync_file:
                    sync_file.flush()
                report_at = now + REPORT_EVERY_S

            if args.seconds > 0 and elapsed >= args.seconds:
                break

    except KeyboardInterrupt:
        print("\nStopping recording ...")
    except Exception as exc:
        fatal_message = f"Acquisition error: {type(exc).__name__}: {exc}"
        print("ERROR: " + fatal_message)
    finally:
        if streaming:
            try:
                board.stop_stream()
            except Exception:
                pass
            try:
                rest = board.get_board_data()
                if rest.shape[1]:
                    for j in range(rest.shape[1]):
                        eeg_writer.writerow([f"{rest[ch1, j]:.6f}", f"{rest[ch2, j]:.6f}"])
                        if sync_writer is not None:
                            raw_sync = float(rest[sync_channel, j])
                            bit = 1 if raw_sync > 0.5 else 0
                            pc_t = float(rest[descr["timestamp_channel"], j])
                            sync_writer.writerow([n_total + j, bit, f"{pc_t:.6f}"])
                            if sync_last is not None and bit != sync_last:
                                sync_changes += 1
                            if sync_first is None:
                                sync_first = bit
                            sync_last = bit
                    n_total += rest.shape[1]
            except Exception as exc:
                print(f"WARNING: could not drain final board buffer: {exc}")
        if prepared:
            if not args.synthetic and not args.no_sync:
                try:
                    board.config_board("/0")
                except Exception:
                    pass
            try:
                board.release_session()
            except Exception:
                pass
        if eeg_file:
            eeg_file.flush()
            eeg_file.close()
        if sync_file:
            sync_file.flush()
            sync_file.close()

    t_end = time.time()
    # Re-read only the two intended EEG columns for auditable summary statistics.
    eeg_arr = np.empty((0, 2), dtype=float)
    if os.path.exists(os.path.join(folder, "eeg.csv")):
        try:
            eeg_arr = np.loadtxt(os.path.join(folder, "eeg.csv"), delimiter=",", skiprows=1, ndmin=2)
        except Exception:
            pass
    channel_quality = {}
    for idx, label in enumerate(("Fp1_CH1", "Fp2_CH2")):
        if eeg_arr.shape[0]:
            v = eeg_arr[:, idx]
            channel_quality[label] = {
                "mean_uV": float(np.mean(v)),
                "std_uV": float(np.std(v)),
                "min_uV": float(np.min(v)),
                "max_uV": float(np.max(v)),
                "zero_fraction_percent": 100.0 * float(np.mean(v == 0)),
                "near_rail_fraction_percent": 100.0 * float(np.mean(np.abs(v) >= RAIL_LIMIT_UV)),
                "warning_large_dc_offset": bool(abs(float(np.mean(v))) > 10000.0),
            }
        else:
            channel_quality[label] = None

    meta = {
        "label": args.label,
        "pc_start_unix": t_start,
        "pc_end_unix": t_end,
        "pc_start_iso": datetime.fromtimestamp(t_start).isoformat(timespec="seconds"),
        "pc_end_iso": datetime.fromtimestamp(t_end).isoformat(timespec="seconds"),
        "duration_s": round(t_end - t_start, 3),
        "board": descr.get("name", "OpenBCI Cyton"),
        "port": args.port,
        "sampling_rate_hz_nominal": fs,
        "samples": int(n_total),
        "lost_samples_from_package_counter": int(lost),
        "loss_percent": round(100.0 * lost / max(1, n_total + lost), 4),
        "eeg_file": "eeg.csv",
        "eeg_columns": {"eeg1_uV": "Fp1 / Cyton CH1", "eeg2_uV": "Fp2 / Cyton CH2"},
        "eeg_unit_from_brainflow": "microvolts",
        "active_cyton_channels_intended": [1, 2],
        "channels_off_requested": off,
        "channels_off_replies": off_replies,
        "reference_electrode_note": args.reference_note,
        "bias_electrode_note": args.bias_note,
        "channel_quality": channel_quality,
        "quality_note": "Large DC offsets or rail occupancy require hardware/electrode/gain investigation; do not silently demean or rescale.",
        "sync": {
            "enabled": not args.no_sync,
            "file": "sync.csv" if not args.no_sync else None,
            "source": "ESP32 GPIO23 -> 1 kOhm -> Cyton D17",
            "brainflow_other_index": args.sync_other_index if not args.no_sync else None,
            "expected_brainflow_column": f"other{args.sync_other_index}" if not args.no_sync else None,
            "board_mode_command": "/3 digital read" if not args.no_sync else None,
            "board_mode_reply": mode_reply,
            "transitions_seen": int(sync_changes),
            "preflight_passed": bool(sync_seen),
            "sample_index_note": "Zero-based EEG sample index; aligns row-for-row with eeg.csv.",
        },
        "fatal_message": fatal_message,
    }
    with open(os.path.join(folder, "eeg_meta.json"), "w", encoding="utf-8") as fm:
        json.dump(meta, fm, indent=2)

    print(f"\nSaved {n_total} EEG samples to {folder}")
    print(f"EEG data file has exactly two columns: eeg1_uV, eeg2_uV")
    print(f"Lost samples estimated from packet counter: {lost}")
    print(f"D17 transitions: {sync_changes}; preflight passed: {sync_seen}")
    if fatal_message:
        print("RECORDING STATUS: NOT READY FOR ALIGNED ANALYSIS")
        sys.exit(2)
    if not args.no_sync and not sync_seen:
        print("RECORDING STATUS: WARNING - sync preflight was not passed")
        sys.exit(2)
    print("RECORDING STATUS: FILES SAVED")


if __name__ == "__main__":
    main()

"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR, không dùng camera. Xem docs/STRETCH.md.

Ý tưởng
-------
Cọc đứng yên trong {W}. Khi robot quay tại chỗ, góc phương vị β của một cọc trong {L} đổi ngược chiều với yaw:
    β(t) = hằng số − yaw(t)      (bỏ qua tịnh tiến, robot đứng yên vị trí trong S3)
nên tốc độ quay đo bằng LiDAR là ω_L = −Δβ / Δt giữa hai vòng quét liên tiếp của cùng một cọc.

Thời điểm đo thật của tâm cọc là t = scan_stamp − τ + t_rel. Ta chỉ biết t_raw = scan_stamp + t_rel, nên với mỗi τ thử,
ta so ω_L,k với tốc độ quay của odom trên cùng khoảng thời gian đã dời τ:
    ω_O,k(τ) = [yaw(t2_raw − τ) − yaw(t1_raw − τ)] / (t2_raw − t1_raw)
và chọn τ cho hai chuỗi khớp nhất (cực đại tương quan chuẩn hoá, tương đương cực tiểu tổng bình phương sai khác).

Vì chỉ dùng hiệu góc giữa hai vòng quét, cách này không phụ thuộc lệch yaw θ hay lệch ngang d khi lắp LiDAR.

Chạy (từ thư mục gốc repo):
    python stretch/xcorr_offset.py [--log data/my_log] [--out results] [--validate 20]

--validate N: sinh thêm N log ngẫu nhiên (seed cố định, thư mục tạm, có đáp án τ thật) bằng data/generate.py
để đo sai số của phương pháp; không ghi gì vào data/.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

import numpy as np  # noqa: E402

from lib.io import load_log, write_json  # noqa: E402
from lib.metrics import wrap_angle  # noqa: E402
from lib.poles import scan_centers  # noqa: E402

GRID_MS = np.arange(-50.0, 250.0 + 1e-9, 0.5)


def lidar_yaw_rate(log, t_lo: float, t_hi: float) -> dict:
    """ω_L từ góc phương vị của từng cọc giữa hai vòng quét liên tiếp, trong cửa sổ thời gian thô [t_lo, t_hi]."""
    cen = scan_centers(log.lidar, log.calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    beta = np.arctan2(cen["c_L"][:, 1], cen["c_L"][:, 0])
    rows = []
    for pid in np.unique(cen["pole_id"]):
        idx = np.flatnonzero(cen["pole_id"] == pid)
        idx = idx[np.argsort(cen["scan_id"][idx])]
        for a, b in zip(idx[:-1], idx[1:]):
            if cen["scan_id"][b] - cen["scan_id"][a] != 1:
                continue  # chỉ ghép hai vòng quét liền nhau
            if not (t_lo <= t_raw[a] and t_raw[b] <= t_hi):
                continue
            dt = t_raw[b] - t_raw[a]
            rows.append((t_raw[a], t_raw[b], -wrap_angle(beta[b] - beta[a]) / dt, pid))
    r = np.array(rows, float).reshape(-1, 4)
    return {"t1": r[:, 0], "t2": r[:, 1], "w": r[:, 2], "pole_id": r[:, 3].astype(int)}


def odom_yaw_rate(odom: dict, t1, t2) -> np.ndarray:
    """Tốc độ quay trung bình của odom trên [t1, t2] (cùng khoảng với hiệu góc LiDAR)."""
    yaw = np.unwrap(odom["yaw"])
    return (np.interp(t2, odom["t"], yaw) - np.interp(t1, odom["t"], yaw)) / (t2 - t1)


def xcorr_tau(log, t_lo: float, t_hi: float, grid_ms=GRID_MS) -> dict:
    """Quét τ, trả đường tương quan chuẩn hoá, RMS sai khác và τ tốt nhất (nội suy parabol quanh cực đại)."""
    L = lidar_yaw_rate(log, t_lo, t_hi)
    t0, t1 = log.odom["t"][0], log.odom["t"][-1]
    ncc, rms = [], []
    for g in grid_ms:
        tau = g / 1000.0
        a, b = L["t1"] - tau, L["t2"] - tau
        ok = (a >= t0) & (b <= t1)
        wl, wo = L["w"][ok], odom_yaw_rate(log.odom, a[ok], b[ok])
        x, y = wl - wl.mean(), wo - wo.mean()
        den = np.sqrt(np.sum(x * x) * np.sum(y * y))
        ncc.append(float(np.sum(x * y) / den) if den > 0 else float("nan"))
        rms.append(float(np.sqrt(np.mean((wl - wo) ** 2))))
    ncc, rms = np.array(ncc), np.array(rms)
    i = int(np.nanargmax(ncc))
    tau_ms = float(grid_ms[i])
    if 0 < i < len(grid_ms) - 1 and np.all(np.isfinite(ncc[i - 1:i + 2])):
        y0, y1, y2 = ncc[i - 1:i + 2]
        den = y0 - 2 * y1 + y2
        if den < 0:
            tau_ms += 0.5 * (y0 - y2) / den * (grid_ms[1] - grid_ms[0])
    return {"tau_ms": tau_ms, "ncc_peak": float(ncc[i]), "n_pairs": int(L["w"].size),
            "w_std_rad_s": float(np.std(L["w"])) if L["w"].size else float("nan"),
            "grid_ms": grid_ms, "ncc": ncc, "rms_rad_s": rms, "lidar": L}


def rotation_window(log) -> tuple[float, float]:
    """Cửa sổ S3 mở rộng để có cả lúc bắt đầu và lúc dừng quay (robot đã đứng yên vị trí sau đoạn chuyển tiếp)."""
    s2_end = log.segment("S2")[1]
    s3_lo = log.segment("S3")[0]
    return 0.5 * (s2_end + s3_lo) + 0.15, float(log.lidar["scan_stamp"][-1] + 0.1)


def validate(n: int, seed0: int = 7) -> dict:
    """Sai số τ của phương pháp trên n log ngẫu nhiên sinh bằng data/generate.py (có đáp án)."""
    import random
    import tempfile
    sys.path.insert(0, str(LAB / "data"))
    import generate

    rng = random.Random(seed0)
    errs = []
    with tempfile.TemporaryDirectory() as d:
        for k in range(n):
            seed = rng.randrange(1, 2 ** 31)
            out, truth = Path(d) / f"log{k}", Path(d) / f"truth{k}.json"
            generate.generate(out, generate.variant_from_seed(seed), seed, None, truth)
            log = load_log(out)
            tau_true = json.loads(truth.read_text(encoding="utf-8"))["tau_s"] * 1000
            errs.append(xcorr_tau(log, *rotation_window(log))["tau_ms"] - tau_true)
    e = np.abs(errs)
    return {"n_logs": n, "rng_seed": seed0, "err_ms": errs, "abs_err_p50_ms": float(np.median(e)),
            "abs_err_p95_ms": float(np.percentile(e, 95)), "abs_err_max_ms": float(e.max()),
            "n_within_10ms": int(np.sum(e <= 10))}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", default=str(LAB / "data" / "my_log"))
    ap.add_argument("--out", default=str(LAB / "results"))
    ap.add_argument("--validate", type=int, default=0, help="số log ngẫu nhiên dùng để đo sai số (0 = bỏ qua)")
    args = ap.parse_args(argv)
    out = Path(args.out)
    log = load_log(args.log)

    s3_lo, s3_hi = log.segment("S3")
    win = rotation_window(log)
    rot = xcorr_tau(log, *win)
    # Đoạn chỉ quay đều (bỏ hai lúc tăng/giảm tốc) và đoạn chạy thẳng S1: để thấy khi nào cách này thất bại
    steady = xcorr_tau(log, s3_lo + 0.3, s3_hi - 0.3)
    straight = xcorr_tau(log, *log.segment("S1"))

    cam_tau = None
    p = out / "cp5_time.json"
    if p.exists():
        cam_tau = json.loads(p.read_text(encoding="utf-8")).get("tau_ms")

    res = {
        "method": "NCC giữa yaw-rate LiDAR (hiệu góc phương vị cọc giữa hai vòng quét) và yaw-rate odom dời τ",
        "window_s": list(win),
        "tau_xcorr_ms": rot["tau_ms"], "ncc_peak": rot["ncc_peak"], "n_pairs": rot["n_pairs"],
        "tau_estimate_tau_camera_ms": cam_tau,
        "diff_xcorr_minus_camera_ms": None if cam_tau is None else rot["tau_ms"] - cam_tau,
        "steady_rotation_only": {"window_s": [s3_lo + 0.3, s3_hi - 0.3], "tau_ms": steady["tau_ms"],
                                 "ncc_peak": steady["ncc_peak"], "w_std_rad_s": steady["w_std_rad_s"],
                                 "ncc_range": [float(np.nanmin(steady["ncc"])), float(np.nanmax(steady["ncc"]))]},
        "straight_S1": {"tau_ms": straight["tau_ms"], "ncc_peak": straight["ncc_peak"],
                        "w_std_rad_s": straight["w_std_rad_s"],
                        "ncc_range": [float(np.nanmin(straight["ncc"])), float(np.nanmax(straight["ncc"]))]},
        "validation": validate(args.validate) if args.validate else None,
        "curve": {"grid_ms": rot["grid_ms"], "ncc": rot["ncc"], "rms_rad_s": rot["rms_rad_s"]},
    }
    write_json(out / "stretch_ST2.json", res)
    plot(rot, steady, straight, cam_tau, out / "stretch_ST2_xcorr.png", log)
    print(f"ST2: τ (xcorr) = {rot['tau_ms']:.2f} ms, NCC = {rot['ncc_peak']:.4f}, {rot['n_pairs']} cặp"
          + ("" if cam_tau is None else f"; estimate_tau (camera) = {cam_tau:.2f} ms"))
    return 0


def plot(rot, steady, straight, cam_tau, path, log):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
    L, tau = rot["lidar"], rot["tau_ms"] / 1000.0
    tm = 0.5 * (L["t1"] + L["t2"])
    ax[0].scatter(tm - tau, np.degrees(L["w"]), s=6, color="#d1495b", label="LiDAR (cọc), dời −τ")
    t = log.odom["t"]
    m = (t >= tm.min() - tau - 0.2) & (t <= tm.max() - tau + 0.2)
    w = np.gradient(np.unwrap(log.odom["yaw"]), t)
    k = np.ones(5) / 5
    ax[0].plot(t[m], np.degrees(np.convolve(w, k, "same"))[m], color="#2f6db5", lw=1, label="odom")
    ax[0].set_xlabel("t (s)")
    ax[0].set_ylabel("yaw rate (°/s)")
    ax[0].set_title("ST2 · Tốc độ quay: LiDAR so với odom")
    ax[0].legend(frameon=False)
    for r, lab, c in ((rot, "quay (có lúc bắt đầu/dừng)", "black"), (steady, "chỉ quay đều", "#3a9d5d"),
                      (straight, "chạy thẳng S1", "#8a8a8a")):
        ax[1].plot(r["grid_ms"], r["ncc"], color=c, lw=1.3, label=lab)
    ax[1].axvline(rot["tau_ms"], color="black", ls=":", lw=0.8)
    if cam_tau is not None:
        ax[1].axvline(cam_tau, color="#d1495b", ls="--", lw=0.8, label=f"estimate_tau = {cam_tau:.1f} ms")
    ax[1].set_xlabel("τ thử (ms)")
    ax[1].set_ylabel("tương quan chuẩn hoá")
    ax[1].set_title(f"ST2 · cực đại tại {rot['tau_ms']:.1f} ms")
    ax[1].legend(frameon=False, fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    raise SystemExit(main())

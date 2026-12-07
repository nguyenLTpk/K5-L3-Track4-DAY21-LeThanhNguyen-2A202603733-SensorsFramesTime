"""Stretch ST1: chiếu LiDAR nuScenes-mini lên CAM_FRONT, có và không có bù ego-motion. Xem docs/STRETCH.md.

Với mỗi sample, điểm LIDAR_TOP được chiếu lên ảnh CAM_FRONT hai lần:
  (a) chỉ dùng ego-pose lúc LiDAR đo:   {L} → ego(t_lidar) → {C}
  (b) bù chuyển động (slide 49):         {L} → ego(t_lidar) → global → ego(t_cam) → {C}
rồi đo trung vị độ chênh pixel giữa (a) và (b) trên các điểm chiếu được ở cả hai cách, và vẽ theo tốc độ xe.

Script đọc thẳng các bảng JSON và tệp .pcd.bin của nuScenes bằng numpy, nên chạy được trong .venv của lab,
không cần nuscenes-devkit (gói này ghim phiên bản matplotlib/numpy cũ, cài vào .venv có thể làm hỏng preflight).

Dữ liệu: tải nuScenes v1.0-mini từ https://www.nuscenes.org/nuscenes#download (cần đăng ký, giấy phép
CC BY-NC-SA 4.0), giải nén ra một thư mục NGOÀI repo, ví dụ C:/data/nuscenes, sao cho có
    <dataroot>/v1.0-mini/sample.json, sample_data.json, ...
    <dataroot>/samples/LIDAR_TOP/*.pcd.bin, <dataroot>/samples/CAM_FRONT/*.jpg
Không commit dữ liệu vào repo.

Chạy:  python stretch/nuscenes_project.py --dataroot C:/data/nuscenes [--n 10] [--out results]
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

from lib.io import write_json  # noqa: E402

MIN_DEPTH = 1.0  # m, giống mặc định của devkit khi vẽ điểm lên ảnh


# ---------------------------------------------------------------- hình học
def quat_to_R(q) -> np.ndarray:
    """Quaternion nuScenes [w, x, y, z] → ma trận xoay 3×3."""
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def make_T(rec) -> np.ndarray:
    """T 4×4 từ một bản ghi có 'rotation' (w, x, y, z) và 'translation': đưa điểm từ hệ con sang hệ cha."""
    T = np.eye(4)
    T[:3, :3] = quat_to_R(rec["rotation"])
    T[:3, 3] = rec["translation"]
    return T


def inv_T(T) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def transform(T, P) -> np.ndarray:
    return P @ T[:3, :3].T + T[:3, 3]


def project(K, P_C, w, h):
    """Chiếu điểm trong {C} (optical) lên ảnh; valid khi Z > MIN_DEPTH và nằm trong ảnh."""
    Z = P_C[:, 2]
    uv = np.full((len(P_C), 2), np.nan)
    ok = Z > MIN_DEPTH
    uv[ok] = (P_C[ok] @ np.asarray(K, float).T)[:, :2] / Z[ok, None]
    ok &= (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    return uv, ok


# ---------------------------------------------------------------- đọc bảng nuScenes
class Mini:
    def __init__(self, dataroot: Path, version: str = "v1.0-mini"):
        self.root = Path(dataroot)
        d = self.root / version
        if not (d / "sample.json").exists():
            raise SystemExit(f"Không thấy {d / 'sample.json'}: kiểm tra --dataroot (thư mục chứa {version}/)")

        def table(name):
            return {r["token"]: r for r in json.loads((d / f"{name}.json").read_text(encoding="utf-8"))}
        self.scene, self.sample = table("scene"), table("sample")
        self.sample_data, self.calib = table("sample_data"), table("calibrated_sensor")
        self.ego_pose, self.sensor = table("ego_pose"), table("sensor")
        # Ghép sample → {channel: sample_data keyframe} (devkit làm bước này khi khởi tạo)
        self.by_sample: dict[str, dict] = {}
        for sd in self.sample_data.values():
            if not sd.get("is_key_frame"):
                continue
            ch = self.sensor[self.calib[sd["calibrated_sensor_token"]]["sensor_token"]]["channel"]
            self.by_sample.setdefault(sd["sample_token"], {})[ch] = sd

    def pick_samples(self, n: int) -> list[str]:
        """Một sample ở giữa mỗi scene (các scene có tốc độ khác nhau); thiếu thì lấy thêm sample kế bên."""
        picks = []
        scenes = sorted(self.scene.values(), key=lambda s: s["name"])
        chains = []
        for sc in scenes:
            chain, tok = [], sc["first_sample_token"]
            while tok:
                chain.append(tok)
                tok = self.sample[tok]["next"]
            chains.append(chain)
        offset = 0
        while len(picks) < n and offset < max(len(c) for c in chains):
            for c in chains:
                i = len(c) // 2 + offset
                if i < len(c) and c[i] not in picks and len(picks) < n:
                    picks.append(c[i])
            offset += 3
        return picks

    def ego_speed(self, sd) -> float:
        """Tốc độ ego (m/s) quanh lúc LiDAR đo, từ ego-pose của sweep trước và sau."""
        a = self.sample_data[sd["prev"]] if sd["prev"] else sd
        b = self.sample_data[sd["next"]] if sd["next"] else sd
        pa, pb = self.ego_pose[a["ego_pose_token"]], self.ego_pose[b["ego_pose_token"]]
        dt = (pb["timestamp"] - pa["timestamp"]) * 1e-6
        return float(np.linalg.norm(np.subtract(pb["translation"], pa["translation"])[:2]) / dt) if dt > 0 else 0.0


def process_sample(nm: Mini, token: str) -> dict:
    data = nm.by_sample[token]
    sd_l, sd_c = data["LIDAR_TOP"], data["CAM_FRONT"]
    pts = np.fromfile(nm.root / sd_l["filename"], dtype=np.float32).reshape(-1, 5)[:, :3].astype(float)
    T_ego_L = make_T(nm.calib[sd_l["calibrated_sensor_token"]])
    cal_c = nm.calib[sd_c["calibrated_sensor_token"]]
    T_C_ego = inv_T(make_T(cal_c))
    K = cal_c["camera_intrinsic"]
    w, h = sd_c.get("width") or 1600, sd_c.get("height") or 900
    T_G_ego_l = make_T(nm.ego_pose[sd_l["ego_pose_token"]])  # ego lúc LiDAR đo → global
    T_G_ego_c = make_T(nm.ego_pose[sd_c["ego_pose_token"]])  # ego lúc camera chụp → global

    P_ego_l = transform(T_ego_L, pts)
    # (a) bỏ qua chuyển động: coi ego lúc camera chụp trùng ego lúc LiDAR đo
    uv_a, ok_a = project(K, transform(T_C_ego, P_ego_l), w, h)
    # (b) bù chuyển động: ego(t_lidar) → global → ego(t_cam) → camera
    T_C_egol = T_C_ego @ inv_T(T_G_ego_c) @ T_G_ego_l
    P_C_b = transform(T_C_egol, P_ego_l)
    uv_b, ok_b = project(K, P_C_b, w, h)
    both = ok_a & ok_b
    d = np.linalg.norm(uv_a[both] - uv_b[both], axis=1)
    dT = inv_T(T_G_ego_c) @ T_G_ego_l  # ego(t_lidar) → ego(t_cam)
    return {
        "sample_token": token,
        "scene": nm.scene[nm.sample[token]["scene_token"]]["name"],
        "dt_cam_minus_lidar_ms": (sd_c["timestamp"] - sd_l["timestamp"]) * 1e-3,
        "ego_speed_mps": nm.ego_speed(sd_l),
        "ego_motion_between_m": float(np.linalg.norm(dT[:3, 3])),
        "ego_yaw_between_deg": float(np.degrees(np.arctan2(dT[1, 0], dT[0, 0]))),
        "ego_yaw_rate_deg_s": float(np.degrees(np.arctan2(dT[1, 0], dT[0, 0]))
                                    / max(1e-6, abs(sd_c["timestamp"] - sd_l["timestamp"]) * 1e-6)),
        "f_px": float(np.asarray(K, float)[0, 0]),
        "n_points_both": int(both.sum()),
        "median_px_diff": float(np.median(d)) if d.size else float("nan"),
        "p90_px_diff": float(np.percentile(d, 90)) if d.size else float("nan"),
        "_plot": {"uv_a": uv_a[both], "uv_b": uv_b[both], "depth": P_C_b[both, 2], "idx": np.flatnonzero(both),
                  "image": str(nm.root / sd_c["filename"])},
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataroot", required=True, help="thư mục chứa v1.0-mini/ và samples/")
    ap.add_argument("--version", default="v1.0-mini")
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--out", default=str(LAB / "results"))
    args = ap.parse_args(argv)
    nm = Mini(Path(args.dataroot), args.version)
    rows = [process_sample(nm, tok) for tok in nm.pick_samples(args.n)]
    for r in rows:
        print(f"{r['scene']:>10s}  v = {r['ego_speed_mps']:5.2f} m/s  Δt = {r['dt_cam_minus_lidar_ms']:+6.1f} ms  "
              f"chênh trung vị = {r['median_px_diff']:6.2f} px  ({r['n_points_both']} điểm)")
    v = np.array([r["ego_speed_mps"] for r in rows])
    m = np.array([r["median_px_diff"] for r in rows])
    ok = np.isfinite(m)
    slope = float(np.polyfit(v[ok], m[ok], 1)[0]) if ok.sum() >= 2 else float("nan")
    corr = float(np.corrcoef(v[ok], m[ok])[0, 1]) if ok.sum() >= 2 else float("nan")
    # Tách các sample xe đi gần thẳng (|yaw rate| < 2°/s) khỏi các sample đang rẽ
    yr = np.array([abs(r["ego_yaw_rate_deg_s"]) for r in rows])
    st = ok & (yr < 2.0)
    slope_st = float(np.polyfit(v[st], m[st], 1)[0]) if st.sum() >= 2 else float("nan")
    corr_st = float(np.corrcoef(v[st], m[st])[0, 1]) if st.sum() >= 2 else float("nan")
    # Lệch do quay dự đoán theo f·ω·|Δt| (không phụ thuộc khoảng cách), so với độ chênh đo được
    for r in rows:
        r["rotation_only_pred_px"] = float(r["f_px"] * np.radians(abs(r["ego_yaw_rate_deg_s"]))
                                           * abs(r["dt_cam_minus_lidar_ms"]) * 1e-3)
    out = Path(args.out)
    write_json(out / "stretch_ST1.json", {
        "dataset": args.version, "n_samples": len(rows), "min_depth_m": MIN_DEPTH,
        "method": "(a) {L}→ego(t_lidar)→{C}; (b) {L}→ego(t_lidar)→global→ego(t_cam)→{C}; trung vị |uv_a − uv_b|",
        "fit_median_px_per_mps": slope, "corr_speed_vs_median_px": corr,
        "straight_only": {"yaw_rate_max_deg_s": 2.0, "n": int(st.sum()), "fit_median_px_per_mps": slope_st,
                          "corr_speed_vs_median_px": corr_st},
        "samples": [{k: v for k, v in r.items() if k != "_plot"} for r in rows]})
    plot(rows, out / "stretch_ST1_speed.png")
    print(f"ST1: độ dốc ≈ {slope:.2f} px/(m/s), tương quan = {corr:.2f}; chỉ xe đi thẳng ({int(st.sum())} sample): "
          f"độ dốc ≈ {slope_st:.2f} px/(m/s), tương quan = {corr_st:.2f}")
    return 0


def plot(rows, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
    v = [r["ego_speed_mps"] for r in rows]
    m = [r["median_px_diff"] for r in rows]
    yr = [abs(r["ego_yaw_rate_deg_s"]) for r in rows]
    sc = ax[0].scatter(v, m, c=yr, cmap="viridis", vmin=0, vmax=max(5.0, max(yr)), zorder=3, edgecolor="black", lw=0.4)
    fig.colorbar(sc, ax=ax[0], label="|yaw rate| (°/s)")
    for r in rows:
        ax[0].annotate(r["scene"], (r["ego_speed_mps"], r["median_px_diff"]), fontsize=7, xytext=(3, 3),
                       textcoords="offset points")
    ax[0].set_xlabel("tốc độ ego (m/s)")
    ax[0].set_ylabel("trung vị |(a) − (b)| (px)")
    ax[0].set_title("ST1 · Chênh pixel khi không bù ego-motion")
    best = max(rows, key=lambda r: r["median_px_diff"] if np.isfinite(r["median_px_diff"]) else -1)
    p = best["_plot"]
    try:
        ax[1].imshow(plt.imread(p["image"]))
    except (OSError, ValueError):
        ax[1].set_xlim(0, 1600)
        ax[1].set_ylim(900, 0)
    ax[1].scatter(p["uv_a"][:, 0], p["uv_a"][:, 1], s=0.5, color="#d1495b", label="(a) không bù")
    ax[1].scatter(p["uv_b"][:, 0], p["uv_b"][:, 1], s=0.5, color="#3a9d5d", label="(b) có bù")
    ax[1].set_title(f"{best['scene']} · v = {best['ego_speed_mps']:.1f} m/s")
    ax[1].legend(frameon=False, markerscale=10, fontsize=7)
    ax[1].axis("off")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    raise SystemExit(main())

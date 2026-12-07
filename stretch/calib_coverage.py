"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md.

Mô phỏng hiệu chuẩn camera bằng bàn cờ (phương pháp Zhang + tinh chỉnh Levenberg–Marquardt, viết bằng numpy,
không cần OpenCV) theo hai cách chụp:
  - "center": mọi góc bàn cờ nằm trong vùng giữa ảnh (40 % × 40 % chiều rộng × chiều cao);
  - "full":   bàn cờ đặt ở khắp ảnh, kể cả các góc.
Hai cách dùng cùng số ảnh, cùng bàn cờ, cùng phân bố góc nghiêng và cùng nhiễu pixel; chỉ khác vùng phủ.

Camera thật: f = 800 px, (cx, cy) = (640, 360), ảnh 1280 × 720 (giống calib của lab), méo xuyên tâm
k1 = −0,12, k2 = 0,03 theo mô hình camera.distort của lab. Mỗi cách chạy nhiều lần với seed khác nhau.

Chỉ số:
  - rms_train_px: RMS tái chiếu trên chính các ảnh hiệu chuẩn (con số phần mềm hiệu chuẩn báo);
  - f_err_px: |f ước lượng − f thật| (trung bình fx, fy);
  - full_image_err_px: sai lệch pixel khi chiếu cùng một tia bằng calib ước lượng so với calib thật, RMS trên lưới
    phủ toàn ảnh (đây mới là sai số mà pipeline LiDAR → ảnh gặp phải).

Chạy:  python stretch/calib_coverage.py [--trials 30] [--out results]
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

import numpy as np  # noqa: E402

from lib.io import write_json  # noqa: E402

W, H = 1280, 720
TRUE = np.array([800.0, 800.0, 640.0, 360.0, -0.12, 0.03])  # fx, fy, cx, cy, k1, k2
NX, NY, SQ = 9, 6, 0.04  # góc trong của bàn cờ, cạnh ô (m)
NOISE_PX = 0.3
N_VIEWS = 15
MAX_TILT_DEG = 45.0
REGIONS = {"center": (0.30 * W, 0.70 * W, 0.30 * H, 0.70 * H), "full": (0.0, W, 0.0, H)}


# ---------------------------------------------------------------- mô hình camera
def board_points() -> np.ndarray:
    gx, gy = np.meshgrid(np.arange(NX), np.arange(NY))
    P = np.column_stack([gx.ravel() * SQ, gy.ravel() * SQ, np.zeros(gx.size)])
    return P - np.array([(NX - 1) * SQ / 2, (NY - 1) * SQ / 2, 0.0])


def rodrigues(r) -> np.ndarray:
    r = np.asarray(r, float)
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


def rot_to_vec(R) -> np.ndarray:
    th = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if th < 1e-12:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return th * v / (2 * np.sin(th))


def project_cam(intr, P_C) -> np.ndarray:
    """Điểm trong {C} → pixel, có méo xuyên tâm (1 + k1·r² + k2·r⁴)."""
    fx, fy, cx, cy, k1, k2 = intr
    xy = P_C[:, :2] / P_C[:, 2:3]
    r2 = np.sum(xy ** 2, axis=1, keepdims=True)
    xy = xy * (1 + k1 * r2 + k2 * r2 ** 2)
    return np.column_stack([fx * xy[:, 0] + cx, fy * xy[:, 1] + cy])


def project_view(intr, rvec, t, P) -> np.ndarray:
    return project_cam(intr, P @ rodrigues(rvec).T + t)


# ---------------------------------------------------------------- sinh ảnh bàn cờ
def random_view(rng, region, intr=TRUE, max_tilt=None):
    """Đặt bàn cờ sao cho mọi góc chiếu vào vùng region (u0, u1, v0, v1)."""
    u0, u1, v0, v1 = region
    max_tilt = MAX_TILT_DEG if max_tilt is None else max_tilt
    P = board_points()
    for _ in range(10000):
        Z = rng.uniform(0.45, 1.6)
        uc, vc = rng.uniform(u0, u1), rng.uniform(v0, v1)
        ax, ay = np.radians(rng.uniform(-max_tilt, max_tilt, 2))
        az = np.radians(rng.uniform(-20, 20))
        R = rodrigues([ax, 0, 0]) @ rodrigues([0, ay, 0]) @ rodrigues([0, 0, az])
        t = Z * np.array([(uc - intr[2]) / intr[0], (vc - intr[3]) / intr[1], 1.0])
        Pc = P @ R.T + t
        if np.any(Pc[:, 2] <= 0.1):
            continue
        uv = project_cam(intr, Pc)
        if uv[:, 0].min() >= u0 and uv[:, 0].max() <= u1 and uv[:, 1].min() >= v0 and uv[:, 1].max() <= v1:
            return rot_to_vec(R), t, uv
    raise RuntimeError("không đặt được bàn cờ vào vùng yêu cầu")


# ---------------------------------------------------------------- hiệu chuẩn (Zhang + LM)
def homography(X, uv) -> np.ndarray:
    """DLT có chuẩn hoá Hartley: uv ~ H·[X, Y, 1]."""
    def norm(p):
        m, s = p.mean(axis=0), np.sqrt(2) / np.mean(np.linalg.norm(p - p.mean(axis=0), axis=1))
        return np.array([[s, 0, -s * m[0]], [0, s, -s * m[1]], [0, 0, 1]])
    Ta, Tb = norm(X), norm(uv)
    a = (np.column_stack([X, np.ones(len(X))])) @ Ta.T
    b = (np.column_stack([uv, np.ones(len(uv))])) @ Tb.T
    A = []
    for (x, y, w), (u, v, _) in zip(a, b):
        A.append([-x, -y, -w, 0, 0, 0, u * x, u * y, u * w])
        A.append([0, 0, 0, -x, -y, -w, v * x, v * y, v * w])
    Hn = np.linalg.svd(np.asarray(A))[2][-1].reshape(3, 3)
    Hm = np.linalg.inv(Tb) @ Hn @ Ta
    return Hm / Hm[2, 2]


def zhang_init(Hs):
    """K từ các homography (Zhang 2000, giả sử skew = 0). Trả None nếu bài toán suy biến."""
    def v(H, i, j):
        h = H.T
        return np.array([h[i, 0] * h[j, 0], h[i, 0] * h[j, 1] + h[i, 1] * h[j, 0], h[i, 1] * h[j, 1],
                         h[i, 2] * h[j, 0] + h[i, 0] * h[j, 2], h[i, 2] * h[j, 1] + h[i, 1] * h[j, 2],
                         h[i, 2] * h[j, 2]])
    V = []
    for Hm in Hs:
        V.append(v(Hm, 0, 1))
        V.append(v(Hm, 0, 0) - v(Hm, 1, 1))
    V.append([0, 1, 0, 0, 0, 0])  # skew = 0
    b = np.linalg.svd(np.asarray(V))[2][-1]
    B11, B12, B22, B13, B23, B33 = b
    try:
        v0 = (B12 * B13 - B11 * B23) / (B11 * B22 - B12 ** 2)
        lam = B33 - (B13 ** 2 + v0 * (B12 * B13 - B11 * B23)) / B11
        fx = np.sqrt(lam / B11)
        fy = np.sqrt(lam * B11 / (B11 * B22 - B12 ** 2))
        u0 = -B13 * fx ** 2 / lam
    except (FloatingPointError, ZeroDivisionError):
        return None
    vals = np.array([fx, fy, u0, v0])
    if not np.all(np.isfinite(vals)) or fx < 100 or fy < 100 or fx > 5000 or fy > 5000:
        return None
    return vals


def pose_from_H(Hm, K) -> tuple[np.ndarray, np.ndarray]:
    Ki = np.linalg.inv(K)
    h1, h2, h3 = Hm[:, 0], Hm[:, 1], Hm[:, 2]
    lam = 1 / np.linalg.norm(Ki @ h1)
    r1, r2 = lam * Ki @ h1, lam * Ki @ h2
    t = lam * Ki @ h3
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.column_stack([r1, r2, np.cross(r1, r2)])
    U, _, Vt = np.linalg.svd(R)
    R = U @ Vt
    return rot_to_vec(R), t


def calibrate(views, P):
    """views: danh sách uv quan sát (N, 2). Trả (intr, rms_px, sigma_f_px, init_ok)."""
    Hs = [homography(P[:, :2], uv) for uv in views]
    k4 = zhang_init(Hs)
    init_ok = k4 is not None
    if not init_ok:
        k4 = np.array([1000.0, 1000.0, W / 2, H / 2])
    K = np.array([[k4[0], 0, k4[2]], [0, k4[1], k4[3]], [0, 0, 1]])
    x = [*k4, 0.0, 0.0]
    for Hm in Hs:
        r, t = pose_from_H(Hm, K)
        x += [*r, *t]
    x = np.array(x)
    obs = np.concatenate([uv.ravel() for uv in views])
    nv = len(views)
    npt = P.shape[0] * 2

    def residual(x):
        return np.concatenate([project_view(x[:6], x[6 + 6 * i:9 + 6 * i], x[9 + 6 * i:12 + 6 * i], P).ravel()
                               for i in range(nv)]) - obs

    def jacobian(x, r0):
        J = np.zeros((r0.size, x.size))
        for j in range(6):  # tham số trong: ảnh hưởng mọi ảnh
            h = 1e-6 * max(1.0, abs(x[j]))
            xp = x.copy()
            xp[j] += h
            J[:, j] = (residual(xp) - r0) / h
        for i in range(nv):  # tham số pose: chỉ ảnh hưởng hàng của ảnh i
            rows = slice(i * npt, (i + 1) * npt)
            base = project_view(x[:6], x[6 + 6 * i:9 + 6 * i], x[9 + 6 * i:12 + 6 * i], P).ravel()
            for k in range(6):
                j = 6 + 6 * i + k
                h = 1e-7
                xp = x.copy()
                xp[j] += h
                J[rows, j] = (project_view(xp[:6], xp[6 + 6 * i:9 + 6 * i], xp[9 + 6 * i:12 + 6 * i], P).ravel()
                              - base) / h
        return J

    r = residual(x)
    cost, lam = r @ r, 1e-3
    for _ in range(100):
        J = jacobian(x, r)
        A, g = J.T @ J, J.T @ r
        improved = False
        for _ in range(10):
            step = np.linalg.solve(A + lam * np.diag(np.diag(A)), -g)
            xn = x + step
            rn = residual(xn)
            if np.all(np.isfinite(rn)) and rn @ rn < cost:
                x, r, cost, lam, improved = xn, rn, rn @ rn, lam * 0.3, True
                break
            lam *= 10
        if not improved or np.max(np.abs(step[:6]) / np.maximum(1, np.abs(x[:6]))) < 1e-10:
            break
    rms = float(np.sqrt(np.mean(r.reshape(-1, 2) ** 2) * 2))  # RMS khoảng cách pixel
    # Độ bất định của f (xấp xỉ tuyến tính): σ² · (JᵀJ)⁻¹, với σ ước lượng từ phần dư
    J = jacobian(x, r)
    dof = max(1, r.size - x.size)
    cov = np.linalg.pinv(J.T @ J) * (r @ r) / dof
    sigma_f = float(np.sqrt(0.25 * (cov[0, 0] + cov[1, 1] + 2 * cov[0, 1])))
    return x[:6], rms, sigma_f, init_ok


# ---------------------------------------------------------------- đánh giá trên toàn ảnh
def full_image_error(intr) -> tuple[float, float]:
    """Chiếu cùng các tia bằng calib ước lượng và calib thật; RMS sai lệch pixel trên lưới phủ toàn ảnh
    và riêng vùng giữa (vùng 'center')."""
    gu, gv = np.meshgrid(np.linspace(10, W - 10, 33), np.linspace(10, H - 10, 19))
    uv_true = np.column_stack([gu.ravel(), gv.ravel()])
    # ngược méo của calib thật bằng lặp điểm bất động → tia trong {C}
    xy_d = np.column_stack([(uv_true[:, 0] - TRUE[2]) / TRUE[0], (uv_true[:, 1] - TRUE[3]) / TRUE[1]])
    xy = xy_d.copy()
    for _ in range(50):
        r2 = np.sum(xy ** 2, axis=1, keepdims=True)
        xy = xy_d / (1 + TRUE[4] * r2 + TRUE[5] * r2 ** 2)
    P = np.column_stack([xy, np.ones(len(xy))])
    d = np.linalg.norm(project_cam(intr, P) - uv_true, axis=1)
    u0, u1, v0, v1 = REGIONS["center"]
    c = (uv_true[:, 0] >= u0) & (uv_true[:, 0] <= u1) & (uv_true[:, 1] >= v0) & (uv_true[:, 1] <= v1)
    return float(np.sqrt(np.mean(d ** 2))), float(np.sqrt(np.mean(d[c] ** 2)))


def run_trial(rng, scenario, max_tilt=None):
    P = board_points()
    views = []
    for _ in range(N_VIEWS):
        _, _, uv = random_view(rng, REGIONS[scenario], max_tilt=max_tilt)
        views.append(uv + rng.normal(0, NOISE_PX, uv.shape))
    intr, rms, sigma_f, init_ok = calibrate(views, P)
    full_err, center_err = full_image_error(intr)
    f_est = 0.5 * (intr[0] + intr[1])
    return {"rms_train_px": rms, "f_est_px": float(f_est), "f_err_px": float(abs(f_est - TRUE[0])),
            "sigma_f_px": sigma_f, "cx_err_px": float(abs(intr[2] - TRUE[2])),
            "cy_err_px": float(abs(intr[3] - TRUE[3])), "k1_est": float(intr[4]), "k2_est": float(intr[5]),
            "full_image_err_px": full_err, "center_region_err_px": center_err, "zhang_init_ok": init_ok,
            "views": views}


def summarize(trials):
    keys = ["rms_train_px", "f_err_px", "sigma_f_px", "cx_err_px", "cy_err_px", "full_image_err_px",
            "center_region_err_px", "k1_est"]
    out = {}
    for k in keys:
        a = np.array([t[k] for t in trials])
        out[k] = {"median": float(np.median(a)), "p95": float(np.percentile(a, 95)), "max": float(a.max())}
    out["zhang_init_ok_frac"] = float(np.mean([t["zhang_init_ok"] for t in trials]))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=30)
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--out", default=str(LAB / "results"))
    args = ap.parse_args(argv)
    out = Path(args.out)
    rng = np.random.default_rng(args.seed)
    res = {"setup": {"true": dict(zip(["fx", "fy", "cx", "cy", "k1", "k2"], TRUE.tolist())),
                     "image": [W, H], "board_inner_corners": [NX, NY], "square_m": SQ, "views_per_calib": N_VIEWS,
                     "noise_px": NOISE_PX, "max_tilt_deg": MAX_TILT_DEG, "trials": args.trials, "seed": args.seed,
                     "regions_px": {k: list(v) for k, v in REGIONS.items()}}}
    trials = {}
    for sc in ("center", "full"):
        trials[sc] = [run_trial(rng, sc) for _ in range(args.trials)]
        res[sc] = summarize(trials[sc])
        res[sc]["per_trial"] = [{k: v for k, v in t.items() if k != "views"} for t in trials[sc]]
        s = res[sc]
        print(f"ST3 {sc:6s}: RMS tái chiếu {s['rms_train_px']['median']:.3f} px | |Δf| trung vị "
              f"{s['f_err_px']['median']:.2f} px (p95 {s['f_err_px']['p95']:.2f}) | sai lệch toàn ảnh "
              f"{s['full_image_err_px']['median']:.2f} px")
    # Độ nhạy: cùng thí nghiệm nhưng bàn cờ nghiêng ít hơn (≤ 25°), số lần thử bằng một nửa
    res["sensitivity_tilt_25deg"] = {}
    for sc in ("center", "full"):
        s = summarize([run_trial(rng, sc, max_tilt=25.0) for _ in range(max(3, args.trials // 2))])
        res["sensitivity_tilt_25deg"][sc] = s
        print(f"ST3 {sc:6s} (nghiêng ≤ 25°): |Δf| trung vị {s['f_err_px']['median']:.2f} px, "
              f"σ_f {s['sigma_f_px']['median']:.2f} px, sai lệch toàn ảnh {s['full_image_err_px']['median']:.2f} px")
    write_json(out / "stretch_ST3.json", res)
    plot(trials, out / "stretch_ST3_coverage.png")
    return 0


def plot(trials, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"center": "#d1495b", "full": "#2f6db5"}
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.4))
    for k, sc in enumerate(("center", "full")):
        for uv in trials[sc][0]["views"]:
            ax[k].plot(uv[:, 0], uv[:, 1], ".", ms=1.5, color=colors[sc])
        ax[k].set_xlim(0, W)
        ax[k].set_ylim(H, 0)
        ax[k].set_aspect("equal")
        ax[k].set_title(f"ST3 · bàn cờ '{sc}' ({N_VIEWS} ảnh)")
        ax[k].set_xlabel("u (px)")
        ax[k].set_ylabel("v (px)")
    for sc in ("center", "full"):
        rms = [t["rms_train_px"] for t in trials[sc]]
        fe = [t["full_image_err_px"] for t in trials[sc]]
        ax[2].scatter(rms, fe, s=12, color=colors[sc], label=sc)
    ax[2].set_yscale("log")
    ax[2].set_xlabel("RMS tái chiếu khi hiệu chuẩn (px)")
    ax[2].set_ylabel("sai lệch trên toàn ảnh (px)")
    ax[2].set_title("RMS như nhau, sai lệch toàn ảnh khác xa")
    ax[2].legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    raise SystemExit(main())

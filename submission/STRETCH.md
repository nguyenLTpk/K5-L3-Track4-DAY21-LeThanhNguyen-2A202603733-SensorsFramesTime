# Stretch (bài làm thêm)

| Mã | Trạng thái | Mã nguồn | Minh chứng |
|---|---|---|---|
| ST2 · τ bằng cross-correlation (+5) | Xong | `stretch/xcorr_offset.py` | `results/stretch_ST2.json`, `results/stretch_ST2_xcorr.png` |
| ST3 · Độ phủ bàn cờ (+3) | Xong | `stretch/calib_coverage.py` | `results/stretch_ST3.json`, `results/stretch_ST3_coverage.png` |
| ST1 · nuScenes-mini (+5) | Xong | `stretch/nuscenes_project.py` | `results/stretch_ST1.json`, `results/stretch_ST1_speed.png` |

Lệnh tái tạo (từ thư mục gốc repo, sau `python run.py all`):

```bash
python stretch/xcorr_offset.py --validate 20
python stretch/calib_coverage.py --trials 30
python stretch/nuscenes_project.py --dataroot <thư mục nuScenes, chứa v1.0-mini/ và samples/>
```

## ST2 · Ước lượng τ bằng cross-correlation, không dùng camera

### Cách làm

1. **Tốc độ quay từ LiDAR.** Lấy tâm cọc trong {L} ở mỗi vòng quét (`lib.poles.scan_centers`), tính góc phương vị β = atan2(y, x). Cọc đứng yên trong {W}, robot quay tại chỗ, nên β = hằng số − yaw. Vì vậy tốc độ quay đo bằng LiDAR giữa hai vòng quét liên tiếp của cùng một cọc là ω_L = −Δβ / Δt_raw, với t_raw = scan_stamp + t_rel.
2. **Tốc độ quay từ odom trên cùng khoảng, sau khi dời τ.** ω_O(τ) = [yaw(t2_raw − τ) − yaw(t1_raw − τ)] / (t2_raw − t1_raw). Dùng hiệu góc trên đúng khoảng của LiDAR nên không phải đạo hàm số odom (vốn nhiễu).
3. **Quét τ.** Quét τ từ −50 đến 250 ms, bước 0,5 ms. Với mỗi τ, tính tương quan chuẩn hoá (NCC) giữa hai chuỗi ω_L và ω_O(τ), chọn τ có NCC cực đại, rồi nội suy parabol quanh đỉnh.
4. **Cửa sổ dữ liệu.** Dùng cửa sổ 17,03–21,01 s, gồm cả lúc bắt đầu và lúc dừng quay; robot đã đứng yên vị trí. Có 233 cặp (cọc, hai vòng quét liền nhau).

### Kết quả trên log của tôi (`results/stretch_ST2.json`)

| | τ (ms) | Ghi chú |
|---|---|---|
| ST2, cross-correlation yaw-rate | **101,45** | NCC đỉnh = 0,995 |
| `estimate_tau` (camera, CP5, calib đã sửa) | 99,25 | chênh lệch xcorr − camera = +2,2 ms |
| `estimate_tau` với calib ban đầu chưa sửa | 77,5 | lệch vì lỗi yaw θ ≈ θ/ω khi quay |

**Kiểm sai số trên 20 log ngẫu nhiên** (`--validate 20`, sinh bằng `data/generate.py`, có đáp án):
- |Δτ| trung vị 0,84 ms, p95 4,47 ms, lớn nhất 4,94 ms;
- 20/20 log đạt ngưỡng 10 ms.

Cách này kém chính xác hơn `estimate_tau` (p95 khoảng 0,3 ms theo BENCHMARK) nhưng không cần camera.

### Vì sao chỉ dùng được khi robot quay (và cần lúc đổi tốc độ quay)

Hình `results/stretch_ST2_xcorr.png`, bên phải:
- **Chạy thẳng (S1).** Yaw rate bằng 0, nên ω_O(τ) ≈ 0 với mọi τ và không có tín hiệu để khớp: NCC chỉ dao động −0,019…0,015. Góc phương vị của cọc gần vẫn đổi (do tịnh tiến), nhưng không phải vì quay, nên mô hình β = hằng số − yaw cũng sai ở đây.
- **Quay đều, bỏ lúc bắt đầu và lúc dừng (17,65–20,35 s).** Yaw rate là hằng số (≈ 90°/s), dời τ không làm chuỗi odom thay đổi. NCC chỉ là nhiễu (−0,16…0,13), τ "tìm được" (−22 ms) vô nghĩa.
- **Chỉ có thông tin khi tốc độ quay thay đổi.** Đó là lúc tăng tốc (17,0–17,35 s) và lúc giảm tốc (sau 20,65 s), như hình bên trái. Vì vậy log hiệu chuẩn thời gian cần có các đoạn bắt đầu và dừng quay đủ gắt.
- **Khác với cách dùng camera.** `estimate_tau` dùng vị trí cọc trên ảnh khi quay đều, nên đo được τ cả khi tốc độ quay không đổi.

**Ưu điểm:** chỉ dùng hiệu góc giữa hai vòng quét, nên không phụ thuộc θ và d khi lắp LiDAR. Cách dùng camera thì bị lệch 21,75 ms nếu chưa sửa calib. Có thể dùng ST2 để kiểm chéo τ trước khi tin calib.

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng

### Thiết lập (`results/stretch_ST3.json` → `setup`)

- **Camera thật:** f = 800 px, (cx, cy) = (640, 360), ảnh 1280 × 720 (giống calib của lab), méo xuyên tâm k1 = −0,12, k2 = 0,03 theo mô hình `camera.distort`.
- **Bàn cờ và ảnh:** bàn cờ 9 × 6 góc trong, ô 4 cm; 15 ảnh mỗi lần hiệu chuẩn; nhiễu pixel 0,3 px; bàn cờ nghiêng tối đa ±45°.
- **Hai cách chụp:**
  - **center:** mọi góc bàn cờ nằm trong vùng giữa 40 % × 40 % của ảnh;
  - **full:** bàn cờ đặt ở khắp ảnh.
- **Hiệu chuẩn:** khởi tạo Zhang (homography → K), rồi Levenberg–Marquardt trên fx, fy, cx, cy, k1, k2 và pose từng ảnh. Viết bằng numpy, không dùng OpenCV.
- **Số lần thử:** mỗi cách 30 lần, seed 2026.
- **Ba chỉ số:**
  - RMS tái chiếu trên chính ảnh hiệu chuẩn (con số phần mềm thường báo);
  - |Δf|;
  - sai lệch trên toàn ảnh: chiếu cùng các tia bằng calib ước lượng và calib thật, rồi lấy RMS độ chênh trên lưới phủ cả ảnh.

### Kết quả (trung vị trên 30 lần, p95 trong ngoặc)

| | RMS tái chiếu (px) | \|Δf\| (px) | σ_f ước lượng (px) | sai lệch toàn ảnh (px) | sai lệch riêng vùng giữa (px) |
|---|---|---|---|---|---|
| center | 0,413 (0,422) | 1,51 (5,63) | 3,68 | **17,97 (50,5)** | 3,18 |
| full | 0,409 (0,421) | 1,52 (4,77) | 2,37 | **2,63 (5,13)** | 2,46 |
| center, nghiêng ≤ 25° | 0,41 | 4,36 | 5,41 | 13,35 | 3,58 |
| full, nghiêng ≤ 25° | 0,41 | 1,45 | 3,77 | 2,17 | 1,83 |

### Kết luận

1. **RMS tái chiếu như nhau ở cả hai cách** (0,41 px ≈ 0,3·√2, đúng bằng mức nhiễu). RMS chỉ cho biết mô hình khớp các điểm đã chụp, không cho biết mô hình đúng ở chỗ không có dữ liệu.
2. **Chụp ở giữa ảnh thì méo xuyên tâm bị ngoại suy sai ra rìa ảnh.** k1, k2 chỉ được ràng buộc ở r nhỏ. Sai lệch trên toàn ảnh là 18 px (p95 50 px), so với 2,6 px khi phủ đều, trong khi riêng vùng giữa ảnh hai cách gần như nhau (3,2 và 2,5 px). Với pipeline LiDAR → ảnh, điểm ở rìa ảnh sẽ lệch hàng chục pixel dù phần mềm báo "RMS 0,4 px".
3. **Về f:**
   - Khi bàn cờ được nghiêng nhiều (±45°), |Δf| trung vị của hai cách gần bằng nhau (1,5 px). Cách center có độ bất định lớn hơn: σ_f 3,7 so với 2,4 px, p95 5,6 so với 4,8 px.
   - Khi nghiêng ít (±25°), cách center sai f gấp 3 lần (4,4 so với 1,5 px). Lý do: khi các điểm chỉ ở r nhỏ, f và k1 bù trừ nhau, vì (1 + k1·r²) gần như là một hệ số tỉ lệ. Lúc đó f chỉ còn được xác định nhờ phối cảnh của bàn cờ nghiêng.
   - Tức là sai số f phụ thuộc cả độ phủ lẫn độ đa dạng góc nghiêng, còn sai lệch trên toàn ảnh thì phụ thuộc chủ yếu vào độ phủ.
4. **Nên làm khi hiệu chuẩn:**
   - Phủ bàn cờ tới các góc ảnh và nghiêng bàn cờ nhiều hướng.
   - Không chỉ nhìn RMS: xem độ bất định của tham số (σ_f) và kiểm calib trên một bộ ảnh riêng phủ cả ảnh.

## ST1 · Chiếu LiDAR lên ảnh trên nuScenes-mini, có và không bù ego-motion

### Cách làm (`stretch/nuscenes_project.py`)

- **Chọn sample.** Lấy 10 sample, mỗi scene của v1.0-mini một sample ở giữa scene. 10 scene này có tốc độ từ 0 đến 13 m/s, có cả lúc rẽ.
- **Chiếu hai cách.** Điểm LIDAR_TOP được chiếu lên CAM_FRONT theo hai cách:
  - (a) chỉ dùng ego-pose lúc LiDAR đo: {L} → ego(t_lidar) → {C};
  - (b) bù chuyển động như slide 49: {L} → ego(t_lidar) → global → ego(t_cam) → {C}.
- **Đo.** Chỉ giữ điểm có độ sâu > 1 m và nằm trong ảnh 1600 × 900 ở cả hai cách. Đo trung vị và p90 của |uv_a − uv_b|.
- **Tốc độ ego.** Tính từ ego-pose của sweep LiDAR ngay trước và ngay sau. Yaw rate tính từ góc quay giữa ego(t_lidar) và ego(t_cam).
- **Không cần nuscenes-devkit.** Script đọc thẳng các bảng JSON và tệp `.pcd.bin`, nên chạy trong `.venv` của lab. Dữ liệu để ngoài repo, không commit.

### Kết quả (`results/stretch_ST1.json`, `results/stretch_ST1_speed.png`)

| Scene | Tốc độ (m/s) | Yaw rate (°/s) | Xe dịch giữa t_lidar và t_cam (m) | Chênh trung vị (px) | Chênh p90 (px) |
|---|---|---|---|---|---|
| scene-0553 | 0,00 | 0,0 | 0,000 | 0,04 | 0,04 |
| scene-0757 | 0,01 | 0,0 | 0,000 | 0,23 | 0,29 |
| scene-1100 | 0,02 | −0,7 | 0,001 | 0,69 | 0,82 |
| scene-0103 | 2,43 | 0,4 | 0,085 | 2,81 | 8,76 |
| scene-0061 | 4,38 | **12,1** | 0,154 | 11,73 | 27,26 |
| scene-0916 | 4,84 | **−8,1** | 0,165 | 8,80 | 20,97 |
| scene-1094 | 6,97 | 1,8 | 0,262 | 12,14 | 28,63 |
| scene-0655 | 7,78 | 1,7 | 0,275 | 9,44 | 29,18 |
| scene-0796 | 12,03 | −0,1 | 0,419 | 15,68 | 42,73 |
| scene-1077 | 12,96 | 0,7 | 0,461 | 20,37 | 57,37 |

- **Độ lệch thời gian giữa camera và LiDAR.** Ở mọi sample, camera chụp trước timestamp LiDAR khoảng 34–37 ms (Δt = t_cam − t_lidar ≈ −35 ms). Trong khoảng đó, xe ở 13 m/s đi được 0,46 m.
- **Độ chênh tăng gần tuyến tính theo tốc độ.** Khớp trên cả 10 sample: khoảng **1,41 px cho mỗi m/s**, hệ số tương quan 0,95. Chỉ tính 8 sample đi gần thẳng (|yaw rate| < 2°/s): 1,43 px/(m/s), tương quan 0,98.
- **Khi xe đứng yên, độ chênh gần 0** (0,04–0,7 px). Phần còn lại là do ego-pose vẫn dao động nhẹ.
- **p90 lớn hơn trung vị khoảng 3 lần** (57 px ở 13 m/s). Khi xe tiến về phía trước, điểm gần và điểm lệch xa tâm ảnh (mặt đường, xe đỗ bên cạnh) dịch nhiều nhất: Δu ≈ (u − cx)·Δz/Z. Điểm xa gần tâm ảnh gần như không dịch. Điều này giống CP5, nơi cọc gần cho đường cost nhọn hơn cọc xa.
- **Rẽ làm độ chênh tăng thêm.** Hai sample đang rẽ (scene-0061 ở 12,1°/s, scene-0916 ở 8,1°/s) nằm trên đường xu hướng: ở cùng khoảng 4,5 m/s, chúng chênh 8,8–11,7 px. Đó là vì khi quay, mọi điểm dịch ngang khoảng f·ω·|Δt|, không phụ thuộc khoảng cách: 1266 · 0,211 rad/s · 0,036 s ≈ 9,7 px với scene-0061 và 6,1 px với scene-0916 (trường `rotation_only_pred_px`). Điều này khớp với kết luận của S3 trong lab: quay làm lệch thời gian lộ ra rõ nhất.

### Kết luận

Trên dữ liệu thật, bỏ qua chuyển động của xe trong khoảng 35 ms giữa lúc LiDAR quét và lúc camera chụp đã gây lệch 10–20 px (trung vị) khi xe chạy 7–13 m/s, và tới 57 px ở p90. Mức này lớn hơn nhiều so với sai số hiệu chuẩn thông thường (< 1 px), đủ để điểm LiDAR rơi ra ngoài khung bao của một người đi bộ ở xa.

Vì vậy, phép chiếu LiDAR → ảnh trên xe đang chạy phải đưa điểm về ego-pose lúc camera chụp (slide 49), giống `project_center_at_camera_time` ở CP5. Muốn chính xác hơn nữa thì phải dùng pose theo thời điểm của từng điểm (deskew), vì mỗi sweep LiDAR kéo dài 50 ms.

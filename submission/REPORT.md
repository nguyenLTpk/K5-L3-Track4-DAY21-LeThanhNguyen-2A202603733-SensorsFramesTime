# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số lắp đặt (extrinsics) giữa LiDAR và camera: ᴮT_L trong calib lệch so với thực tế một góc yaw θ và/hoặc dịch ngang d. Robot đứng yên nên thời gian không gây lệch; chỉ còn hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Lệch thời gian τ: scan_stamp của LiDAR trễ hơn thời điểm đo thật, nên khi ghép với ảnh ta dùng pose sai thời điểm; điểm bị đẩy theo hướng chạy một đoạn ≈ v·τ. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ f·d/Z, giảm theo 1/Z (cọc gần lệch nhiều, cọc xa gần như không). Lệch xoay θ cho Δu ≈ f·tanθ gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian τ: độ dời ≈ v·τ, tỉ lệ thuận với vận tốc (1,5 m/s lệch gấp đôi 0,75 m/s); khi quay thì lệch tỉ lệ với tốc độ góc × khoảng cách. Lệch hình học không phụ thuộc vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ 90°/s): khi quay, mọi cọc dịch nhanh trên ảnh (cỡ f·ω·τ px), nên đường cost theo τ có đáy nhọn nhất. S0 đứng yên thì không đo được τ; S2 chậm nên đáy thoải. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe): sai số tỉ lệ với quãng đường (sai hệ số thang đo ~1 %), tức tăng tuyến tính; IMU tích phân hai lần nên bias gia tốc gây sai số tăng theo t²; giữ mẫu GNSS cuối thì sai cả quãng đường đã đi (~45 m). |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,006 (chu kỳ trung vị 33,33 ms, jitter p95 0,58 ms) | 2 khoảng: t = 2,940 s dài 66,7 ms và t = 9,707 s dài 66,7 ms (mỗi khoảng mất 1 khung ảnh) | — |
| LiDAR | 10,000 (chu kỳ 100,0 ms, jitter p95 0,29 ms) | không có | 94,8 |
| odom | 100,0 | không có | 9,8 |
| GNSS | 10,0 | 1 khoảng: t = 11,95 s dài 3,10 s (đi dưới mái che, mất khoảng 30 mẫu) | 2052,1 |

IMU đo được 200,0 Hz và không mất mẫu. Độ cũ p95 của LiDAR gần bằng một chu kỳ quét (≈ 95 ms): lúc camera chụp, vòng quét mới nhất thường đã cũ gần 0,1 s. GNSS có p95 tới 2,05 s là do khoảng mất tín hiệu 3,1 s. Ở đoạn S0 (đứng yên 4,6 s), gyro có bias −0,01145 rad/s và yaw trôi −0,0526 rad; ngoại suy ra 60 s là −39,4°.

Sai số vị trí sau 30 s mất GNSS (m): IMU 20,17, encoder 0,56, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc đo được có bias b gần như không đổi. Tích phân lần một cho sai số vận tốc b·t, lần hai cho sai số vị trí ½·b·t², nên thời gian gấp đôi thì sai số gấp bốn (test `dead_reckon` kiểm Δp(60 s)/Δp(30 s) = 4). Trên log của tôi: 20,17 m ≈ ½ · 0,045 m/s² · 30² s² = 20,3 m, tức bias gia tốc khoảng 0,045 m/s². Encoder chỉ sai theo hệ số thang đo (0,56 m / 45 m ≈ 1,2 %), sai số tăng tuyến tính theo quãng đường. Giữ mẫu GNSS cuối thì sai đúng bằng quãng đường đã đi (1,5 m/s × 30 s = 45 m). Xem `results/fig_cp1_drift.png`.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 25,1 px (RMS ở S0; Δu từ 22,2 px ở cọc xa nhất đến 30,1 px ở cọc gần nhất, Δv < 0,2 px) | Sai số lắp LiDAR (extrinsics): ᴮT_L trong calib thiếu một góc yaw θ và một độ dịch ngang d. Robot đứng yên nên τ không gây lệch | Vẽ Δu theo 1/Z ở S0 rồi khớp Δu = a + b/Z. Lệch xoay cho phần a không đổi theo khoảng cách; lệch tịnh tiến cho phần b/Z. Ở đây cả hai cùng có (`kind` = both): cọc #1 (Z = 5,7 m) lệch 30,1 px, còn cọc #6 (Z = 34,7 m) vẫn lệch 22,2 px, nên không thể chỉ do d. Fit: a = 20,65 px, b = 53,2 px·m (`fig_cp4_du_vs_Z.png`) | θ = 1,489°, d = 5,25 cm (fit nhanh: 1,479° và 6,65 cm; fit bỏ qua 0,3 m giữa camera và LiDAR nên d lệch). RMS tái chiếu trước/sau khi sửa: 25,07 / 0,062 px | Sửa ᴮT_L theo quy ước của lab: ᴮT_L_mới = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)), coi ᴮT_C là đúng | Tệp calib: `results/calib_corrected.json` thay `calib.json` (thông số lắp đặt). Không sửa driver hay pipeline |
| Khi chạy: lệch 0,149 m theo hướng chạy ở 1,5 m/s (tâm cọc trong {W} dời so với S0 khi dùng τ = 0) | Lệch thời gian: `scan_stamp` do driver gắn lúc nhận dữ liệu, trễ hơn lúc bắt đầu quét thật τ. Dùng pose ở thời điểm sai nên điểm bị đẩy theo hướng chạy một đoạn v·τ | (1) So độ dời ở 1,5 và 0,75 m/s: lệch thời gian cho độ dời tỉ lệ với v, lệch hình học thì không. (2) So đường cost theo τ: S0 phẳng (không đo được τ), S3 có đáy nhọn (`fig_cp5_cost.png`) | τ = 99,25 ms. Độ dời ở S1/S2 = 0,149 / 0,076 m, tỉ lệ 1,96 ≈ 1,5/0,75. Suy ngược: τ_S1 = 99,4 ms, τ_S2 = 101,5 ms. RMS ở S3: 163,8 px khi τ = 0, còn 1,09 px khi τ = 99,25 ms | Trừ τ khỏi timestamp LiDAR: t_point = scan_stamp − τ + t_rel. Nội suy pose đúng thời điểm từng điểm, đưa về mốc ảnh (slide 49) và deskew | Driver gắn timestamp LiDAR (gắn lúc bắt đầu quét, hoặc trừ τ đã đo). Bước nội suy pose trong pipeline phải dùng t_point và t_meas, không dùng t_recv (lỗi B4) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C?
   - Mọi phép đo ở đây đều so một điểm LiDAR với chính điểm đó trên ảnh, qua chuỗi ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Với mọi phép biến đổi cứng X, hai cặp (ᴮT_L, ᴮT_C) và (X·ᴮT_L, X·ᴮT_C) cho cùng ᶜT_L, nên cho đúng cùng một phần dư pixel. Ví dụ: xoay ᴮT_L thêm 1,49° hay xoay ᴮT_C ngược lại 1,49° đều khớp ảnh như nhau.
   - Muốn tách hai lỗi này cần một tham chiếu gắn với {B}: mốc đã đo trên thân robot, hoặc so mỗi cảm biến với odometry/bản đồ khi robot chuyển động (hand-eye calibration). Vì vậy lab quy ước giữ ᴮT_C và chỉ sửa ᴮT_L.

2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? (`curves.S0`–`curves.S3` trong `results/cp5_time.json`)
   - **S0 phẳng.** Robot đứng yên nên pose ở mọi thời điểm như nhau, đổi τ không làm điểm dịch chuyển. RMS chỉ dao động 0,87–0,96 px trên toàn dải −50…250 ms (đó là mức nhiễu sau khi sửa calib).
   - **S1 có đáy rõ, S2 thoải.** Khi chạy thẳng, sai τ một lượng Δ làm điểm dịch v·Δ dọc trục quang. Độ dịch pixel xấp xỉ (u − cx)·v·Δ/Z, tức lớn ở cọc gần và lệch tâm ảnh. S1 có cọc #1 và #2 ở gần: RMS từ 1,02 px (τ = 100 ms) lên 10,1 px (τ = 0) và 18,9 px (τ = 250 ms); vùng RMS < 2 lần cực tiểu rộng 84–114 ms. Ở S2, vận tốc chỉ còn một nửa và robot đã đi qua cọc #1, #2 (camera chỉ thấy cọc #3–#6, xa hơn 7 m). Vì vậy RMS chỉ dao động 0,83–1,44 px trên toàn dải: đáy rất thoải, gần như không đo được τ.
   - **S3 nhọn nhất.** Khi quay 90°/s, sai τ một lượng Δ làm mọi cọc dịch ngang khoảng f·ω·Δ ≈ 800 · 1,571 · Δ px, ở mọi khoảng cách (≈ 12,6 px mỗi 10 ms). RMS từ 1,49 px ở 100 ms lên 164 px ở τ = 0 và 260 px ở 250 ms; vùng < 2 lần cực tiểu chỉ rộng 98–100 ms. Đường total có cực tiểu chính xác nhờ S3.

3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào?
   - **Chỉ có log đứng yên:** tìm được extrinsics hình học giữa LiDAR và camera (ᶜT_L: θ và d, nhờ có cọc ở nhiều khoảng cách), bias gyro (−0,0115 rad/s) và tần số, độ cũ của các luồng. Không tìm được τ, vì đường cost S0 phẳng. Cũng không tách được lỗi ᴮT_L với ᴮT_C (câu 1), và không kiểm được deskew.
   - **Sau va chạm, log cần có:**
     - một đoạn đứng yên, có vật mốc ở cả gần lẫn xa (5–35 m), để tách θ với d;
     - một đoạn quay tại chỗ đủ nhanh (≈ 90°/s), để đo τ chính xác (đáy cost nhọn) và kiểm deskew;
     - hai đoạn chạy thẳng ở hai tốc độ khác nhau, có vật mốc gần, để kiểm lại rằng độ dời tỉ lệ với v (và về 0 khi τ đúng).
   - Nên quay theo cả hai chiều để kiểm tính đối xứng. Phải sửa calib (đoạn đứng yên) trước khi đo τ (đoạn quay).

4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 77,5 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −21,75 ms. Giải thích kết quả:
   - Khi robot quay, một lệch yaw cố định θ trong calib không phân biệt được với một lệch thời gian: điểm LiDAR lệch θ cũng giống như được đo sớm hoặc muộn θ/ω. Với θ = 1,489° và ω = 90°/s, θ/ω = 16,5 ms. Phần d = 5,25 cm cũng làm lệch thêm, vì khi quay LiDAR lệch tâm quét một cung tròn quanh tâm robot.
   - Hàm `estimate_tau` cộng cost của S1–S3, và S3 chiếm phần lớn cost. Vì vậy với calib chưa sửa, τ bị kéo lệch 21,75 ms (77,5 so với 99,25 ms), vượt ngưỡng 10 ms. Con số này nằm trong khoảng 11–22 ms mà BENCHMARK.md nêu cho trường hợp quên sửa extrinsics.
   - Kết luận: phải sửa extrinsics (CP4) trước, rồi mới đo τ (CP5). Dùng calib đã sửa, τ = 99,25 ms khớp với cách suy ngược từ độ dời ở S1 (99,4 ms) và khớp với cách đo độc lập không dùng camera ở stretch ST2 (101,4 ms).

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K"; nhận (0,45; −0,3) thay vì (0,1; 0,05) cho pixel (720; 400). Kéo theo `backproject` và `ray` sai | Đảo chỗ cx và cy: dùng K[1, 2] (cy = 360) làm cx và K[0, 2] (cx = 640) làm cy. Với ảnh vuông thì cx = cy nên test không phát hiện được lỗi | x = (u − K[0, 2]) / K[0, 0], y = (v − K[1, 2]) / K[1, 1] |
| B2 `frames.chain` | `test_chain_order_b2`: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước". Với A = (rot_z 90°, t = (1, 0, 0)) và B = (I, t = (0, 2, 0)): bản lỗi cho t = (1; 2; 0), đúng phải là (−1; 0; 0). Ví dụ slide 36 sai theo | Vòng lặp nhân bên trái (`out = T @ out`), nên chain(A, B, C) thành C·B·A, đảo thứ tự phép biến đổi | Nhân bên phải: `out = out @ T`, để chain(A, B, C) = A·B·C |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục"; nhận (10; 1; −0,5) | Hàng y_B ghi +x_C thay vì −x_C. Ma trận có định thức −1, tức là phép phản xạ chứ không phải phép xoay; trái/phải bị đảo | Hàng thứ hai là [−1, 0, 0]. Kiểm lại det = +1 |
| B4 `timing.camera_time` | `test_camera_time_b4`: "ghép theo thời điểm đo, không theo lúc nhận"; nhận (1,03; 2,03) thay vì (1,0; 2,0). Hậu quả: τ ước lượng lệch thêm đúng độ trễ truyền 30 ms | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (giữa lúc phơi sáng) | `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Lệch khi đứng yên là do extrinsics. Ở S0, Δv < 0,2 px và RMS tái chiếu giảm từ 25,07 xuống 0,062 px khi chỉ sửa ᴮT_L (θ = 1,489°, d = 5,25 cm), không cần đụng tới thời gian.
2. **Đúng.** Lệch thêm khi chạy là do τ. Với τ = 0, tâm cọc dời 0,149 m theo hướng chạy ở 1,5 m/s. Khi dùng τ = 99,25 ms, độ dời còn 0,0002 m.
3. **Đúng.** Phần lệch theo khoảng cách là lệch tịnh tiến (b/Z = 53,2/Z px: 9,4 px ở cọc 5,7 m, 1,5 px ở cọc 34,7 m). Phần không đổi theo khoảng cách là lệch xoay (a = 20,65 px). Tôi đã dự đoán đúng cả hai loại cùng có ("θ và/hoặc d"); fit xác nhận `kind` = both.
4. **Đúng phần chính, sai một chi tiết.** Đúng: độ dời tỉ lệ với vận tốc (0,149 / 0,076 m, tỉ lệ 1,96 ≈ 2). Chưa chính xác: tôi viết "khi quay thì lệch tỉ lệ với tốc độ góc × khoảng cách". Tính bằng mét thì đúng như vậy, nhưng tính bằng pixel thì lệch do quay ≈ f·ω·Δτ, không phụ thuộc khoảng cách. Chính vì thế S3 cho đáy cost nhọn ở mọi cọc (164 px khi τ = 0).
5. **Đúng.** S3 cho đáy nhọn nhất: vùng < 2 lần cực tiểu chỉ rộng 98–100 ms, so với 84–114 ms ở S1. S2 gần như phẳng (0,83–1,44 px), còn S0 phẳng hoàn toàn.
6. **Đúng.** Encoder sai 0,56 m, IMU 20,17 m, giữ mẫu GNSS cuối 45,00 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1399 / 0,0167 m (`results/cp5_deskew.json`, trung vị trên 32 vòng quét ở S3).

Deskew sửa được gì, không sửa được gì:
- **Sửa được:** méo trong một vòng quét do robot chuyển động trong 100 ms quét. Mỗi điểm được đưa về {B} tại đầu vòng quét bằng pose đúng thời điểm đo của nó (t0 + t_rel). Khi quay 90°/s, tường cong 14 cm, sau deskew còn 1,7 cm, gần mức nhiễu khoảng cách của LiDAR (2 cm). Xem `results/fig_cp5_deskew.png`.
- **Không sửa được:**
  - Deskew chỉ đúng khi τ và pose đúng; nếu τ sai, deskew dùng sai pose và tường vẫn méo.
  - Không bù được lệch giữa vòng quét và thời điểm chụp ảnh (việc đó cần bước đưa về mốc ảnh ở slide 49), không sửa được extrinsics sai.
  - Không xử lý được vật tự chuyển động (người đi bộ), vì deskew giả sử thế giới đứng yên.
  - Không sửa được nhiễu đo hay sai số của chính odometry.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
- **Odometry được coi là đúng** (nhiễu 2 mm và 0,03°). Trên robot thật, odom trượt bánh, có độ trễ riêng và bị trôi. Khi đó τ ước lượng là độ lệch giữa LiDAR và odom chứ không phải so với thời gian thật, và cost S3 có thể bị kéo lệch bởi sai số tỉ lệ của gyro.
- **τ không đổi.** Thực tế τ có thể trôi theo nhiệt độ hoặc tải CPU, và có jitter từng gói. Cần đồng bộ phần cứng (PTP, PPS) hoặc đo lại τ định kỳ.
- **Điểm LiDAR đã được phân đoạn sẵn, cọc là hình trụ biết bán kính, camera đã báo sẵn pixel của cọc.** Thực tế phải tự tìm tương ứng, sẽ có ghép sai và vật bị che. Sai số θ và d sẽ lớn hơn mức 0,004° và 0,1 cm đạt được ở đây.
- **Camera không méo (dist = 0), K đúng tuyệt đối.** Thực tế sai số K và méo xuyên tâm (xem stretch ST3) cộng vào phần dư pixel và có thể bị nhầm thành lệch extrinsics.
- **Chỉ lệch yaw và lệch ngang.** Thực tế có thể lệch cả roll, pitch và lệch theo x, z. Mô hình Δu = a + b/Z không còn đủ; cần tối ưu đủ 6 bậc tự do và cần vật mốc ở nhiều độ cao.
- **Môi trường tĩnh, mặt đất phẳng, mọi sai lệch chỉ đến từ cảm biến.** Với người đi bộ thật, vật tự chuyển động sẽ trộn vào độ dời do τ.
- **Kết luận.** Quy trình chẩn đoán (đứng yên để tìm hình học → quay để tìm thời gian → kiểm bằng hai tốc độ) vẫn đúng, nhưng con số và độ chính xác trên robot thật sẽ kém hơn, và cần nhiều vòng kiểm hơn.

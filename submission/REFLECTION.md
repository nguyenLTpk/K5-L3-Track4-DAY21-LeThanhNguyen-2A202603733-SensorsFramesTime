# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (mô hình Claude Opus 5.5), chạy trong VS Code trên repo này | Đọc tài liệu lab; viết các TODO trong `starter/` và sửa B1–B4; chạy `run.py check`, `run.py all`, `evaluate.py`; viết nháp `REPORT.md`, `REFLECTION.md`; viết mã stretch ST1–ST3 và `submission/STRETCH.md`. AI đã đọc toàn bộ repo công khai, gồm cả `tests/` và `tests/fixtures/params_public.json` (tệp test dùng để chấm). Mã nộp không đọc và không hard-code giá trị nào từ fixture hay log | (1) Dự đoán 4 do AI viết: "khi quay thì lệch tỉ lệ với tốc độ góc × khoảng cách". Đúng nếu tính bằng mét, nhưng sai nếu tính bằng pixel: lệch do quay ≈ f·ω·Δτ, không phụ thuộc khoảng cách. Phát hiện khi đối chiếu với đường cost S3 (mục 6 của báo cáo). (2) ST3: lần chạy đầu cho \|Δf\| của cách "full" lớn hơn cách "center", và tiêu đề hình ghi "sai số f khác nhau". Kiểm lại thấy LM đã hội tụ (RMS ở nghiệm thấp hơn RMS ở tham số thật), tức f thật sự bị ràng buộc yếu. Chạy nhiều seed và đổi góc nghiêng thì thấy sai số f phụ thuộc góc nghiêng nhiều hơn vùng phủ; khác biệt lớn nằm ở sai lệch trên toàn ảnh. Đã sửa hình và kết luận theo số đo. (3) ST1: bộ dữ liệu giả dùng để kiểm mã lúc đầu tích luỹ yaw và vị trí theo thời gian tuyệt đối, xe chạy ra khỏi vùng có điểm. Phát hiện vì phép so sánh báo mảng rỗng; đã sửa và kiểm lại, cách (b) khớp đáp án tới 1e-4 px |

Một kết quả tôi tự kiểm chứng và cách kiểm tra:
- **Kiểm trên log của tôi.** Tôi so kết quả trên log của mình với tham số thật mà `data/generate.py` sinh từ MSHV (dùng `variant_from_seed(seed_from_mshv(...))` ở ngoài mã nộp, chỉ để kiểm):
  - θ = 1,4889° so với thật 1,4858°;
  - d = 5,254 cm so với thật 5,251 cm;
  - τ = 99,25 ms so với thật 99,40 ms.
- **Kiểm trên 20 log ngẫu nhiên.** Tôi chạy thêm 20 log ngẫu nhiên có đáp án. Mọi log đều đạt ngưỡng: |Δθ| ≤ 0,007°, |Δd| ≤ 0,13 cm, |Δτ| ≤ 0,23 ms, RMS tường sau deskew ≤ 1,68 cm. Các số này khớp bảng tham chiếu trong BENCHMARK.md.
- **Kiểm chéo τ bằng cách khác.** Tôi đo τ bằng một cách độc lập không dùng camera (ST2, tương quan yaw-rate) được 101,4 ms, khớp với `estimate_tau` trong khoảng 2 ms.

## Việc tốn nhiều thời gian nhất

CP5 và phần giải thích của nó:
- Viết chuỗi {L} → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam) → {C} cho nhiều điểm cùng lúc, và hiểu vì sao phải ghép camera theo `t_meas` (lỗi B4 làm τ lệch thêm 30 ms).
- Giải thích vì sao τ theo calib ban đầu (77,5 ms) lệch 21,75 ms so với τ theo calib đã sửa (99,25 ms). Khi robot quay, lệch yaw θ không phân biệt được với lệch thời gian θ/ω ≈ 16,5 ms.
- Giải thích vì sao đường cost S2 gần như phẳng: robot đã đi qua các cọc gần.
- Ngoài phần chính, stretch ST3 tốn thời gian vì phải tự viết hiệu chuẩn Zhang + Levenberg–Marquardt bằng numpy và kiểm lại một kết luận ban đầu sai.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

- **Thứ tự kiểm.** Trước khi tin bất kỳ phép chiếu LiDAR → ảnh nào, tôi sẽ kiểm timestamp trước rồi mới kiểm calib:
  1. Ghi một log có đoạn quay tại chỗ và xem đường cost theo τ có đáy nhọn ở đâu.
  2. Đồng thời kiểm driver gắn timestamp lúc nào: lúc bắt đầu quét, lúc kết thúc, hay lúc nhận gói.
  3. Kiểm ảnh dùng thời điểm phơi sáng hay thời điểm nhận.
- **Vì sao không kiểm calib trước.** Lệch thời gian và lệch yaw trông giống nhau khi robot quay. Nếu sửa calib bằng log đang chuyển động, phần lỗi thời gian sẽ bị "nhét" vào extrinsics. Vì vậy phải hiệu chuẩn hình học bằng đoạn đứng yên, rồi mới đo τ bằng đoạn quay, và kiểm lại bằng hai tốc độ chạy thẳng.

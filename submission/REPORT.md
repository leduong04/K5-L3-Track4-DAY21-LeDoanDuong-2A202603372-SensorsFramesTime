# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai lệch extrinsic giữa LiDAR và camera, có thể gồm sai lệch xoay hoặc tịnh tiến. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Sai lệch timestamp giữa hai cảm biến, khiến robot di chuyển trong khoảng thời gian lệch. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Sai lệch tịnh tiến giảm theo khoảng cách (xấp xỉ 1/Z); sai lệch xoay gần như không đổi. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Sai lệch thời gian: độ dịch vị trí tăng theo vận tốc khi độ lệch timestamp cố định. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 quay 90°/s, vì chuyển động quay tạo tín hiệu rõ để ước lượng độ lệch thời gian. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Dự đoán encoder đáng tin hơn IMU trong 30 giây nếu bias IMU tích lũy; giữ mẫu GNSS cuối không phản ánh chuyển động. |

## 2. Cảm biến (CP1)

Số liệu lấy từ `results/cp1_sensors.json`.

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---:|---|---:|
| Camera | 30.016 | 11.073 s (66.69 ms); 18.474 s (66.87 ms) | — |
| LiDAR | 9.999 | Không có | 90.04 |
| Odom | 100.000 | Không có | 9.88 |
| GNSS | 10.000 | 11.950 s (3.10 s) | 2052.12 |

IMU có tần số đo được 200 Hz, không ghi nhận khoảng mất mẫu.

Sai số vị trí sau 30 s mất GNSS:
- IMU: 26.314 m.
- Encoder: 0.313 m.
- Giữ mẫu GNSS cuối: 45.000 m.

Sai số vị trí của IMU tăng theo t² vì sai số gia tốc do bias khi tích phân lần thứ nhất tạo sai số vận tốc tăng tuyến tính theo thời gian; tích phân lần thứ hai tạo sai số vị trí tăng theo bình phương thời gian. Kết quả mô phỏng cho thấy encoder có sai số nhỏ hơn đáng kể trong tình huống này.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch khoảng 17.62 px | Sai extrinsic giữa LiDAR và camera | Đo residual pixel theo độ sâu Z; thành phần phụ thuộc 1/Z chỉ ra lỗi tịnh tiến, thành phần gần hằng số gợi ý lỗi góc | θ = -1.029°, d = -4.843 cm; sau refine θ = -1.027°, d = -4.063 cm. RMS tái chiếu từ 17.621 px xuống 0.087 px | Ước lượng và hiệu chỉnh góc xoay, độ tịnh tiến bằng pole residuals và tối thiểu hóa RMS | `starter/extrinsics.py`, calibration `T_B_L` |
| Khi chạy: độ dịch khoảng 0.108 m ở S1 trước hiệu chỉnh | Timestamp giữa camera và LiDAR không đồng bộ | So sánh residual theo các đoạn chuyển động có vận tốc khác nhau; độ dịch tỷ lệ với vận tốc là dấu hiệu lỗi thời gian | τ = 71 ms; trước hiệu chỉnh: S1 = 0.1081 m, S2 = 0.0539 m; sau hiệu chỉnh: S1 = 0.00145 m, S2 = 0.00071 m | Ước lượng τ bằng cách tìm cực tiểu tổng cost trên các đoạn chuyển động, sau đó đồng bộ thời điểm đo | `starter/timing.py`, dùng `t_meas` và nội suy pose |

Hình dẫn chứng:
- `results/fig_cp4_du_vs_Z.png`
- `results/fig_cp5_cost.png`

## 4. Đo được và không đo được

**1. Vì sao chỉ xác định được ᶜT_L mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C?**

Phép chiếu chỉ quan sát được phép biến đổi tương đối giữa LiDAR và camera:

ᶜT_L = (ᴮT_C)⁻¹ ᴮT_L.

Nếu chỉ có các quan sát tương đối này, nhiều cặp biến đổi ᴮT_L và ᴮT_C khác nhau vẫn có thể tạo ra cùng một ᶜT_L. Vì vậy không thể xác định độc lập cảm biến nào bị lắp sai nếu thiếu một hệ quy chiếu ngoài đã biết hoặc phép đo hiệu chuẩn độc lập.

**2. Vì sao cost theo τ khác nhau giữa S0, S2 và S3?**

- S0 đứng yên: cost gần như phẳng vì robot không có chuyển động đáng kể để tạo ra tín hiệu phân biệt các timestamp. Minimum của đường S0 nằm tại 26 ms nhưng không phải ước lượng đáng tin cậy.
- S2 chạy 0.75 m/s: cost có đáy thoải, minimum tại 66 ms. Chuyển động tịnh tiến tạo tín hiệu nhưng độ nhạy thấp hơn S1.
- S3 quay 90°/s: cost có đáy rõ và nhọn hơn, minimum tại 72 ms. Chuyển động quay làm hướng quan sát thay đổi nhanh nên sai lệch thời gian thể hiện rõ.
- Tổng hợp các đoạn cho minimum tại 70 ms trên lưới thô; kết quả tinh chỉnh cuối cùng là 71 ms.

Các số liệu trên lấy từ `curves.S0` đến `curves.S3` trong `results/cp5_time.json` và hình `results/fig_cp5_cost.png`.

**3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì?**

Có thể kiểm tra hình học tương đối và ước lượng một số thành phần extrinsic nếu dữ liệu có đủ vật chuẩn ở nhiều độ sâu. Tuy nhiên, không thể ước lượng đáng tin cậy time offset từ chuyển động khi robot đứng yên vì pose gần như không đổi theo thời gian. Muốn hiệu chuẩn lại sau va chạm cần log có đoạn đứng yên để kiểm tra hình học, đoạn chạy thẳng ở ít nhất hai vận tốc, và đoạn quay để tăng khả năng quan sát time offset. Vật chuẩn cũng cần phân bố ở nhiều khoảng cách và hướng.

**4. So sánh τ trước và sau hiệu chỉnh extrinsic**

Trong `results/cp5_time.json`:
- τ theo calibration ban đầu: 85.75 ms.
- τ sau hiệu chỉnh: 71.00 ms.
- Chênh lệch ban đầu trừ đã sửa: 14.75 ms.

Điều này cho thấy lỗi extrinsic có thể ảnh hưởng đến residual dùng để ước lượng time offset. Nếu hình học tương đối chưa được hiệu chỉnh, thuật toán có thể giải thích một phần sai lệch hình học thành sai lệch thời gian. Vì vậy cần hiệu chỉnh extrinsic trước khi kết luận về τ.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Với pixel (720, 400), kết quả không đạt normalized coordinate (0.1, 0.05) | Lấy sai vị trí principal point trong ma trận nội tại K | Lấy cx = K[0,2], cy = K[1,2], sau đó chuẩn hóa theo fx, fy |
| B2 `frames.chain` | `chain(A, B)` không bằng `A @ B`; thứ tự áp dụng phép biến đổi bị đảo | Nhân ma trận sai thứ tự | Trả về A @ B; phép biến đổi bên phải được áp dụng trước |
| B3 `frames.R_B_from_C` | Điểm camera (1, 0.5, 10) không biến đổi thành (10, -1, -0.5) | Ma trận quay từ hệ camera sang hệ body sai quy ước trục | Dùng đúng ánh xạ trục camera sang body và kiểm tra định thức bằng 1 |
| B4 `timing.camera_time` | Timestamp camera trả về không khớp thời điểm đo [1.0, 2.0] trong test | Dùng `t_recv` (thời điểm nhận) thay vì `t_meas` (thời điểm đo) | Trả về timestamp `t_meas` |

## 6. Đối chiếu dự đoán

1. **Dự đoán 1 – Đúng.** Khi đứng yên, residual tái chiếu ban đầu có RMS 17.621 px. Sau hiệu chỉnh extrinsic, RMS giảm còn 0.087 px. Đây là bằng chứng sai lệch hình học là nguyên nhân chính.
2. **Dự đoán 2 – Đúng.** Sai lệch thời gian làm điểm chiếu lệch theo chuyển động của robot. Trước hiệu chỉnh, độ dịch ở S1 là 0.1081 m và S2 là 0.0539 m.
3. **Dự đoán 3 – Đúng.** Thành phần residual phụ thuộc độ sâu được mô hình hóa theo dạng a + b/Z. Kết quả phân loại cho thấy cả thành phần góc và tịnh tiến đều hiện diện.
4. **Dự đoán 4 – Đúng.** Với cùng time offset, độ dịch ở S1 (1.5 m/s) gần gấp đôi S2 (0.75 m/s): tỷ lệ đo được 2.006.
5. **Dự đoán 5 – Đúng một phần.** S3 có cost theo τ rõ và nhọn, minimum tại 72 ms; đây là đoạn giàu thông tin về time offset. S1 cũng có tín hiệu tốt, minimum tại 70 ms. S0 gần như không cung cấp thông tin chuyển động.
6. **Dự đoán 6 – Đúng.** Trong 30 s mất GNSS, encoder sai số 0.313 m, IMU sai số 26.314 m và giữ GNSS cuối sai số 45 m. Encoder tốt nhất trên log mô phỏng này.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng trước/sau deskew:
- Trước: 0.14172 m.
- Sau: 0.01661 m.

Số liệu lấy từ `results/cp5_deskew.json`, đoạn S3 với 32 scans.

Deskew bù chuyển động của robot trong thời gian một lượt quét LiDAR bằng cách đưa các điểm về cùng một mốc thời gian thông qua nội suy pose. Nhờ đó giảm méo hình học do robot di chuyển hoặc quay khi LiDAR đang quét. Deskew không tự sửa được extrinsic sai, time offset sai, nhiễu đo, vật thể chuyển động độc lập hoặc sai số của mô hình odometry.

## 8. Giới hạn

Đây là log mô phỏng nên chuyển động, cảm biến và nhiễu có tính kiểm soát hơn robot thật. Robot thật có thể có rung động, trượt bánh, độ trễ xử lý không ổn định, timestamp từ nhiều clock khác nhau, mất gói tin, nhiễu môi trường và vật thể chuyển động. Mô hình mô phỏng cũng không phản ánh đầy đủ sai số lắp đặt và thay đổi cơ khí sau va chạm.

Vì vậy các kết quả hiệu chuẩn và độ chính xác đo được trong lab không thể mặc định áp dụng nguyên vẹn cho robot thật. Khi triển khai cần kiểm tra đồng bộ clock, xác minh timestamp đo thực tế, thu dữ liệu ở nhiều vận tốc và hướng quay, đánh giá residual trên dữ liệu độc lập và kiểm tra lại sau khi lắp đặt hoặc va chạm.

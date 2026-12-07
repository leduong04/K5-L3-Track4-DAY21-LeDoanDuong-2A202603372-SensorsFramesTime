# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| ChatGPT | Hỗ trợ đọc yêu cầu lab, phân tích lỗi, đề xuất cách triển khai các hàm cảm biến, camera, hệ tọa độ, extrinsic và timing; hỗ trợ đọc kết quả test và hoàn thiện báo cáo | Các đề xuất của AI không được xem là đúng ngay. Tôi kiểm chứng bằng unit test, checkpoint và evaluation trên log. Ví dụ, với B4 cần phân biệt thời điểm đo `t_meas` và thời điểm nhận `t_recv`; test xác nhận kết quả phải lấy từ `t_meas`. |

Một kết quả tôi tự kiểm chứng là hiệu quả deskew: đọc `results/cp5_deskew.json` và xác nhận RMS tường giảm từ 0.14172 m xuống 0.01661 m; đồng thời test CP5 và evaluation công khai đều đạt.

## Việc tốn nhiều thời gian nhất

Phần tốn nhiều thời gian nhất là phân biệt và hiệu chỉnh lỗi extrinsic với lỗi time offset. Hai loại lỗi đều làm điểm LiDAR chiếu lệch khỏi vị trí trong ảnh. Tôi phải kết hợp residual theo độ sâu, các đoạn chuyển động có vận tốc khác nhau, đường cost theo τ và kết quả tái chiếu để tránh nhầm lỗi hình học thành lỗi thời gian.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Tôi sẽ kiểm tra tính đồng bộ timestamp giữa camera, LiDAR và odometry, đặc biệt phân biệt timestamp lúc cảm biến đo với timestamp lúc dữ liệu được nhận. Sau đó kiểm tra extrinsic bằng vật chuẩn ở nhiều khoảng cách và xác minh lại bằng các đoạn chạy thẳng, quay tại chỗ.

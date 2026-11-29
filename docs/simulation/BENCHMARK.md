# Benchmark độc lập trong MuJoCo

Kết quả dùng seed 60401–60409. Cấu hình được chọn từ tập lựa chọn trước khi chạy và được xác nhận bằng mã băm trong chương trình benchmark. Sáu phương án nhận cùng quỹ đạo, nhiễu theo seed, tải, nhiễu momen và độ trễ, với cùng trần motor. Hai ca tải bám theo mô hình danh nghĩa không tải. Một ca quá tải 6 kg được phân tích riêng.

| Phương án | Ca trong miền đạt | RMSE khớp trung bình (rad) | RMSE TCP trung bình (mm) | RMS tốc độ đổi momen trung bình (N·m/s) |
|---|---:|---:|---:|---:|
| HAC gốc | 8/8 | .008303 | 12.279 | 22.56 |
| HAC điều chỉnh luật | 8/8 | .005956 | 8.535 | 25.71 |
| HAC điều chỉnh ngữ nghĩa | 8/8 | .005416 | 7.672 | 26.31 |
| **HAC kết hợp** | **8/8** | **.005346** | **7.573** | **22.82** |
| PD momen | 8/8 | .004553 | 6.296 | 24.88 |
| Servo vị trí | 8/8 | .007136 | 11.008 | 18.69 |

Các giá trị là trung bình theo ca, mỗi ca có trọng số bằng nhau. Ngưỡng benchmark nội bộ của ca không tải là 0,018 rad và 18 mm, của ca có tải là 0,045 rad và 75 mm. Đồng thời yêu cầu chạy đủ thời lượng, không tự tiếp xúc ở các mẫu điều khiển, không vi phạm giới hạn khớp, tốc độ hoặc actuator, không có trạng thái ngoài dự kiến. Bài bước yêu cầu sai số từng khớp ≤0,02 rad và giữ đến hết ca trong tối thiểu 160 ms. Trạng thái chờ gói đầu tiên theo độ trễ thiết kế được đếm và lưu riêng.

| Ca kiểm thử HAC kết hợp | RMSE khớp (rad) | RMSE TCP (mm) | Ghi chú |
|---|---:|---:|---|
| Chuyển đoạn khớp | .00073 | .016 | Chuyển đoạn quintic |
| Đường thẳng TCP | .000004 | .004 | Hướng TCP cố định |
| Bước qua dốc mượt | .00053 | .037 | Quá điều chỉnh tối đa 0,127%, xác lập ngay mẫu cuối dốc |
| Nhiễu đo | .00059 | .392 | Tốc độ đổi momen 93,97 N·m/s RMS |
| Tải giả định 0,8 kg | .01674 | 29.223 | J3 vượt momen định mức tại 26,80% số mẫu |
| Trễ lệnh 24 ms | .00786 | 3.638 | Quá điều chỉnh 0,160%, vào dải xác lập ở mẫu đầu sau dốc |
| Xung momen 80 ms | .00164 | 2.618 | Xung ngoại lực suy rộng ở sáu trục |
| Tải, nhiễu, trễ và xung | .01468 | 24.658 | Tải 0,7 kg, trễ 16 ms |

HAC kết hợp giảm 38,3% RMSE TCP trung bình so với HAC gốc. PD momen có RMSE trung bình thấp hơn HAC kết hợp ở cả khớp và TCP trong phép so sánh này. Lỗi có tải vẫn đáng kể vì feedforward dùng mô hình không tải. Trong ca 6 kg, HAC kết hợp mất bám với RMSE TCP 626 mm, 150 tick lỗi trạng thái do vượt tốc độ, 369 tick từ chối tham chiếu khi chưa thể nối lại, 21 tick có tiếp xúc và 12,39% mẫu momen khớp chạm trần. Đây là ca thất bại, dù bộ giới hạn momen và tốc độ đổi momen vẫn có hiệu lực trong vết mô phỏng.

HAC kết hợp mất 91/103/170 µs tại p50/p95/p99 trên máy chạy, gồm xác thực gói, động lực học danh nghĩa, suy luận và giới hạn momen. Thời gian này không gồm bước vật lý, truyền thông hoặc lịch hệ điều hành ngoài hàm điều khiển. HAC gốc có một cực đại 20,7 ms trong lần đo. Chưa đo deadline hoặc worst-case execution time trên đích nhúng.

- [Báo cáo từng ca, gồm RMS theo khớp, trạng thái, bão hòa và thời gian tính](../../artifacts/benchmark.json)
- [Vết mô phỏng NPZ cho mọi ca và phương án](../../artifacts/benchmark_traces.npz)
- [Đồ thị theo thời gian](../../artifacts/benchmark.png)

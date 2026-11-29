# B601-RS Control Studio

Từ thư mục gốc, chạy `rtk .venv/bin/python -m b601.desktop`. Trên máy đã cài launcher, mở **B601-RS Control Studio** trong menu ứng dụng. App cho phép chuyển đổi trực tiếp giữa 3 chế độ ngay trên thanh công cụ trên cùng mà không cần gõ lệnh Terminal:

- **Mô phỏng MuJoCo:** chọn trực tiếp bộ điều khiển `Servo vị trí` hoặc `HAC DE C++17`, xem đơn hoặc **Xem ghép 2×2** (`Toàn cảnh 3D`, `Cổ tay D405`, `Trên cao D435i`, `Depth`), điều khiển thanh trượt & nhích từng độ (`±1°`), chạy đủ 5 backend demo và đồng bộ 2 chiều với `MoveIt 2 + RViz`.
- **Giả lập Phần cứng (Loopback CAN):** chạy qua đúng lớp codec RobStride CAN 2.0 + `Pinocchio` + `HAC DE C++17` trên plant ảo để thử mọi chức năng debug và khóa an toàn trước khi cắm cáp.
- **Robot Thật (CANable + RealSense):** luôn khởi động an toàn ở chế độ **`Chỉ đọc (Passive Only)`** (khóa TX, hiển thị mômen Shadow, bảng sức khỏe 7 khớp/nhiệt độ/cờ lỗi, 3D Digital Twin và luồng ảnh thật D405/D435i). Có nút **`DỪNG GIẢM CHẤN`** (`damped_hold`), công cụ 1 chạm cho `Quét CAN/USB`, `Thu log thụ động`, `Kiểm tra dấu`, `Shadow Replay`, `Benchmark RT`, `Quét D405/D435i`, `Chụp RGB-D` và `Hiệu chuẩn Tay–Mắt`.

Trong thẻ **Kịch bản Thực tế**, chọn T1–T8 và bộ điều khiển để chạy thử trong MuJoCo. [Video và kết quả mô phỏng](../../artifacts/real_tasks/)

Ảnh camera và đồ thị co giãn theo cửa sổ. Dùng **Ghi CSV** để chọn tệp và ghi phiên MuJoCo đang xem ở 50 Hz theo thời gian mô phỏng. **Dừng và lưu CSV**, đặt lại hoặc đóng cửa sổ sẽ hoàn tất bản ghi. CSV có thời gian, góc đo và góc tham chiếu (rad), vận tốc (rad/s), mômen actuator (N·m), hành trình và lực dẫn động kẹp. Thẻ **Đồ thị** xem một khớp hoặc cả sáu khớp, với 15 giây mô phỏng gần nhất. Khi demo kết thúc, thẻ này hiển thị toàn bộ vết demo, kèm nút **CSV demo** để xuất ở nhịp mẫu gốc.

Trong thẻ **Demo & ROS 2**, nút **Mở MoveIt + RViz** chuyển phiên MuJoCo đang xem vào Docker với ROS 2 Jazzy và giữ góc khớp, trạng thái vật cùng đồng hồ mô phỏng. RViz, camera, đồ thị và CSV nhận dữ liệu từ chung một phiên. Trong RViz, chọn nhóm `arm`, đặt mục tiêu và dùng **Plan & Execute**. Khi MoveIt đang thực thi, app khóa nút điều khiển trực tiếp. Khi rảnh, nút **Áp dụng điểm đặt** điều khiển chính tay và kẹp đang thấy trong RViz. Nút **Dừng** thoát ROS 2 và app giữ trạng thái cuối để có thể tiếp tục cục bộ. Lần chuẩn bị đầu cần Docker và Internet để tải ảnh nền, gói ROS và cấu hình B601-RS của Seeed.

RViz hiển thị bàn, vật và các vùng đích qua marker MuJoCo. MoveIt dùng scene lập kế hoạch của Seeed, nên marker bàn và vật hiện chỉ có tác dụng hiển thị. [Ghi chép và kiểm chứng](../EXPERIMENTS.md).

RViz mở sẵn ảnh màu **D405 cổ tay** và **Camera trên cao**. Trong bảng **Displays**, có thể bật **Depth D405** hoặc **Depth trên cao**. Hai camera xuất RGB `rgb8`, depth `32FC1` theo mét và `CameraInfo` tương ứng, với độ phân giải 320 × 240 và mục tiêu 10 Hz. Tên gốc ROS lần lượt là `/rebotarm/wrist_camera` và `/rebotarm/overhead_camera`. Ảnh là dữ liệu render từ cùng trạng thái MuJoCo dùng để điều khiển, với thông số hình học camera mô phỏng.

```sh
rtk .venv/bin/python -m b601.desktop
```

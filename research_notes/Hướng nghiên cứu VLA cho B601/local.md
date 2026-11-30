# Kiểm kê B601 và điểm bắt đầu

## Máy nào và cấu hình tay máy nào?

### Takeaway

Máy đang khảo sát báo NVIDIA RTX A4000 Laptop GPU, 8192 MiB. Báo cáo cũ mô tả một cấu hình khác. Cần xác nhận phiên bản robot vật lý bằng tem/BOM trước khi quyết định giao diện phần cứng.

### Cited Findings

- Lệnh chỉ đọc `rtk nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader` trả `NVIDIA RTX A4000 Laptop GPU, 8192 MiB, 580.178.04` ngày 30/11/2026. `rtk lsusb` liệt kê webcam tích hợp, Wi-Fi, Bluetooth, Broadcom và hub. Ở lần kiểm này chưa thấy RealSense, VIVE hay CANable. Báo cáo trước ghi RTX 4080 16 GB, cần xác minh xem có quyền dùng một máy thứ hai. [Tóm tắt cấu hình cũ](../../VLA/research_output/00_executive_summary.md)
- Bản PDF ghi rõ B601-DM SKU 100065783 và công bố 1,5 kg, độ lặp lại ±0,2 mm của sản phẩm DM tại trang 1–2. Workspace phát triển B601-RS, ba RS06, ba RS00 và RS00 kẹp ID 7, cấu hình thụ động. Từng trục đang có `verified=false`. [Datasheet DM](../../VLA/robot_B601.pdf) · [Cấu hình RS](../../configs/b601_rs_bringup.json)
- HAL B601 dùng D405 cổ tay và D435i nhìn từ trên, serial trống, nội tham mặc định, ngoại tham chưa kiểm chứng. CAD tay trình diễn rời dùng D435, gá VIVE Tracker và kẹp RS00. Bản cò analog AS5048A/ESP32 ghi `trigger_fraction` và góc đặt `motor_target_rad`. Có phương án hai nút khác ở CAD. Tất cả cần xác thực trên bàn. [HAL](../../configs/b601_rs_cameras.json) · [Tay thu](../../models/upstream/hardware/B601_Data_Gripper_AS5048A) · [Phương án hai nút](../../docs/PROGRESS.md)

### Inferences

- Nên thử ACT nhỏ và một checkpoint VLA nhỏ theo thứ tự forward → một batch cập nhật → đo VRAM đỉnh và latency p50/p95 → mới quyết định quy mô huấn luyện. Có thể dùng dịch vụ tính toán hoặc máy 16 GB nếu xác nhận được, hoặc đóng băng encoder, giảm batch, tích lũy gradient. Chưa đo khả năng vừa bộ nhớ khi fine-tune mô hình cụ thể.

### Gaps

- Chưa có serial, hiệu chuẩn, telemetry đồng bộ từ PH robot, lực chuẩn hay xác nhận hoạt động của phản hồi lực hai chiều. Chưa kiểm kê được thiết bị đang cất ở lab.

## Thành phần nào chạy được ngay?

### Takeaway

Trên máy này, ngày 30/11/2026 đã chạy `rtk .venv/bin/python -m b601.demo --backend position --trajectory cartesian` trong MuJoCo, exit 0, complete=true. Đây là kiểm tra đường điều khiển mô phỏng.

### Cited Findings

- Benchmark trên cho TCP RMSE 0,4214 mm, 531 tick tracking và 0 tick tiếp xúc. Điểm thực hành đầu tiên là chạy lệnh trên, sau đó mở `rtk .venv/bin/python -m b601.desktop`, chọn Mô phỏng MuJoCo → Servo vị trí → Kịch bản Thực tế → T1 và quan sát hai camera. [Mô phỏng](../../docs/guides/simulation.md) · [Studio](../../docs/guides/control-studio.md) · [Video T1–T8 có sẵn](../../artifacts/real_tasks/real_tasks_showcase.mp4)
- Có bộ sinh dữ liệu mô phỏng tầng thấp, nhận thức ảnh, IK, servo, T1 sorting, T4 peg-in-hole và heuristic phát hiện giữ/trượt dựa trên kẹp. Với T4 mặc định `clearance_mm=3.0` và điều kiện ngang `radial_err_mm <= clearance_mm + 4`, nên T4 chưa kiểm chứng chèn dưới mm. Thuật toán hiện hữu là đối chứng mạnh, cần kiểm tra lại tính thích hợp cho từng vật. [T1/T4](../../b601/real_scenarios.py) · [Detector và ánh xạ kẹp](../../b601/gripper_hw.py)
- CSV 50 Hz của GUI có trạng thái và tham chiếu nhưng pipeline VLA cần bổ sung ghi ảnh–instruction–action cùng timestamp, seed, nguồn và kết quả. Trong các file đã kiểm kê không thấy dataset RLDS/LeRobot ở dạng Parquet, TFRecord, HDF5 hay gói huấn luyện VLA B601. [Studio](../../docs/guides/control-studio.md) · [RGB-D trong simulator](../../b601/sim_cameras.py) · [Checkpoint kiểm kê](../../docs/PROGRESS.md)

### Inferences

- Khởi đầu với T1 script làm chuyên gia. Mỗi episode đổi vị trí, chỉ dẫn chọn vật hoặc khay, không cấp pose vật ground truth cho policy. Ghi ảnh trước lệnh, q/dq, độ mở thật, lệnh chuyển động TCP tương đối 6D có frame/đơn vị rõ và lệnh độ mở toàn khe. Servo nhận mục tiêu qua IK. Mở lại cùng episode để kiểm tra ảnh, hướng trục, timestamp cùng chiều tác động; thử đảo câu lệnh trong cùng scene.
- Khi chuyển tay trình diễn sang robot, phải hiệu chuẩn tracker→TCP, camera→TCP, thế giới tracker→đế robot, xử lý reset/mất tracking, khác biệt góc nhìn và giới hạn robot. Ghi riêng lệnh cò, lệnh kẹp, vị trí/độ mở thực, vận tốc và torque phản hồi. `motor_to_opening_m` trả hành trình mỗi ngón, `tau / pitch_radius` là ước lượng truyền động. Dùng video ngoài hoặc dụng cụ tham chiếu độc lập để gán nhãn trượt/lực theo câu hỏi. Dữ liệu mô phỏng và tay rời cần metadata riêng.

### Gaps

- Servo và video dùng để khởi động nghiên cứu. Chưa thấy checkpoint VLA cho B601, thử nghiệm học hoặc đánh giá ngôn ngữ/gắp vật thật trong các nguồn này.

## Nên đọc gì trong VLA?

### Takeaway

Đọc slide 19 để hiểu imitation learning, paper Open X để hiểu đa robot, rồi quay lại calibration trước khi thu dữ liệu.

### Cited Findings

- Lecture 19 trang 1–8 của Gyeongsik Moon dẫn từ RL sang ví dụ huấn luyện có giám sát với demonstration, trang 8 dẫn Mobile ALOHA. [Lecture 19](<../../VLA/Shared/19. Vision-Language-Action (VLA) Models.pdf>) · [Camera calibration](<../../VLA/Shared/4. Camera Calibration.pdf>) · [Robot kinematics](<../../VLA/Shared/17. Robot Kinematics.pdf>)
- Các paper khác ở thư mục gốc lần lượt về lập kế hoạch an toàn theo ràng buộc, tương tác giọng nói/tư thế NVP-HRI, và mức độ con người đọc được ý định di chuyển của tay máy. Có thể dùng làm kiến thức bổ trợ. [Planning](../../VLA/1-s2.0-S0736584523001862-main.pdf) · [NVP-HRI](../../VLA/1-s2.0-S0957417424032275-main.pdf) · [Legibility](../../VLA/3714475.pdf) · [Open X-Embodiment](<../../VLA/Open X-Embodiment.pdf>)

### Inferences

- Đọc blueprint GeoComp như giả thuyết: yêu cầu bằng chứng riêng cho cảm biến và lực thực, dung sai cơ khí, độ khả thi tính toán và tính mới so với công trình gần nhất.

### Gaps

- Các nội dung trong slide hoặc đề xuất cũ không thay thế kiểm chứng trực tiếp trên phiên bản robot mục tiêu.

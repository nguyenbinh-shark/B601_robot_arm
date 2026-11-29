# HAL và chuẩn bị thử nghiệm B601-RS

Kiểm tra CAN được chuyển sang giai đoạn phần cứng sau theo yêu cầu ngày 2026-11-27. Các kết quả CAN ngoại tuyến dưới đây được lưu làm tài liệu tham chiếu.

`b601/runtime.py` nhận truy cập động lực học qua `NominalDynamics`. `b601/sim.py` cấp hiện thực MuJoCo. Các mẫu trạng thái, luật HAC, bộ giới hạn và logic kiểm tra watchdog chạy độc lập với SocketCAN. `Feedback` mang timestamp, trạng thái và sai số. Mẫu trạng thái mất/cũ/không hữu hạn bị từ chối trước khi tạo lệnh mới. Lệnh cũ hơn 80 ms kích hoạt giữ vị trí đo gần nhất trong mô phỏng, với giới hạn momen vẫn bật. Phản hồi trạng thái quá 12 ms, phát lại hoặc đến từ tương lai bị từ chối. Sau mất lệnh, điểm nối lại phải trong 25 mrad quanh điểm giữ và có tốc độ đặt không quá 0,25 rad/s. Khởi tạo từ tải trọng lực danh nghĩa hiện tại. Các hành vi và ngưỡng này là thiết kế kiểm thử mô phỏng.

## Đối chiếu tài liệu và phép thử ngoại tuyến

Seeed mô tả CAN 1 Mbps, ID 1–3 RS06, ID 4–6 RS00 và ID 7 cho kẹp. RobStride có cả tài liệu CAN 2.0 và CAN FD. Phép tính dưới đây dùng CAN 2.0 extended 29-bit, DLC 8, lệnh Type 1 và phản hồi Type 2 theo các bản CAN 2.0 của tài liệu 260713. [Seeed Motor SDK](https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/), [RS00 CAN 2.0](https://github.com/RobStride/Product_Information/blob/9dcbce6df00bfe5a887fd6839ec1f64b2a230778/Product%20Literature/CAN2.0/RS00/RS00User%20Manual260713.pdf), [RS06 CAN 2.0](https://github.com/RobStride/Product_Information/blob/9dcbce6df00bfe5a887fd6839ec1f64b2a230778/Product%20Literature/CAN2.0/RS06/RS06User%20Manual260713.pdf).

| Mã hóa 16 bit | RS06 | RS00 |
|---|---:|---:|
| Miền góc (rad) | ±4π | ±4π |
| Bước góc (rad) | .0003835 | .0003835 |
| Miền tốc độ (rad/s) | ±50 | ±33 |
| Bước tốc độ (rad/s) | .001526 | .001007 |
| Miền momen (N·m) | ±36 | ±14 |
| Bước momen (N·m) | .001099 | .0004273 |

Các bước trên thuộc mã hóa bản tin, khác với phân giải cảm biến và độ chính xác thực tế. Kiểm tra làm tròn gần nhất trên vết HAC của cả chín ca cho sai số tối đa trong nửa bước mã. Phép thử ngoại tuyến áp dụng mã hóa theo đại lượng vật lý hiện có trong mô phỏng, chưa mô hình dây hoặc dấu/zero của đơn vị phần cứng. [Bằng chứng lượng tử hóa và SHA-256 tài liệu](../artifacts/can_offline.json).

Với một lệnh và một phản hồi trên mỗi motor trong một chu kỳ 4 ms, 6 motor tạo 3.000 khung/s, ước tính 39,3–48,0% thời gian bus tại 1 Mbps. Tính từ 131 bit chưa chèn và cận 160 bit có chèn trên mỗi khung, gồm intermission. Nếu gửi và nhận cả motor kẹp cùng nhịp, ước tính 45,85–56%. Ước tính chưa tính gói định kỳ, đồng bộ, nhiễu bus, truyền lại, tranh chấp, thời gian driver/USB hay độ lệch thời gian giữa các trục.

## Việc cần xác minh trên hệ thống thực tế

- Xác nhận chính xác biến thể CAN, firmware, hiệu chuẩn, ID và quy ước dấu từng trục trên thiết bị. Dùng bản ghi thụ động để đối chiếu chủng loại khung, chu kỳ, tỷ lệ lệnh/phản hồi, tải bus cùng lỗi/truyền lại, và độ trễ theo trục tại tần số dự định. So sánh với ngân sách ngoại tuyến và cập nhật ngưỡng timeout.
- Trước thử có cấp lực cần có gá giữ/tải an toàn, phương án dừng và giữ tay khi mất nguồn, vùng thử tách biệt và người vận hành được ủy quyền. Xác nhận trước watchdog firmware, watchdog host, loại lỗi khi mất phản hồi, ngưỡng nhiệt/dòng và trạng thái khởi động. Không lấy việc ngắt momen làm mặc định an toàn cho tay máy.
- Trình tự sau khi có cơ sở và quyền thử gồm replay ngoại tuyến log đồng bộ, thử trên một trục với gá mặt bàn, kiểm tra giữ tĩnh không tải và quỹ đạo ngắn năng lượng thấp. Chỉ tăng tốc hoặc thêm tải khi thông số thực đo và giới hạn an toàn cho phép.

Lần kiểm tra trong phiên này không thấy giao diện SocketCAN kiểu CAN trên máy và workspace chưa có bản ghi CAN. Tải CAN thực tế, ứng xử watchdog firmware, dấu/zero và đường bao momen–tốc độ trên tay máy còn chờ dữ liệu. Phần mềm dự án hiện chỉ chạy MuJoCo và các phép thử ngoại tuyến. [Đầu ra kiểm tra SocketCAN](../artifacts/socketcan_interfaces.txt).

## Hạ tầng Giai đoạn A cho B601-RS + CANable (đã triển khai ngoại tuyến)

Đã tách phần điều khiển thời gian thực khỏi MuJoCo và khóa mặc định ở chế độ chỉ đọc:

- **Lõi C++17 thời gian thực ([hac_rt.cpp](../native/hac_rt.cpp), [native_rt.py](../b601/native_rt.py)):** giữ nguyên `native/hac.cpp` cho các chuỗi băm mô phỏng đã khóa, tách `b601_hac_de_infer` (6 mặt luật 7×7 riêng từng khớp), `b601_observer_*` (`PayloadObserver` vòng 32 mẫu không cấp phát động) và `b601_clamp_torque` sang `artifacts/libb601_hac_rt.so`.
- **Động lực học Pinocchio độc lập ([pinocchio_dynamics.py](../b601/pinocchio_dynamics.py)):** giảm bậc URDF về 6 DOF (`nq = nv = 6`) và gắn khối tải đơn vị 1 kg tại `gripper_end` (`-0,06 m`) khớp với `MuJoCoDynamics`. Mặc định ma sát nhớt phần cứng bằng `0` (`damping=None`) cho tới khi nhận dạng trên robot thật; chỉ dùng `SIM_DAMPING` khi đối chiếu mô phỏng.
- **Cấu hình & phân tầng an toàn ([hw_config.py](../b601/hw_config.py), [b601_rs_bringup.json](../configs/b601_rs_bringup.json)):** mặc định `profile = "passive_only"`, mọi khớp `verified = false`, chính sách lỗi mềm `fault_policy = "damped_hold"` (không cắt mômen về 0 một cách mù quáng), giới hạn nhiệt 65 °C và dải áp 42–54 V. Các profile cấp lực chỉ mở theo từng nấc (`bench_single_axis` → `gravity_hold` → `low_energy_hac`).
- **Codec RobStride CAN 2.0 & SocketCAN chỉ đọc ([robstride_can.py](../b601/robstride_can.py), [can_transport.py](../b601/can_transport.py)):** hỗ trợ khung 29-bit Type 1/2/3/4/0/17 theo manual RS00/RS06 rev `9dcbce6d` (khớp thang 16-bit trong `can_audit.py`), giải mã đủ 6 bit lỗi và nhiệt độ, đọc timestamp kernel (`SO_TIMESTAMPNS`) và lỗi bus (`CAN_RAW_ERR_FILTER`). `SocketCanBus(..., read_only=True)` và `urdf_to_motor_command(...)` chặn cứng mọi lệnh phát nếu `profile == "passive_only"` hoặc khớp chưa `verified = true`.
- **Hiệu năng đo ngoại tuyến ([rt_benchmark.json](../artifacts/hardware/rt_benchmark.json)):** `ArmLoop(PinocchioDynamics, NativeRefinedHac)` chạy 2.000 chu kỳ 4 ms trên máy chủ đạt `p50 = 128,9 µs`, `p95 = 170,9 µs`, `p99 = 202,7 µs`, `max = 338,4 µs` (dưới ngưỡng 4.000 µs).

## Hướng dẫn Giai đoạn B (CANable chỉ đọc — chưa cấp lực)

1. **Bật giao diện SocketCAN cho CANable ở 1 Mbps:**
   - Firmware `candleLight` (`gs_usb`):
     ```sh
     sudo ip link set can0 down || true
     sudo ip link set can0 up type can bitrate 1000000
     rtk .venv/bin/python -m b601.hw_probe check-iface
     ```
   - Firmware `slcan` (qua cổng `/dev/ttyACM*`):
     ```sh
     sudo slcand -o -c -s8 /dev/ttyACM0 can0
     sudo ip link set can0 up
     rtk .venv/bin/python -m b601.hw_probe check-iface
     ```
2. **Thu log CAN thụ động (`read_only=True`, không gửi khung TX):**
   ```sh
   rtk .venv/bin/python -m b601.hw_probe passive-capture --iface can0 --duration 15 --out artifacts/hardware/passive_capture.jsonl
   ```
   Kiểm tra đủ ID 1–6 (và ID 7 nếu nối kẹp), không có error frame, không có bit lỗi motor, tải bus thực tế và khoảng trễ giữa các khung cùng khớp.
3. **Kiểm tra chiều dấu & gốc (`sign-check`):**
   Trong lúc chưa cấp lực, xoay tay từng khớp theo chiều dương URDF (xem [MODEL.md](simulation/MODEL.md)), ghi capture và đối chiếu:
   ```sh
   rtk .venv/bin/python -m b601.hw_probe sign-check --capture artifacts/hardware/passive_capture.jsonl
   ```
4. **Chạy Shadow Replay (tính mômen không phát lệnh ra bus):**
   ```sh
   rtk .venv/bin/python -m b601.hw_probe shadow-replay --capture artifacts/hardware/passive_capture.jsonl --out artifacts/hardware/shadow_replay.json
   ```

## Cổng chuyển sang Giai đoạn C (Bắt buộc trước khi cấp lực)

Chỉ chuyển khỏi `passive_only` khi đạt đủ toàn bộ điều kiện sau:
- [ ] Đã kẹp chặt đế robot xuống bàn (G-clamp hoặc bu-lông) và có giá đỡ/đệm chống rơi tay máy.
- [ ] Đã đấu nối nút dừng khẩn cấp E-stop ngắt nguồn 48 V trong tầm tay người vận hành được ủy quyền.
- [ ] Bản ghi thụ động Giai đoạn B xác nhận đủ ID, chế độ CAN 2.0 1 Mbps, tải bus an toàn và không có lỗi phần cứng.
- [ ] Đã xác nhận `sign` (+1/−1) và `zero_offset_rad` của cả 6 khớp và đối chiếu chiều mômen bù trọng lực trong `shadow-replay`.
- [ ] Mở từng nấc theo thứ tự: `bench_single_axis` (từng trục một, trần 1,5–3 N·m) → `gravity_hold` (giữ tĩnh + thử dừng giảm chấn `damped_hold`) → `low_energy_hac` (quỹ đạo ngắn ≤ 50% định mức).

## Lớp camera thật D405 (cổ tay) + D435i (toàn cảnh)

Đã triển khai HAL camera dùng trực tiếp `librealsense2` 2.56.5 của hệ thống (không xung đột NumPy trong `.venv`):

- **Cầu C++17 & wrapper ([realsense_bridge.cpp](../native/realsense_bridge.cpp), [hw_camera.py](../b601/hw_camera.py)):** biên dịch sang `artifacts/libb601_realsense.so`, hỗ trợ liệt kê thiết bị theo serial/USB 3.x, căn chỉnh depth về khung màu (`rs2::align`), đọc `depth_scale` gốc từng máy, đóng dấu `CLOCK_MONOTONIC` chung đồng hồ với CAN, lọc dải depth theo camera (`0,07–0,50 m` cho D405; `0,25–3,00 m` cho D435i) và chiếu ngược point cloud 3D (`depth_to_pointcloud`).
- **Cấu hình & hiệu chuẩn tay–mắt ([camera_config.py](../b601/camera_config.py), [b601_rs_cameras.json](../configs/b601_rs_cameras.json), [hand_eye.py](../b601/hand_eye.py)):** lưu riêng intrinsics và extrinsics cho `wrist_camera` (`eye_in_hand` gắn tại `gripper_end`) và `overhead_camera` (`eye_to_hand` gắn theo `base_link`), mặc định `verified = false`. Bộ giải `Tsai–Lenz + LM` dùng FK Pinocchio 6 DOF.
- **Lệnh kiểm tra khi cắm hai camera ([hw_camera_probe.py](../b601/hw_camera_probe.py)):**
  ```sh
  rtk .venv/bin/python -m b601.hw_camera_probe discover
  # Điền serial D405/D435i vào configs/b601_rs_cameras.json rồi chạy:
  rtk .venv/bin/python -m b601.hw_camera_probe capture-rgbd --config configs/b601_rs_cameras.json --frames 15 --out artifacts/hardware/camera_smoke
  rtk .venv/bin/python -m b601.hw_camera_probe pointcloud-check --npz artifacts/hardware/camera_smoke.npz --config configs/b601_rs_cameras.json
  rtk .venv/bin/python -m b601.hw_camera_probe calibrate-hand-eye --samples <samples.json> --role wrist_camera --write
  ```
- **Phần còn chờ khi cắm phần cứng:** truyền thiết bị USB và `ros-jazzy-realsense2-camera` vào [Dockerfile](../ros2/Dockerfile) nếu cần stream trực tiếp hai camera thật vào RViz/MoveIt, cùng log ảnh và mẫu hiệu chuẩn tay–mắt trên tay máy thật.

## Cập nhật kiểm toán an toàn HIL & Biên vận hành Sim-to-Real (M10–M16)

Các cơ chế an toàn sau đã được vá và xác minh qua `VirtualCanPlant` HIL ([virtual_can_plant.py](../b601/virtual_can_plant.py), [post_fix_vulnerabilities.json](../artifacts/real_tasks/post_fix_vulnerabilities.json)), nhưng **chỉ chứng minh phần mềm trong mô phỏng/HIL** và không thay thế bước kiểm tra trên phần cứng thật:

- **Watchdog CAN từng khớp (`12 ms`):** `HardwareSession` kiểm tra tuổi khung RX thật của từng ID 1–6; mất gói trên bất kỳ khớp nào > 12 ms sẽ hạ cờ `online`, ghi `can_timeout` và khóa `damped_hold` (phát hiện `12,5–16,0 ms` trong HIL).
- **Vòng đời `ENABLE` / `STOP` & giữ trọng lực khi `damped_hold`:** Mở khóa profile gửi Type 3 `ENABLE` tới đủ ID 1–6 (và ID 7 nếu `gripper.verified=true`); quay về `passive_only` gửi Type 4 `STOP`. Nhánh `damped_hold` dùng riêng `damped_hold_torque_limit_nm` (= định mức `11/5 N·m`) có giới hạn slew, tránh sụt tay khi kích hoạt từ `low_energy_hac`.
- **Xác minh kẹp ID 7 trước khi gắp thật:** Đo thước kẹp hành trình tối đa mỗi ngón thật (cấu hình mặc định khóa an toàn `max_opening_per_finger_m = 0,025 m`, `verified = false` trong [b601_rs_bringup.json](../configs/b601_rs_bringup.json)), kiểm tra `sign`/`zero_offset_rad` của ID 7 bằng tay trước khi đặt `gripper.verified = true`.
- **Cổng `contact_freeze` cho `PayloadObserver`:** Bật `set_contact_freeze(True)` trong mọi pha tiếp xúc môi trường (lắp chốt, chạm bàn) để tránh ngoại lực gây vọt khối lượng ước lượng sai.

| Tham số nhiễu | Biên đã thử trong MuJoCo T8 | Kết quả quan sát (mô phỏng) | Khuyến nghị ra robot thật |
|---|---|---|---|
| Ma sát Coulomb khớp | `0,00–0,45 N·m` | T1 `20/20`, T3 `1 kg` đạt ở mọi mức đơn trục; T5 lau bàn giảm độ phủ còn `83,5%` ở `0,15 N·m` | Nhận dạng ma sát thực từng khớp từ log Giai đoạn B trước khi dùng cho tác vụ giữ lực |
| Sai số ngoại tham số camera | Tới `±4 mm / ±1,0°` | T1 đạt (sai số đặt tăng từ `3,26` lên `10,90 mm`) | Giữ RMSE hiệu chuẩn tay–mắt `< 2 mm / 0,5°` và luôn tinh chỉnh cận cảnh bằng D405 |
| Ma sát vật `μ` | `0,35–0,85` | T1 (`50 g`) đạt từ `μ ≥ 0,35`; tải `1,5 kg` trượt rơi nếu trần lực kẹp chỉ `8 N` | Xác minh lực kẹp thật của motor ID 7 và không kẹp vật lệch tâm COM `> 20 mm` trên má song song hẹp |
| Tải tối đa khả thi | `0,5 / 1,0 / 1,5 / 2,5 kg` | `0,5–1,5 kg` đạt gần gốc (`0,30–0,36 m`); `2,5 kg` chạm trần `20 N·m` & trượt rơi | Không vượt `1,5 kg` ở vùng làm việc ngoài `0,35 m` và theo dõi `rated_exceed_seconds` |

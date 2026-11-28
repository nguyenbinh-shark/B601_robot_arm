# HAC cho reBot Arm B601-RS trong MuJoCo

Bộ mô phỏng sáu khớp dùng mô hình Seeed đã khóa revision, với servo vị trí và HAC momen chạy qua chung giao diện quỹ đạo. [Mô hình](docs/MODEL.md), [bảng luật và tuning](docs/HAC.md), [kết quả benchmark](docs/BENCHMARK.md), [HAL](docs/HARDWARE.md), [checkpoint](docs/PROGRESS.md).

## Kết quả chính

| Nội dung | Tệp xem ngay |
| --- | --- |
| HAC Differential Evolution | [Sáu bảng luật và tham số đã khóa](artifacts/hac_optimize/locked.json) · [Đồ thị so sánh](artifacts/hac_optimize/comparison.png) |
| Báo cáo HAC và quỹ đạo dài | [PDF](artifacts/hac_extended/HAC_B601_RS_extended.pdf) · [Nguồn LaTeX](artifacts/hac_extended/HAC_B601_RS_extended_LaTeX.zip) · [Video](artifacts/hac_extended/video/HAC_B601_RS_extended.mp4) |
| Tải và tầm với trong MuJoCo | [Bản đồ 0,75–5 kg](artifacts/torque_workspace/workspace.png) · [Đồ thị số 8](artifacts/torque_workspace/figure_eight.png) · [Video số 8](artifacts/torque_workspace/so_8_trong_ngan_sach_momen.mp4) |
| Gắp–đặt với MoveIt | [Video servo góc và HAC](artifacts/torque_workspace/gap_dat_servo_va_hac.mp4) · [Đồ thị](artifacts/torque_workspace/pick_place.png) |

Bằng chứng từ các lượt thử trước nằm trong [kho lưu trữ](archive/README.md). Các kết quả trên được đo trong MuJoCo.

## Bảng điều khiển desktop (B601-RS Control Studio)

Trên máy này, mở **B601-RS Control Studio** trong menu ứng dụng (hoặc chạy `rtk .venv/bin/python -m b601.desktop`). App cho phép chuyển đổi trực tiếp giữa 3 chế độ ngay trên thanh công cụ trên cùng mà không cần gõ lệnh Terminal:

- **Mô phỏng MuJoCo:** chọn trực tiếp bộ điều khiển `Servo vị trí` hoặc `HAC DE C++17`, xem đơn hoặc **Xem ghép 2×2** (`Toàn cảnh 3D`, `Cổ tay D405`, `Trên cao D435i`, `Depth`), điều khiển thanh trượt & nhích từng độ (`±1°`), chạy đủ 5 backend demo và đồng bộ 2 chiều với `MoveIt 2 + RViz`.
- **Giả lập Phần cứng (Loopback CAN):** chạy qua đúng lớp codec RobStride CAN 2.0 + `Pinocchio` + `HAC DE C++17` trên plant ảo để thử mọi chức năng debug và khóa an toàn trước khi cắm cáp.
- **Robot Thật (CANable + RealSense):** luôn khởi động an toàn ở chế độ **`Chỉ đọc (Passive Only)`** (khóa TX, hiển thị mômen Shadow, bảng sức khỏe 7 khớp/nhiệt độ/cờ lỗi, 3D Digital Twin và luồng ảnh thật D405/D435i). Có nút **`DỪNG GIẢM CHẤN`** (`damped_hold`), công cụ 1 chạm cho `Quét CAN/USB`, `Thu log thụ động`, `Kiểm tra dấu`, `Shadow Replay`, `Benchmark RT`, `Quét D405/D435i`, `Chụp RGB-D` và `Hiệu chuẩn Tay–Mắt`.

Ảnh camera và đồ thị co giãn theo cửa sổ. Dùng **Ghi CSV** để chọn tệp và ghi phiên MuJoCo đang xem ở 50 Hz theo thời gian mô phỏng. **Dừng và lưu CSV**, đặt lại hoặc đóng cửa sổ sẽ hoàn tất bản ghi. CSV có thời gian, góc đo và góc tham chiếu (rad), vận tốc (rad/s), mômen actuator (N·m), hành trình và lực dẫn động kẹp. Thẻ **Đồ thị** xem một khớp hoặc cả sáu khớp, với 15 giây mô phỏng gần nhất. Khi demo kết thúc, thẻ này hiển thị toàn bộ vết demo, kèm nút **CSV demo** để xuất ở nhịp mẫu gốc.

Trong thẻ **Demo & ROS 2**, nút **Mở MoveIt + RViz** chuyển phiên MuJoCo đang xem vào Docker với ROS 2 Jazzy và giữ góc khớp, trạng thái vật cùng đồng hồ mô phỏng. RViz, camera, đồ thị và CSV nhận dữ liệu từ chung một phiên. Trong RViz, chọn nhóm `arm`, đặt mục tiêu và dùng **Plan & Execute**. Khi MoveIt đang thực thi, app khóa nút điều khiển trực tiếp. Khi rảnh, nút **Áp dụng điểm đặt** điều khiển chính tay và kẹp đang thấy trong RViz. Nút **Dừng** thoát ROS 2 và app giữ trạng thái cuối để có thể tiếp tục cục bộ. Lần chuẩn bị đầu cần Docker và Internet để tải ảnh nền, gói ROS và cấu hình B601-RS của Seeed.

RViz hiển thị bàn, vật và các vùng đích qua marker MuJoCo. MoveIt dùng scene lập kế hoạch của Seeed, nên marker bàn và vật hiện chỉ có tác dụng hiển thị. [Ghi chép và kiểm chứng](docs/EXPERIMENTS.md).

RViz mở sẵn ảnh màu **D405 cổ tay** và **Camera trên cao**. Trong bảng **Displays**, có thể bật **Depth D405** hoặc **Depth trên cao**. Hai camera xuất RGB `rgb8`, depth `32FC1` theo mét và `CameraInfo` tương ứng, với độ phân giải 320 × 240 và mục tiêu 10 Hz. Tên gốc ROS lần lượt là `/rebotarm/wrist_camera` và `/rebotarm/overhead_camera`. Ảnh là dữ liệu render từ cùng trạng thái MuJoCo dùng để điều khiển, với thông số hình học camera mô phỏng.

```sh
rtk .venv/bin/python -m b601.desktop
```

## Cài và chạy

Cần Python 3.12, pip, Git, C++17 và RTK theo `AGENTS.md`. Nếu Python hệ thống thiếu ensurepip, cách sau tạo venv bằng pip hệ thống mà không thay đổi gói toàn máy.

```sh
rtk python3 -m venv --without-pip .venv
rtk python3 -m pip --python .venv/bin/python install -r requirements.txt
rtk bash models/fetch.sh
rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/hac.cpp -o artifacts/libb601_hac.so
rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py
```

Chạy cùng đường TCP với hai backend.

```sh
rtk .venv/bin/python -m b601.demo --backend position --trajectory cartesian
rtk .venv/bin/python -m b601.demo --backend hac --trajectory cartesian --out artifacts/demo_trace.npz
```

Dùng `--trajectory joint` để chạy chuyển đoạn ở không gian khớp. API tầng trên tạo `Reference(timestamp, q_d, dq_d, ddq_d)` trong `b601/interface.py` và gọi `arm_loop(...).update(...)` từ `b601/sim.py` mỗi 4 ms. Góc dùng rad và momen dùng N·m. Timestamp dùng giây trên cùng đồng hồ đơn điệu. Quỹ đạo mẫu nằm trong `b601/trajectory.py`. Workspace `VLA/` chứa tài liệu nghiên cứu.

Chạy HAC thích nghi với tải trong mô hình, chọn `joint`, `cartesian` hoặc `step`. Bộ điều khiển khởi tạo ước lượng tại 0 kg và nhận momen actuator sau mỗi khoảng đo. [Thiết kế, sàng lọc và tái lập](docs/ADAPTIVE_HAC.md).

```sh
rtk .venv/bin/python -m b601.demo --backend adaptive --trajectory cartesian --payload 5
```

Bản HAC sáu bảng tuning riêng độ dốc từng khớp có thể chạy bằng `hac-refined`. Các tham số gia tử và bảng luật được nạp từ cấu hình đã khóa.

```sh
rtk .venv/bin/python -m b601.demo --backend hac-refined --trajectory cartesian --payload 5
```

Bản HAC chọn qua tìm kiếm tọa độ và Differential Evolution dùng `hac-optimized`.

```sh
rtk .venv/bin/python -m b601.demo --backend hac-optimized --trajectory cartesian --payload 5
```

## Tái lập bằng chứng

```sh
rtk .venv/bin/python -m b601.audit
rtk .venv/bin/python -m b601.tune
rtk .venv/bin/python -m b601.benchmark
```

Chạy theo thứ tự vì benchmark kiểm tra mã băm của cấu hình đã tuning. Các lệnh cập nhật kết quả trong `artifacts/`. Để đọc một mảng từ tệp NPZ, dùng khóa `backend/ca/tín_hiệu`, ví dụ `hac_combined/payload_0p8kg/applied_torque`.

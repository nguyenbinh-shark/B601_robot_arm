# Cài đặt và chạy mô phỏng

Chạy các lệnh từ thư mục gốc của repo trên Linux. Giao diện desktop dùng Tkinter.

Cần Python 3.12, pip, Git, C++17 và RTK theo `AGENTS.md`. Nếu Python hệ thống thiếu ensurepip, cách sau tạo venv bằng pip hệ thống mà không thay đổi gói toàn máy.

```sh
rtk python3 -m venv --without-pip .venv
rtk python3 -m pip --python .venv/bin/python install -r requirements.txt
rtk bash models/fetch.sh
rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/hac.cpp -o artifacts/libb601_hac.so
rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/hac_rt.cpp -o artifacts/libb601_hac_rt.so
rtk .venv/bin/python -m pytest -q tests/test_upper_layer.py tests/test_hac_optimize.py
```

Chạy cùng đường TCP với hai backend.

```sh
rtk .venv/bin/python -m b601.demo --backend position --trajectory cartesian
rtk .venv/bin/python -m b601.demo --backend hac --trajectory cartesian --out artifacts/demo_trace.npz
```

Dùng `--trajectory joint` để chạy chuyển đoạn ở không gian khớp. API tầng trên tạo `Reference(timestamp, q_d, dq_d, ddq_d)` trong `b601/interface.py` và gọi `arm_loop(...).update(...)` từ `b601/sim.py` mỗi 4 ms. Góc dùng rad và momen dùng N·m. Timestamp dùng giây trên cùng đồng hồ đơn điệu. Quỹ đạo mẫu nằm trong `b601/trajectory.py`. Workspace `VLA/` chứa tài liệu nghiên cứu.

Chạy HAC thích nghi với tải trong mô hình, chọn `joint`, `cartesian` hoặc `step`. Bộ điều khiển khởi tạo ước lượng tại 0 kg và nhận momen actuator sau mỗi khoảng đo. [Thiết kế, sàng lọc và tái lập](../simulation/ADAPTIVE_HAC.md).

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

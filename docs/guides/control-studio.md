# B601-RS Control Studio

Từ thư mục gốc, chạy `rtk .venv/bin/python -m b601.desktop`. Trên máy đã cài launcher, mở **B601-RS Control Studio** trong menu ứng dụng. App cho phép chuyển đổi trực tiếp giữa 3 chế độ ngay trên thanh công cụ trên cùng mà không cần gõ lệnh Terminal:

- **Mô phỏng MuJoCo:** chọn trực tiếp bộ điều khiển `Servo vị trí` hoặc `HAC DE C++17`, xem đơn hoặc **Xem ghép 2×2** (`Toàn cảnh 3D`, `Cổ tay D405`, `Trên cao D435i`, `Depth`), điều khiển thanh trượt & nhích từng độ (`±1°`), chạy đủ 5 backend demo và đồng bộ 2 chiều với `MoveIt 2 + RViz`.
- **Giả lập Phần cứng (Loopback CAN):** chạy qua đúng lớp codec RobStride CAN 2.0 + `Pinocchio` + `HAC DE C++17` trên plant ảo để thử mọi chức năng debug và khóa an toàn trước khi cắm cáp.
- **Robot thật (SocketCAN):** khi chuyển sang `Robot thật (SocketCAN)` hoặc mở qua lối tắt Desktop, app tự đọc encoder qua `can0` ở trạng thái **`DISABLED`** (an toàn, chưa cấp lực). Khớp hoặc kẹp chỉ chuyển động sau khi người vận hành bấm **`Enable`** tường minh (từng khớp, Kẹp J7 hoặc `Enable tất cả (J1–J6)`). Có chế độ `--monitor-real` để khóa đọc hoàn toàn.

Để xem mô hình MuJoCo theo encoder của robot thật ở chế độ chỉ đọc cứng trên `can0`, chạy tại thư mục gốc:

```sh
rtk .venv/bin/python -m b601.desktop --monitor-real
```

Chế độ này chỉ truy vấn góc encoder và khóa mọi nút Enable động cơ. Thanh trạng thái hiển thị số encoder đang trả lời. Thẻ **Khớp đo (Chỉ đọc)** hiển thị góc J1–J6 và hành trình ước tính mỗi ngón từ encoder J7. Bản sao 3D dùng dấu và zero trong cấu hình, nên cần hiệu chuẩn để khớp chính xác với tư thế thật. Chọn **Mô phỏng MuJoCo** trên thanh công cụ để trở lại điều khiển mô phỏng.

### Điều khiển Robot thật (Enable / Disable tường minh)

```sh
rtk .venv/bin/python -m b601.desktop
```

Hoặc mở thẳng chế độ robot thật bằng `--real-jog` (lối tắt Desktop **B601-RS Control Studio**). Tất cả điều khiển khớp thật được gộp trong một thẻ duy nhất **Động cơ & Khớp**:

- **Trạng thái động cơ tường minh (`DISABLED` / `ENABLED`):** mỗi khớp `J1–J6` và **`Kẹp J7`** đều có nút `Enable` / `Disable` riêng, kèm hàng nút **`Enable tất cả (J1–J6)`**, **`Disable tất cả (STOP)`**, **`Dừng (Esc)`** và **`Xóa khóa / Kết nối lại`**.
- **An toàn trước khi di chuyển:** thanh trượt và nút `−`/`+` bị khóa khi động cơ đang `DISABLED` (lỡ chạm thanh trượt không bao giờ tự cấp lực). Bấm **`Enable`** sẽ hỏi xác nhận an toàn 1 lần (đế kẹp chặt, có giá đỡ, E-stop 48 V trong tầm tay) và giữ nguyên động cơ tại góc đo hiện tại.
- **Bộ điều khiển duy nhất:** chọn **`Servo vị trí (CSP)`** hoặc **`HAC DE (mô-men)`** trên thanh công cụ trên cùng (bị khóa khi có khớp `J1–J6` đang `ENABLED` — hãy `Disable` trước khi đổi). Với **HAC DE**, bộ điều khiển khởi tạo mô-men ban đầu bằng trọng lực tĩnh danh nghĩa và đọc góc đủ 6 khớp.
- **Giới hạn mô-men xoắn phần cứng (`Nominal 11 / 5 N·m` ↔ `Peak 36 / 14 N·m`):** trong khung `Trạng thái động cơ (CAN)`, chọn mức mô-men trước khi `Enable`:
  - **`Nominal (11 / 5 N·m)`** (mặc định): giới hạn định mức liên tục `11 N·m` cho `J1–J3` và `5 N·m` cho `J4–J7` (kẹp J7 đồng thời bị giới hạn bởi `max_torque_nm` trong cấu hình).
  - **`Peak tối đa (36 / 14 N·m)`**: giới hạn đỉnh `36 N·m` cho `J1–J3` và `14 N·m` cho `J4–J7`. Khi vượt ngưỡng định mức `11 / 5 N·m`, giao diện và bảng **Chẩn đoán CAN & Khớp** hiển thị cảnh báo **`VƯỢT NOMINAL`** (màu vàng; đỏ khi gần `Peak`).
- **Dừng & ngắt lực:**
  - **`Dừng chuyển động (Esc)`**: dừng bám quỹ đạo ngay nhưng **giữ nguyên trạng thái `ENABLED`** (vẫn giữ lực đỡ tay máy).
  - **`Disable` / `STOP · DISABLE TẤT CẢ`**: gửi lệnh `STOP` đưa drive về `RESET` và khôi phục tham số gốc. Hãy đỡ tay máy trước khi `Disable`.
  - Khi gặp `JogLockout` hoặc mất kết nối `can0`, dùng nút **`Xóa khóa / Kết nối lại`** sau khi đã kiểm tra E-stop tại chỗ.
- **Hiệu chuẩn:** bấm nút **`Hiệu chuẩn`** cạnh ô nhập bước để mở thẻ **Chẩn đoán CAN & Khớp**. Không cho phép lưu cấu hình dấu/zero mới khi đang có động cơ `ENABLED`.

Trước mỗi lần bật Enable, xác nhận đế robot đã kẹp chặt, giá đỡ giữ được tay khi ngắt lực, vùng quét trống và E-stop trong tầm tay.

Trong thẻ **Kịch bản Thực tế**, chọn T1–T8 và bộ điều khiển để chạy thử trong MuJoCo. [Video và kết quả mô phỏng](../../artifacts/real_tasks/)

Ảnh camera và đồ thị co giãn theo cửa sổ. Dùng **Ghi CSV** để chọn tệp và ghi phiên MuJoCo đang xem ở 50 Hz theo thời gian mô phỏng. **Dừng và lưu CSV**, đặt lại hoặc đóng cửa sổ sẽ hoàn tất bản ghi. CSV có thời gian, góc đo và góc tham chiếu (rad), vận tốc (rad/s), mômen actuator (N·m), hành trình và lực dẫn động kẹp. Thẻ **Đồ thị** xem một khớp hoặc cả sáu khớp, với 15 giây mô phỏng gần nhất. Khi demo kết thúc, thẻ này hiển thị toàn bộ vết demo, kèm nút **CSV demo** để xuất ở nhịp mẫu gốc.

Trong thẻ **Demo & ROS 2**, nút **Mở MoveIt + RViz** chuyển phiên MuJoCo đang xem vào Docker với ROS 2 Jazzy và giữ góc khớp, trạng thái vật cùng đồng hồ mô phỏng. RViz, camera, đồ thị và CSV nhận dữ liệu từ chung một phiên. Trong RViz, chọn nhóm `arm`, đặt mục tiêu và dùng **Plan & Execute**. Khi MoveIt đang thực thi, app khóa nút điều khiển trực tiếp. Khi rảnh, nút **Áp dụng điểm đặt** điều khiển chính tay và kẹp đang thấy trong RViz. Nút **Dừng** thoát ROS 2 và app giữ trạng thái cuối để có thể tiếp tục cục bộ. Lần chuẩn bị đầu cần Docker và Internet để tải ảnh nền, gói ROS và cấu hình B601-RS của Seeed.

RViz hiển thị bàn, vật và các vùng đích qua marker MuJoCo. MoveIt dùng scene lập kế hoạch của Seeed, nên marker bàn và vật hiện chỉ có tác dụng hiển thị. [Ghi chép và kiểm chứng](../EXPERIMENTS.md).

RViz mở sẵn ảnh màu **D405 cổ tay** và **Camera trên cao**. Trong bảng **Displays**, có thể bật **Depth D405** hoặc **Depth trên cao**. Hai camera xuất RGB `rgb8`, depth `32FC1` theo mét và `CameraInfo` tương ứng, với độ phân giải 320 × 240 và mục tiêu 10 Hz. Tên gốc ROS lần lượt là `/rebotarm/wrist_camera` và `/rebotarm/overhead_camera`. Ảnh là dữ liệu render từ cùng trạng thái MuJoCo dùng để điều khiển, với thông số hình học camera mô phỏng.

```sh
rtk .venv/bin/python -m b601.desktop
```

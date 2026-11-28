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

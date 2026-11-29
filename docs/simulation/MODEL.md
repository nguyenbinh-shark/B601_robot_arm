# Nguồn và mô hình B601-RS

Mô hình được tạo từ [URDF và MJCF RS của Seeed](https://github.com/Seeed-Projects/reBot-DevArm/tree/7c85670dd922af13c16cf90278fb2280b675b00d/Rebot_Arm_description/RS), revision `7c85670dd922af13c16cf90278fb2280b675b00d`. [BOM và cơ khí RS v1.0](https://github.com/Seeed-Projects/reBot-DevArm/blob/7c85670dd922af13c16cf90278fb2280b675b00d/hardware/reBot_B601_RS/README.md) phân biệt bản mở với một số chi tiết sản xuất. `VLA/robot_B601.pdf` là datasheet SKU 100065783 của **B601-DM**.

[Hướng dẫn Motor SDK của Seeed](https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/) ánh xạ J1–J3 sang RS06, J4–J6 và kẹp sang RS00. [Tài liệu RobStride](https://github.com/RobStride/Product_Information) công bố RS06 11/36 N·m và RS00 5/14 N·m (định mức/đỉnh). Điểm tốc độ định mức là 100 rpm trong điều kiện công bố, momen định mức phụ thuộc tản nhiệt. Tốc độ không tải lần lượt 480 và 315 rpm. Các số này chưa xác định đường bao sử dụng trên tay máy thực tế.

- Khớp quay, trục, hình học mesh, khối lượng, tâm khối lượng, tensor quán tính và damping lấy từ MJCF RS. Seeed mô tả khối lượng và tâm khối lượng RS là giá trị họ đo, nhóm dự án chưa đo lại robot. Damping và frictionloss được giữ theo nguồn mô phỏng, chưa có nhận dạng. Base cố định, trọng lực `(0, 0, -9.81) m/s²`.
- Giới hạn điều khiển lấy phần giao URDF và MJCF, xem bảng từng khớp trong [model_audit.json](../../artifacts/model_audit.json). Ví dụ J2 có cận dưới 0 rad ở URDF và −0,2 rad ở MJCF. Cấu hình benchmark giới hạn đặt 2 rad/s và 10 rad/s² cho cả sáu khớp.
- Motor truyền đơn vị với trần mô phỏng 20 N·m (J1–J3), 8 N·m (J4–J6) và tốc độ đổi momen 500/200 N·m/s tương ứng. Đây là giả định nghiên cứu, cao hơn mức định mức và thấp hơn mức đỉnh trong tài liệu. Benchmark đo riêng phần mẫu vượt định mức. Mô hình hiện không bao gồm nhiệt, giới hạn dòng/nguồn, đường bao momen–tốc độ hay độ trễ firmware.
- Kẹp giữ ở độ mở gốc 0 m. Mô hình giữ khối lượng và hình học hai ngón cùng thân kẹp, bỏ khâu ảo 1 g và motor/khớp dẫn động kẹp trong MJCF. TCP lấy ở `gripper_end`. Để tránh va chạm giả tại mặt lắp cố định, loại đúng cặp mesh `base_link`–`link1` (độ chồng ban đầu khoảng 10,4 mm). Giữ các cặp tự va chạm còn lại theo MJCF. Kịch bản tải dùng khối lượng cầu giả định bán kính 35 mm, tâm lệch 60 mm theo trục −X của TCP, gắn cứng, không tương tác với vật thể. Mô hình danh nghĩa của bộ điều khiển luôn là bản không tải.
- MuJoCo 4.0.1 với `implicitfast`, bước 1 ms và chu kỳ điều khiển 4 ms. Pinocchio 4.1.0 đọc trực tiếp URDF riêng để đối chiếu.

```sh
rtk bash models/fetch.sh
rtk .venv/bin/python -m b601.audit
```

Seed 601 với 200 cấu hình trong miền mô hình. Sai khác lớn nhất là TCP 45,05 nm và 16,52 nrad, trọng lực 7,44 nN·m, phần tử ma trận khối lượng 2,96×10⁻⁹ kg·m². Lệnh motor và phép thử bão hòa khớp chính xác với lực suy rộng trong phép thử. Lệch quỹ đạo tối đa so với bước 0,5 ms là 0,596 mrad tại 1 ms và 1,813 mrad tại 2 ms, trong thử nghiệm 2 s và không có tự tiếp xúc sau chỉnh sửa. Các ngưỡng trong JSON kiểm tra tính nhất quán của hai mô hình và phép tích phân cục bộ.

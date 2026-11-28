# Workflow phát triển B601-RS

Đọc [quy tắc agent](../AGENTS.md), [trạng thái hiện tại](PROGRESS.md), [nhật ký thí nghiệm](EXPERIMENTS.md) và [hướng dẫn Goal](GOAL.md). Các mốc dưới đây định hướng công việc; đánh dấu hoàn thành chỉ khi có bằng chứng thực tế, không lấy ngưỡng giả định làm thông số nhà sản xuất.

## Chu trình mỗi mốc

1. Kiểm tra workspace, checkpoint, log và tiến trình còn chạy; xác minh việc kế tiếp có phù hợp trạng thái thực tế.
2. Chọn một kết quả nhỏ có thể kiểm chứng; ghi nguồn và giả định trước khi dùng số liệu. Làm việc trong phạm vi yêu cầu, bảo toàn dữ liệu hiện có.
3. Thực hiện, chạy kiểm thử phù hợp và lưu bằng chứng. Nếu thất bại, ghi kết quả và chọn bước tiếp theo dựa trên nguyên nhân; tiếp tục phần việc độc lập khi có thể.
4. Cập nhật `PROGRESS.md` ngay sau mốc: trạng thái, tệp hoặc log bằng chứng, kiểm thử và kết quả, rủi ro, việc tiếp theo. Ghi từng thí nghiệm vào `EXPERIMENTS.md`.
5. Sau gián đoạn, kiểm tra checkpoint với tệp và tiến trình thực tế; chạy lại kiểm thử cần thiết nếu kết quả cũ không còn áp dụng. Không phụ thuộc vào việc agent có thể lưu tại thời điểm quota kết thúc.

## Thứ tự kỹ thuật và điều kiện qua mốc

1. **Nguồn và mô hình:** tìm URDF, mesh, BOM và tài liệu chính thức đúng phiên bản; đối chiếu khớp, trục, quán tính, trọng lực, tải và giới hạn. Ghi nguồn, phiên bản, thông số chưa biết và giả định. Chuyển MJCF; kiểm tra FK và trọng lực MuJoCo–Pinocchio, ổn định bước tích phân và actuator momen.
2. **HAC tham chiếu:** xây dựng nhãn ngôn ngữ, độ đo mờ và ánh xạ ngữ nghĩa có thể tái lập; biểu diễn bảng luật, nội suy và miền vật lý cố định. Kiểm tra thứ tự, trung hòa, tính liên tục và từng nút luật; so sánh Python với lõi C++.
3. **Tuning luật offline:** giữ miền vật lý cố định; tối ưu luật rời rạc dưới ràng buộc, sau đó tối ưu tham số ngữ nghĩa. Chia tập tuning, lựa chọn và kiểm thử; so sánh bảng gốc, chỉ luật, chỉ ngữ nghĩa và kết hợp. Lưu seed, ngân sách, cấu hình và luật đã thay đổi.
4. **Benchmark MuJoCo:** kiểm tra quỹ đạo khớp và Cartesian khả thi, đáp ứng bước qua quỹ đạo mượt, nhiễu, tải và trễ. Đánh giá RMSE, quá điều chỉnh, xác lập, biến thiên momen, bão hòa, thời gian tính và lỗi; dùng điều kiện và ngân sách tuning công bằng cho đối chứng. Báo cáo cả trường hợp thất bại.
5. **HAL mô phỏng và chuẩn bị phần cứng:** tách lõi điều khiển khỏi I/O, kiểm tra timestamp, watchdog và giới hạn trong mô phỏng và replay ngoại tuyến. Lập kế hoạch thử an toàn từng bước. Theo phạm vi đã chốt cho Goal này, kiểm tra CAN dành cho giai đoạn phần cứng sau. Việc thực thi trên robot thật cần điều kiện an toàn và ủy quyền phù hợp.

Nếu nguồn mô hình, tham số hoặc thiết bị chưa có, không tự bịa dữ liệu: đánh dấu chưa xác nhận, tìm nguồn phù hợp và tiếp tục những phần độc lập. Giới hạn momen liên tục, cực đại, đường bao theo tốc độ và thang mã hóa CAN là các khái niệm riêng.

## Nhánh song song: điều khiển góc để kiểm thử tầng trên

- Khi có mô hình động học khả dụng, triển khai trong MuJoCo một bộ servo vị trí tạm thời, nhận quỹ đạo khớp `q_d`, `dq_d`, `ddq_d` qua cùng giao diện tham chiếu và trả trạng thái, timestamp, lỗi qua cùng giao diện với nhánh HAC. Tầng trên chọn backend bằng cấu hình; không phụ thuộc mã HAC hay giao thức CAN. Kiểm tra giới hạn vị trí, vận tốc, gia tốc và actuator, xử lý điểm đặt cũ hoặc không hợp lệ.
- Cho phép tầng trên phát triển và kiểm thử sinh quỹ đạo, IK, lệnh và các luồng VLA sẵn có mà không chờ tuning HAC. Giới hạn thời gian, lực/momen và đặc tính servo phải được cấu hình, ghi nhận là giả định hoặc dữ liệu có nguồn; tránh servo lý tưởng làm che các giới hạn mô hình.
- Kiểm thử các điểm đặt, chuyển đoạn liên tục, giới hạn khớp, IK thất bại và mất/cũ lệnh; ghi log trạng thái thực, tham chiếu và backend. Chạy cùng kịch bản qua backend HAC khi sẵn sàng, đánh giá lại mọi chỉ tiêu liên quan; kết quả servo vị trí chỉ chứng minh phần tích hợp tầng trên trong điều kiện mô phỏng đó.
- Mặc định chỉ mô phỏng. Servo điều khiển góc không phải giao tiếp thuần momen và không chứng minh chuyển đổi sim-to-real 1:1. Dùng chế độ góc trên robot thật là bước riêng: xác nhận phần cứng, firmware, giao thức, giới hạn, watchdog và phương án an toàn, cùng ủy quyền phù hợp trước khi gửi lệnh.

## Quy tắc hoàn tất

Một mốc chỉ hoàn tất khi sản phẩm, cấu hình và kiểm thử tương ứng tồn tại, kết quả được lưu và các giới hạn được ghi rõ. Toàn bộ mục tiêu chỉ hoàn tất khi các tiêu chí Goal được xác minh bằng tệp và log; thiếu dữ liệu hoặc hết ngân sách không phải là hoàn thành. Ghi rõ việc còn lại và cách tiếp tục khi bị chặn.

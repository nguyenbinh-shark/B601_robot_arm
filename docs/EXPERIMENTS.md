# Nhật ký thí nghiệm

Chưa chạy thí nghiệm điều khiển hoặc benchmark trong bước thiết lập workflow. Không tạo kết quả giả; mỗi lần thử thực tế thêm một mục theo mẫu dưới đây, bao gồm cả lần không thành công.

## Mẫu ghi

```text
ID và thời điểm:
Mục tiêu và giả thuyết:
Môi trường: mô phỏng / phần cứng / kiểm thử phần mềm
Phiên bản mã, mô hình, nguồn thông số và cấu hình:
Seed, thời gian chạy, quỹ đạo, tải, nhiễu và điều kiện đầu:
Bộ điều khiển, luật, miền vật lý và ngân sách tuning:
Lệnh thực thi hoặc cách tái lập:
Chỉ số, đơn vị, kết quả và tiêu chí đạt:
Lỗi, giới hạn, giả định và các trường hợp thất bại:
Đường dẫn log, cấu hình và đồ thị:
Kết luận có bằng chứng và bước tiếp theo:
```

Các mục không áp dụng ghi `không áp dụng`; mục chưa biết ghi `chưa xác minh`. Không chuyển kết luận mô phỏng thành kết luận về robot thật.

## M01 · Đối chiếu mô hình và bước tích phân · 2026-11-27

- Nguồn, môi trường và giả định trong [MODEL.md](MODEL.md). Lần cài bằng `python3 -m venv` mặc định thất bại vì thiếu `ensurepip`, launcher `virtualenv` cũng thiếu module. Phục hồi bằng `python3 -m venv --without-pip .venv` và `python3 -m pip --python .venv/bin/python install -r requirements.txt`.
- `rtk .venv/bin/python -m b601.audit`, seed 601, 200 cấu hình tĩnh. Thử truyền và bão hòa momen riêng. Thử tích phân qua quỹ đạo servo kiểm tra 2 s ở bước 0,5/1/2 ms, không tải. Không tuning.
- [Lần đầu](../artifacts/model_audit_initial_contact.json) không đạt do 4 điểm tiếp xúc đế–khớp 1, mặc dù các chỉ số động học và tích phân đạt. Kiểm tra tiếp xúc tại HOME cho thấy chồng khoảng 10,4 mm ở mặt lắp cơ khí. Sau khi thêm loại trừ đúng cặp, [báo cáo](../artifacts/model_audit.json) đạt mọi ngưỡng và không có tiếp xúc ở cả ba bước. Chênh trọng lực tối đa 7,44×10⁻⁹ N·m, chênh quỹ đạo 1 ms so với 0,5 ms là 0,596 mrad.
- Kiểm tra IK thăm dò cho thấy đường từ `HOME + [0,-.15,.15,-.05,0,0]` với tịnh tiến `[0,.05,-.035]` m bị tự va chạm tại 0,931 s. Các đường benchmark được sàng lọc trước khi mô phỏng.

## M02a · Pilot cấu trúc phản hồi · 2026-11-27

- [Pilot đầu](../artifacts/pilot_initial.json) dùng phản hồi HAC ở miền gia tốc, nhân qua ma trận khối lượng, và triệt damping theo vận tốc đo. Ca Cartesian tải 0,35 kg cho HAC RMSE TCP 184,66 mm và 50 tick lỗi. Ca bước pilot khác bị loại khi sàng lọc vì tham chiếu tự va chạm, trước khi chạy điều khiển.
- [Đổi sang momen phản hồi trực tiếp](../artifacts/pilot_torque_feedback.json) và bù damping theo vận tốc đặt. Tải 0,35 kg còn khoảng 21,7 mm, không có tick lỗi, nhưng momen dao động tới 218,7 N·m/s RMS.
- [Pilot chốt miền](../artifacts/pilot_final_domains.json) tăng miền tốc độ lỗi cho các trục nhạy. Cùng ca tải cho 21,93 mm, 37,9 N·m/s RMS và 0 tick lỗi. Trong ca chuyển đoạn tuning, RMS giảm từ 228,2 xuống 1,0 N·m/s. Những ca pilot không dùng làm tập kiểm thử độc lập.

## M02b · Kiểm thử giao diện và HAC tham chiếu · 2026-11-27

- `rtk .venv/bin/python -m pytest -q tests/test_upper_layer.py -k 'position or boundaries or invalid_motion or hal_state'`: 11 đạt, 3 bỏ theo bộ lọc. Chạy lại cùng kiểm thử tích hợp cho HAC trong suite `rtk .venv/bin/python -m pytest -q tests/test_hac.py tests/test_upper_layer.py`: 21 đạt. C++ biên dịch C++17 với `-Wall -Wextra -Werror`.
- Quỹ đạo khớp sáu chiều và đường TCP có định hướng cố định được thử đầu-cuối. Xác minh tay không bị tự va chạm trong các ca dương, từ chối IK ngoài miền, hết lệnh sau 80 ms, mẫu phản hồi cũ sau 12 ms, momen hữu hạn và kẹp trần/tốc độ đổi momen.

## M03 · Tìm kiếm ngoại tuyến · 2026-11-27

- Cấu hình và giới hạn chốt ở [HAC.md](HAC.md). `rtk .venv/bin/python -m b601.tune`. Seed 6711027, 36 ứng viên mỗi nhánh tuning, shortlist 5, cùng ca và giới hạn đối chứng. [Log](../artifacts/tuning_run.log) và [lịch sử ứng viên](../artifacts/tuning.json).
- Điểm tập lựa chọn HAC gốc 0,656067, chỉ luật 0,491818, chỉ ngữ nghĩa 0,452682, kết hợp 0,432460. PD momen 0,378778 và servo vị trí 0,580432. Không dùng tập benchmark trong tìm kiếm. Hai hệ số Kp đối chứng đạt cận trên hộp tìm kiếm, nên kết luận giới hạn trong ngân sách này.

## M04 · Benchmark độc lập · 2026-11-27

- `rtk .venv/bin/python -m b601.benchmark`, seed 60401–60409. Quỹ đạo khớp, Cartesian, bước mượt, nhiễu đo, tải giả định, trễ 24 ms, xung momen và tổ hợp. Chu kỳ 4 ms, bước 1 ms, giữ cuối khoảng 750 ms. Giữ nguyên cấu hình và mã băm từ tập chọn.
- HAC kết hợp đạt 8/8 ca trong miền, RMSE khớp 0,005346 rad, TCP 7,573 mm trung bình theo ca. PD momen đạt 0,004553 rad và 6,296 mm. HAC kết hợp có RMS tốc độ đổi momen trung bình 22,82 N·m/s, riêng nhiễu đo 93,97 N·m/s. Ca tải 0,8 kg có 26,80% mẫu J3 vượt momen định mức.
- Ca quá tải 6 kg thất bại với TCP RMSE 626 mm, 21 tick có tiếp xúc, 150 tick vượt tốc độ. Quan sát 369 tick từ chối nối lại và 12,39% mẫu momen khớp chạm trần. [Báo cáo](BENCHMARK.md), [log](../artifacts/benchmark_run.log), [vết](../artifacts/benchmark_traces.npz), [đồ thị](../artifacts/benchmark.png).
- Hai lần chạy `b601.demo --trajectory cartesian` chọn backend servo gốc rồi HAC kết hợp qua cùng giao diện. RMSE TCP 0,421 mm và 0,004 mm ở đúng đường danh nghĩa này. [Servo](../artifacts/demo_position.json), [HAC](../artifacts/demo_hac.json).

## M05 · Replay HAL và CAN ngoại tuyến · 2026-11-27

- `rtk .venv/bin/python -m pytest -q`: 25 đạt. Thử watchdog trạng thái và lệnh, bão hòa/rate limit, mô hình lỗi, lượng tử hóa và ngân sách bus. `rtk .venv/bin/python -m b601.can_audit`: không có vi phạm nửa bước mã trên chín vết HAC.
- Hai manual CAN 2.0 260713 từ RobStride được đọc và đối chiếu Type 1/2, ID mở rộng và miền góc/tốc độ/momen. Giả định 6 motor, mỗi chu kỳ 4 ms có một yêu cầu/một phản hồi mỗi motor, 1 Mbps, tải tính toán 39,3–48,0%. [Audit ngoại tuyến](../artifacts/can_offline.json).
- `rtk ip -details -o link show type can` có đầu ra rỗng và không tìm thấy capture trong workspace. Người dùng xác nhận hiện chưa có log CAN. Tải bus thực tế chưa đo, cần log thụ động của đúng B601-RS có bitrate, số motor và tần số lệnh. [Kế hoạch](HARDWARE.md).

## M06 · Khép kiểm chứng MuJoCo · 2026-11-27

- Người dùng chuyển kiểm tra CAN sang giai đoạn phần cứng sau. Lần chạy khép Goal dùng `rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py`, đạt 21 ca về hai backend mô phỏng, lõi HAC Python–C++ và replay HAL. [Log](../artifacts/simulation_tests.log).
- Chạy lại đối chiếu MuJoCo–Pinocchio cho 200 cấu hình và nhận đúng kết quả lưu. Đối chiếu miền cố định, cấu hình tuning, tách seed tuning/chọn/kiểm thử và ràng buộc luật. Xác minh hai backend nhận cùng đường TCP và tính lại RMSE khớp từ cả 54 vết benchmark. Bằng chứng tải và va chạm thuộc mô phỏng. [Checkpoint](PROGRESS.md).

## M07 · Sàng lọc và pilot HAC tải 0–5 kg · 2026-11-27

- Sàng lọc các mốc và quỹ đạo đã định bằng IK, giới hạn q/dq/ddq, tự tiếp xúc, momen động lực học nghịch tại cả hai mức tải của từng ca chuyển tải. Bước điều khiển 4 ms, tích phân 1 ms, momen và miền HAC từ pha trước. Lần đầu, ca tuning đổi 2,5→5 kg vọt lên 86,5% trần và đường Cartesian 5 kg tập độc lập lên 87,7%. Thu ngắn biên độ ca tuning xuống 72%. Dời điểm đầu đường Cartesian độc lập −0,06 rad ở J2 và +0,04 rad ở J3 theo momen tĩnh rồi chạy lại sàng lọc. Chưa chạy bộ điều khiển trên tập độc lập ở mốc này.
- `rtk .venv/bin/python -m b601.adaptive_run preflight`: 7 ca tuning, 16 ca chọn và 22 ca độc lập qua ngưỡng 85% trần; mức cao nhất lần lượt 84,09%, 81,90% và 83,49%. Ca HOME ở 5 kg bị loại, J3 cần 29,38 N·m và J4 cần 13,10 N·m. [Báo cáo sàng lọc](../artifacts/adaptive/preflight.json).
- [Pilot đầu](../artifacts/adaptive/pilot.json) dùng bảng HAC gốc và bộ quan sát xung lượng 32 tick. Ca Cartesian 5 kg đạt 367,16 mm RMSE TCP, xuất hiện tiếp xúc sau khi mất bám J4. Độ nhạy theo tải khi bắt đầu thấp vì thành phần quán tính và trọng lực theo tải gần triệt tiêu trong chuyển động rơi ban đầu. Bỏ nhiễu hoặc trễ lệnh trong tái hiện vẫn mất bám.
- Giảm ngưỡng hồi quy chuẩn hóa từ 0,08 xuống 0,025, số mẫu tối thiểu từ 8 xuống 4, hằng số lọc từ 60 xuống 32 ms và nâng tốc độ đổi ước lượng tối đa từ 30 lên 80 kg/s. Cùng ca 5 kg về 14,98 mm, không có tiếp xúc, vào dải ±0,5 kg trong 0,112 s. Pilot mới đạt 23/23 ca tuning và chọn. Bốn ca đổi tải trên tập chọn đạt dải sau 0,128–0,140 s. [Thiết kế bộ quan sát](ADAPTIVE_HAC.md), [kết quả pilot đã sửa](../artifacts/adaptive/pilot_revised.json).

## M08 · Tuning trực tiếp nhãn luật thích nghi · 2026-11-27

- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.adaptive_run tune --workers 8`. Seed nhãn 671511. Mỗi nhánh 96 ứng viên, 7 ca mỗi ứng viên, và 5 ứng viên chạy thêm 16 ca lựa chọn. Giữ ngữ nghĩa `α = [0.3784,0.5625,0.4184]` và miền vật lý trước. Nhật ký lưu điểm từng ca, kết quả âm, seed và luật từng ứng viên trong checkpoint. [Log](../artifacts/adaptive/tuning.log).
- Điểm lựa chọn càng nhỏ càng tốt. Một bảng 14,641975 (9/16), sáu bảng cố định 11,742779 (10/16), sáu bảng có bù tải 0,213199 (16/16), 18 bảng thích nghi 0,228988 (16/16). TCP RMSE trung bình tập chọn có tải lần lượt 119,728 mm ở sáu bảng cố định và 2,296 mm ở bản thích nghi. Bản 7×7 đạt cổng lựa chọn nên khóa cấu hình ở vòng đầu. [Cấu hình khóa và bộ xếp hạng](../artifacts/adaptive/locked.json).

## M09 · Benchmark tải độc lập và kiểm tra vết · 2026-11-27

- `rtk .venv/bin/python -m b601.adaptive_run benchmark` dùng seed 671400–671421 và ca âm 671499. Khóa mã, mô hình, quỹ đạo và cấu hình từ M08 trước khi mô phỏng tập độc lập. Cùng trần momen/slew và giao diện cho năm backend. Lưu nhiễu, trễ lệnh, thời điểm đổi tải và vị trí đầu theo từng ca. [Log](../artifacts/adaptive/benchmark.log), [kết quả](../artifacts/adaptive/benchmark.json).
- Bản 18 bảng đạt cả 22 ca dương và ba ca cố định 5 kg với TCP RMSE lần lượt 3,140 mm, 4,579 mm và 4,164 mm cho quỹ đạo khớp, đường TCP và bước mượt. Bốn ca đổi tải giữ sai số ước lượng trong ±0,5 kg sau 0,128–0,140 s. Không vi phạm trần momen/slew. Tỷ lệ mẫu yêu cầu bão hòa cao nhất 0,166% ở ca Cartesian 5 kg. J4 vượt định mức trong 3,972 s ở ca đó.
- TCP RMSE trung bình ca có tải giảm 98,35% so với sáu bảng cố định, từ 139,276 mm xuống 2,303 mm. Đối chứng sáu bảng có bù tải theo ước lượng đạt 1,734 mm và 22/22. Phương pháp nội suy bảng theo tải chưa thể hiện cải thiện TCP RMSE so với đối chứng đó. Ca HOME 5 kg bị sàng lọc, khi cố tình mô phỏng có 431,52 mm RMSE và 71 tick tiếp xúc.
- `rtk .venv/bin/python -m b601.adaptive_report` kiểm tra dữ liệu gốc của 115 vết và tính lại RMSE, thời gian vượt định mức, dải ước lượng, trần momen/slew, cùng tính hợp lệ của luật. Đã chạy lại demo chế độ góc, HAC cũ và HAC thích nghi. [Kiểm chứng](../artifacts/adaptive/verification.json), [đồ thị](../artifacts/adaptive/load_changes.png), [demo mới](../artifacts/adaptive/demo_cartesian_5kg.json).
- `rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py` đạt 29 ca. Kiểm tra thêm việc chuyển lưới và đột biến nhãn ở kích thước 7, 9, 11, với 18 bảng riêng biệt và hợp lệ ở mỗi kích thước. [Log kiểm thử](../artifacts/adaptive/simulation_tests.log).

## M07 · Kiểm tra scene gắp cho VLA · 2026-11-27

- Nạp `rs_grasp_scene.xml` trực tiếp với MuJoCo 4.0.1, render qua EGL ở tư thế reset. Cả hai camera trả ảnh RGB 320 × 240 và depth hữu hạn, dương, có biến thiên. Phân đoạn của trình mô phỏng xác nhận khối xanh xuất hiện ở cả hai góc. Góc cổ tay có pixel depth xa tới 30,99 m, cần mặt nạ nền và giới hạn tầm đo khi xuất quan sát RGB-D. [Kết quả và mã băm nguồn](../artifacts/vla_scene_smoke.json).
- Xuất ảnh kiểm tra trực quan ở cùng tư thế reset qua EGL, với khung 640 × 480 cho mỗi góc nhìn. Bản đồ depth cổ tay dùng thang màu 0,08–0,60 m và tô xám điểm ngoài khoảng. [Ảnh kiểm tra](../artifacts/vla_scene_preview.png).
- Từ trạng thái reset, giữ sáu khớp bằng bù bias và PD tạm thời với Kp = 120, Kd = 6, dùng trần momen trong `b601.interface`. Kẹp nhận mục tiêu 25 rồi 3 mm mỗi ngón, mỗi pha 1 s ở bước mô phỏng 1 ms. PD kẹp dùng Kp = 500 N/m, Kd = 4 N·s/m và giới hạn lệnh ±8 N thử nghiệm. Hành trình cuối của khớp dẫn động lần lượt 24,98 và 3,02 mm, độ lệch tức thời lớn nhất giữa khớp dẫn động và hai ngón là 0,131 mm. Kẹp không tải, thử tại một tư thế.
- `rtk .venv/bin/python -m pytest -q tests/test_upper_layer.py` đạt 14 ca trên mô hình kiểm thử tầng trên hiện có. Chưa kiểm tra khả năng giữ và thả vật, replay rollout hoặc huấn luyện policy trong scene gắp.

## Bảng điều khiển desktop và MoveIt · 2026-11-27

- Kiểm tra GUI bằng thao tác đặt J1 = 8° và kẹp = 25 mm mỗi ngón. Phản hồi J1 là 0,139628 rad, khớp dẫn kẹp là 25,0002 mm. Đổi được ảnh sang camera D405. Demo servo vị trí chạy từ nút bấm đạt TCP RMSE 0,421 mm và có vết NPZ. [Nhật ký demo](../artifacts/desktop/demo-1795798301566728135.log).
- Build ROS 2 Jazzy lần đầu thiếu hai phụ thuộc nội bộ của workspace Seeed. Đổi sang build theo cây phụ thuộc của `rebotarm_moveit_config`; build thành công bốn package. [Lần đầu](../artifacts/desktop/ros-build.log), [build đạt](../artifacts/desktop/ros-build-final.log).
- MoveIt ban đầu từ chối trạng thái J2 đo nằm thấp hơn cận dưới khoảng 11 µrad. Phiên ROS chuyển tư thế khởi tạo vào trong cận 0,02 rad. Lần chạy kế tiếp thực thi quỹ đạo tay thành công nhưng action kẹp trả `numpy.bool_`, bị hàm chuyển đổi của ROS từ chối. Chuẩn hóa kết quả kẹp về `bool` của Python. [Lỗi cận J2](../artifacts/desktop/ros-plan-execute.log), [lỗi phản hồi kẹp](../artifacts/desktop/ros-rviz-final.log).
- Mở GUI và bấm nút MoveIt/RViz trong kiểm thử. Gọi action `MoveGroup` với thực thi bật, MoveIt báo hoàn tất; J1 từ gần 0 tới −0,12002 rad. Action kẹp 25 mm báo đạt và trạng thái hai ngón đều khoảng 24,01 mm tại thời điểm ghi. Nút Dừng đóng container. [Kết quả](../artifacts/desktop/ros-e2e.log), [nhật ký ROS](../artifacts/desktop/ros-1795798549128944927.log), [mã kiểm tra](../ros2/smoke.py).

## Kiểm tra co giãn GUI, ghi CSV và đồ thị · 2026-11-28

- Thử bằng các widget Tk thực ở cửa sổ 780 × 540 và 1380 × 860. Ảnh hiển thị tương ứng 411 × 308 và 840 × 630, giữ tỷ lệ 4:3. Chọn được J1 hoặc cả sáu khớp, đồng thời kiểm tra các đường góc tham chiếu và mômen lấy dữ liệu từ đúng nguồn đã chọn.
- Đặt J1 = 12° và kẹp = 25 mm trong MuJoCo cục bộ. CSV có 53 dòng mẫu cách đều 0,020 s và không thêm dòng khi tạm dừng. Mẫu cuối J1 = 0,20944 rad và kẹp = 24,981 mm. Đặt lại hoàn tất tệp đang ghi trước khi reset đồng hồ. [CSV trực tiếp](../artifacts/desktop/telemetry-ui-check.csv), [CSV trước khi reset](../artifacts/desktop/telemetry-reset-check.csv).
- Chạy demo TCP từ nút bấm và xuất 531 mẫu. Đối chiếu cột mômen actuator với vết NPZ và kiểm tra đồ thị. `rtk .venv/bin/python -m pytest -q` đạt 33 ca. [CSV demo](../artifacts/desktop/demo-ui-check.csv), [đồ thị demo](../artifacts/desktop/telemetry-plots-check.png).

## Đồng bộ app, RViz và MuJoCo · 2026-11-28

- Trạng thái bắt đầu từ app với J1 gần 5° và khối xanh dịch 10 mm, sau đó mở MoveIt/RViz. Cả J1, vị trí khối xanh và thời gian được giữ qua lần chuyển. Action MoveIt thành công, app thấy J1 −0,03290 rad và phản hồi ROS của cùng động tác là −0,03299 rad. Lệnh ngược từ app đặt J1 = 9° và kẹp = 16 mm, sau đó dừng mô phỏng. J1 đọc từ app và ROS cùng bằng 0,15830136 rad, marker khối xanh trùng với vị trí MuJoCo. [Kết quả](../artifacts/desktop/shared-rviz-check.json), [log phiên](../artifacts/desktop/ros-1795800234914200742.log).
- Lần thử đầu xác minh action nhưng bộ kiểm tra lấy sai định dạng `ros2 topic echo --field`. Chuyển sang đọc `JointState` bằng `rclpy`. Lần thử sau phát hiện gói trạng thái xác nhận tạm dừng tạo khoảng CSV 12 ms. Tách gói xác nhận trạng thái khỏi mẫu sau mỗi năm chu kỳ động lực học, ghi được 179 mẫu cách đều 0,020 s. Đặt lại khởi động timeline mới và nút Dừng đóng phiên Docker. [Log lần đầu](../artifacts/desktop/ros-1795800013286154145.log), [CSV đạt](../artifacts/desktop/shared-rviz-telemetry.csv).
- Kiểm thử hồi quy đồng bộ góc khớp, vật, momen và lệnh qua socket, đóng kết nối và dọn thư mục tạm. `rtk .venv/bin/python -m pytest -q` đạt 34 ca. [Kiểm thử snapshot](../tests/test_sim_link.py).

## So sánh phản hồi HAC, PID và Mamdani · 2026-11-28

- Dùng PID song song với tích phân mômen, chống windup khi yêu cầu chạm trần hoặc slew và trạng thái khởi tạo bằng 0. Nhánh PID truyền thống dùng phản hồi P+I+D. Nhánh PID bù tải thêm cùng mômen danh nghĩa và phần tải ước lượng của HAC. Mamdani gồm sáu bảng 7×7, hàm thuộc tam giác, toán tử min–max, giải mờ trọng tâm. Các mặt Mamdani dùng cùng miền vật lý như HAC và được tuning trực tiếp nhãn luật. [Mamdani và Assilian, 1975](https://doi.org/10.1016/S0020-7373%2875%2980002-2).
- Giữ seed, quỹ đạo, mô hình, trần mômen, slew và chu kỳ 4 ms của benchmark 0–5 kg. Mỗi nhánh mới tuning 96 ứng viên trên 7 ca và xếp lại 5 ứng viên trên 16 ca chọn. Cùng hàm điểm và ngân sách như HAC. Benchmark sẽ chạy 22 ca đánh giá và ca âm HOME ở 5 kg sau khi khóa đối chứng. [Mã chạy](../b601/feedback_benchmark.py), [log tuning](../artifacts/feedback_compare/tuning.log).
- `rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py` đạt 32 ca. Có kiểm thử đối chiếu trọng tâm Mamdani giải tích với tích phân số, phản đối xứng và điểm trung hòa, và PID tích phân được khi đủ dự phòng, dừng tăng khi bão hòa. [Log](../artifacts/feedback_compare/tests.log).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.feedback_benchmark tune --workers 8`. Lần chạy gián đoạn sau khi đã lưu đủ 96 ứng viên của từng nhánh. Chạy lại từ checkpoint: giữ các lượt chọn đã xong, thực thi shortlist còn thiếu của Mamdani có bù tải, khóa cấu hình. Điểm lựa chọn PID thuần 0,518746, PID có bù tải 0,200763, Mamdani danh nghĩa 22,461701 và Mamdani có bù tải 0,257864. [Log tuning](../artifacts/feedback_compare/tuning.log), [cấu hình](../artifacts/feedback_compare/locked.json).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.feedback_benchmark benchmark`. PID thuần 22/22, RMSE TCP trung bình ca có tải 4,104 mm. Mamdani danh nghĩa 14/22 và 193,389 mm, HAC sáu bảng danh nghĩa 16/22 và 139,276 mm. Hai nhánh danh nghĩa có bù động lực học tay rỗng. PID thuần gửi P+I+D, với tham chiếu slew ở tick đầu theo cùng cơ chế bảo vệ của các nhánh.
- Khi chạy chung feedforward và bộ ước lượng tải, cả bốn nhánh đều đạt 22/22, vào dải ±0,5 kg ở cả bốn lần đổi tải trong tối đa 0,140 s. TCP RMSE trung bình ở 19 ca có tải lần lượt là 1,207 mm với PID, 1,811 mm với Mamdani, 1,734 mm với HAC sáu bảng, và 2,303 mm với HAC 18 bảng. RMS tốc độ đổi mômen trung bình ở 22 ca lần lượt là 31,91, 42,95, 25,61 và 23,60 N·m/s. Bản HAC sáu bảng đánh đổi sai số bám lấy mômen biến thiên ít hơn PID trong benchmark này.
- Cả bảy nhánh thất bại ở HOME 5 kg, có tự tiếp xúc trong ca âm. Chạy PID có bù tải ở 5 kg có ca một khớp vượt định mức đến 3,980 s. P99 thời gian cập nhật lớn nhất tính theo ca vượt 4 ms trên máy chạy benchmark, nên các số liệu chỉ chứng minh bước thời gian mô phỏng 4 ms. Vết NPZ xác minh RMSE của 161 lượt, không có vi phạm trần và tốc độ đổi mômen actuator. [Benchmark và lỗi từng ca](../artifacts/feedback_compare/benchmark.json), [tín hiệu gốc](../artifacts/feedback_compare/traces.npz), [đồ thị](../artifacts/feedback_compare/comparison.png).

## Truy nguyên chênh lệch độ bám HAC và PID · 2026-11-28

- Tính độ dốc phản hồi HAC sáu bảng tại trung hòa từ hai luật trục kề `(W,W)` và miền vật lý đã khóa. Tất cả mẫu tracking của HAC trong 22 ca nằm trong bốn ô kề trung tâm, sau khi tái tạo nhiễu đo và căn trễ tham chiếu. Độ dốc theo sai số góc ở J3/J4 của PID là 208,27/112,81 N·m/rad và của HAC là 131,16/71,05 N·m/rad.
- Chạy chẩn đoán lại ba ca cố định 5 kg và bốn ca chuyển tải, giữ nguyên ước lượng, bù tải, điều kiện thử và hệ số đã khóa. TCP RMSE trung bình là 1,968 mm với PID, 1,855 mm khi đặt Ki = 0, và 2,710 mm khi tiếp tục thay P/D bằng độ dốc tại trung hòa của HAC. HAC gốc trên cùng bảy ca đạt 2,864 mm. Cả ba cấu hình chẩn đoán hoàn thành các ca. Thay P/D trong phép thử này làm tái hiện phần lớn chênh lệch, còn tích phân của cấu hình PID khóa không giải thích lợi thế quan sát ở bảy ca. Kết quả phục vụ giải thích benchmark hiện có. [Phép thử và hệ số từng khớp](../artifacts/feedback_compare/diagnostic.json).

## Tuning lại sáu mặt luật HAC · 2026-11-28

- Giữ bảng 7×7 cho từng khớp. Hai trục vào mỗi khớp có trọng số gia tử `α ∈ [0,15; 0,75]`. Nút đưa vào nội suy là `[−1, −α(2−α), −α, 0, α, α(2−α), 1]`. Mốc chuẩn hóa, miền vật lý, giới hạn actuator, ngữ nghĩa đầu ra và bù tải từ pha trước. Mục tiêu chính là giảm sai số TCP, kèm chi phí RMS tốc độ đổi mômen. Chọn cấu hình đạt 16/16 ca và bốn chuyển tải trên tập lựa chọn, với RMS tốc độ đổi mômen trung bình tối đa 116% của HAC cũ trên tập này.
- `rtk .venv/bin/python -m b601.hac_refine preflight`. Đã sàng lọc IK, tự tiếp xúc, giới hạn chuyển động và momen tham chiếu cho 22 quỹ đạo chưa dùng trong benchmark cũ, seed 671450–671471. Dự phòng momen tham chiếu nhỏ nhất 16,37% và HOME 5 kg bị loại. Lần tuning đầu gián đoạn trước khi ghi batch đầu; đã đối chiếu hash sàng lọc với nguồn và chạy lại. [Sàng lọc](../artifacts/hac_refine/preflight.json), [kiểm thử luật](../artifacts/hac_refine/focused_tests.log).
- Pilot sau khi khởi động lại lưu 80 ứng viên. Điểm phụ thuộc chủ yếu RMSE đưa các ứng viên hàng đầu vào vùng khoảng 43–49 N·m/s trên tập tuning, cao hơn HAC gốc 30,85 N·m/s. Dừng lượt pilot trước khi chạy tập đánh giá để đưa ngưỡng vào cả bước tìm kiếm. Lượt mới thêm chi phí 0,10 mm tương đương cho mỗi N·m/s vượt 116% giá trị HAC gốc ở tập tuning, vẫn giữ ngưỡng lựa chọn độc lập với tuning. [Tìm kiếm pilot](../artifacts/hac_refine/pilot_tuning.log), [ứng viên pilot](../artifacts/hac_refine/pilot_checkpoint.json).
- Lượt 96 ứng viên khép với 11 cấu hình xếp lại trên tập lựa chọn, gồm HAC cũ. HAC cũ đạt 1,746 mm và 27,57 N·m/s. Ứng viên có sai số nhỏ nhất đạt 1,058 mm và 33,70 N·m/s, ứng viên gần ngưỡng nhất đạt 1,153 mm và 32,07 N·m/s. Ngưỡng đã đặt là 31,98 N·m/s. Mở thêm lượt cục bộ, giảm độ dốc phản hồi qua co giãn hai bộ trọng số đầu vào. Chạy lại các phương án cục bộ trên tập tuning và lựa chọn. Tập đánh giá chưa phát sinh kết quả. [Lựa chọn ban đầu](../artifacts/hac_refine/selection_initial.json), [log lượt cục bộ](../artifacts/hac_refine/balance.log).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.hac_refine_balance --workers 8`. Từ các ứng viên bám sát hoặc gần ngưỡng nhất, sinh 22 biến thể tăng trọng số gia tử trên trục vào theo các hệ số cố định đã lưu trong mã. Chọn biến thể 3 từ ứng viên 80, RMSE 1,099 mm và tốc độ đổi mômen 31,81 N·m/s trên tập lựa chọn, đạt 16/16 và 4/4 chuyển tải. So với cấu hình cũ có hai ô luật thay đổi. Độ dốc momen theo sai số góc tại trung hòa tăng từ 131,16 lên 221,01 N·m/rad ở J3 và từ 71,04 lên 161,31 N·m/rad ở J4. [Checkpoint](../artifacts/hac_refine/balance_checkpoint.json), [cấu hình khóa](../artifacts/hac_refine/locked.json).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.hac_refine benchmark`, sau đó `rtk .venv/bin/python -m b601.hac_refine_plot`. Cùng quỹ đạo, giới hạn, tín hiệu nhiễu và bộ quan sát tải. Cả HAC cũ, HAC mới và PID có bù tải đều đạt 22/22. Trên 19 ca có tải, RMSE TCP lần lượt 1,752 / 1,192 / 1,297 mm. RMS tốc độ đổi mômen trên đủ 22 ca lần lượt 24,81 / 28,64 / 30,89 N·m/s. Trung bình riêng bốn ca đổi tải, RMSE lần lượt 3,255 / 1,884 / 2,199 mm. HAC mới vào dải ±0,5 kg sau tối đa 0,140 s.
- Ba ca tải cố định 5 kg theo thứ tự khớp nhiều đoạn, Cartesian và bước mượt cho HAC mới 1,362 / 1,700 / 2,618 mm và PID 1,299 / 1,553 / 2,288 mm. HAC mới không vi phạm trần và slew, nhưng J4 vượt momen định mức 4,048 s trong ca khớp 5 kg. Ca âm HOME 5 kg có tự tiếp xúc cả ba cấu hình. Đối chiếu 69 vết qua hash và tính lại RMSE. [Benchmark](../artifacts/hac_refine/benchmark.json), [vết](../artifacts/hac_refine/traces.npz), [đồ thị](../artifacts/hac_refine/comparison.png).
- `rtk .venv/bin/python -m b601.demo --backend hac-refined --trajectory cartesian --payload 5` đạt RMSE TCP 1,700 mm với cấu hình khóa. Kiểm thử mô phỏng `rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py` đạt 34 ca. [Kết quả demo](../artifacts/hac_refine/demo_cartesian_5kg.json), [log kiểm thử](../artifacts/hac_refine/tests.log).

## Tối ưu bằng tìm kiếm tọa độ và Differential Evolution · 2026-11-28

- Hai nhánh xuất phát từ HAC sáu bảng đã khóa ở mốc trước, cùng 64 ứng viên gồm một cấu hình gốc. Không gian tìm kiếm gồm 12 trọng số gia tử trục vào và sáu chỉ số rời rạc cho mẫu luật trung tâm. Mỗi ô trung tâm được đổi tối đa một bậc, với ô phản đối xứng đi kèm. Từng mẫu được kiểm tra đơn điệu, dấu, trung hòa và bước nhãn. Số mẫu hợp lệ theo J1–J6 là 12, 8, 16, 12, 12, 12. DE/rand/1/bin dùng quần thể 16, hệ số vi sai 0,65, xác suất lai 0,66. Tìm kiếm tọa độ thử lân cận của các ứng viên tốt theo từng trục hoặc từng cặp bảng con của một khớp, với bước trọng số giảm theo ngân sách. [Bài báo DE của Storn và Price](https://doi.org/10.1023/A:1008202821328).
- Hàm mục tiêu dùng 62% RMSE TCP trung bình ca có tải và 38% RMSE ba ca cố định 5 kg, với phạt lỗi và tốc độ đổi mômen. Trên tập chọn ưu tiên hoàn thành ca, budget tốc độ đổi mômen tối đa 110% của HAC gốc, rồi cải thiện cả hai RMSE. Khóa ứng viên trước khi chạy benchmark. Seed tối ưu 671608.
- `rtk .venv/bin/python -m b601.hac_optimize preflight` sàng lọc các seed 671500–671507, 671520–671531 và 671540–671561 theo thứ tự tuning, chọn và độc lập. Lần đầu bốn ca 5 kg có J2 vượt 85% trần danh nghĩa. Chỉnh q2 thêm 0,027 rad, q3 bớt 0,038 rad tại điểm đầu của bốn ca theo sàng lọc, rồi thử lại. Cả 42 ca dương qua sàng lọc, HOME 5 kg bị loại. Các ca độc lập chỉ dùng tham chiếu và động lực học nghịch ở bước này. [Lần đầu](../artifacts/hac_optimize/preflight_initial.json), [sau sửa](../artifacts/hac_optimize/preflight.json).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.hac_optimize tune --workers 8`. Cả hai nhánh có 64 ứng viên khác nhau, shortlist 6 và cấu hình gốc trên cùng 12 ca chọn. Chọn DE ứng viên 61. RMSE ca có tải / ba ca 5 kg trên tập chọn lần lượt là 1,495 / 1,761 mm của HAC trước tối ưu, 1,374 / 1,640 mm của tìm kiếm tọa độ, và 1,308 / 1,566 mm của DE. DE sửa hai ô đối xứng J4, `(W,N) VN→N` và `(W,P) VP→P`, kèm các trọng số đầu vào. Tìm kiếm tọa độ sửa 18 ô tại J1, J5, J6. [Log và seed](../artifacts/hac_optimize/tuning.log), [cấu hình khóa](../artifacts/hac_optimize/locked.json).
- `rtk .venv/bin/python -m b601.hac_optimize benchmark` và `rtk .venv/bin/python -m b601.hac_optimize_plot`. HAC trước tối ưu, tọa độ, DE và PID có bù tải đều đạt 22/22. RMSE ca có tải lần lượt là 1,264 / 1,205 / 1,174 / 1,296 mm. Ba ca cố định 5 kg đạt trung bình 1,724 / 1,584 / 1,513 / 1,678 mm. RMS tốc độ đổi mômen trên 22 ca là 28,90 / 27,66 / 28,07 / 31,55 N·m/s.
- DE đủ bốn chuyển tải và có thời gian vào dải ±0,5 kg tối đa 0,136 s. Ca Cartesian 5 kg đạt 1,258 mm RMSE và J4 vượt mômen định mức 3,768 s. HOME 5 kg có tự tiếp xúc ở cả bốn cấu hình khi cố chạy ca âm. Tính lại RMSE, trần momen và slew actuator từ 92 vết NPZ. `rtk .venv/bin/python -m b601.demo --backend hac-optimized --trajectory cartesian --payload 5` tái hiện 1,258 mm. [Vết](../artifacts/hac_optimize/traces.npz), [benchmark](../artifacts/hac_optimize/benchmark.json), [đồ thị](../artifacts/hac_optimize/comparison.png), [demo](../artifacts/hac_optimize/demo_cartesian_5kg.json).

## Báo cáo và ghi hình bốn quỹ đạo · 2026-11-28

- `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl .venv/bin/python -m b601.render_hac_report`. Lần chạy dùng bộ FFmpeg thực thi từ gói `imageio-ffmpeg` trong thư mục tạm vì máy thiếu lệnh `ffmpeg` hệ thống. Tái chạy cấu hình DE ứng viên 61 từ hash đã khóa. So với vết benchmark, đối chiếu thời gian, vị trí, TCP đo/đặt, tải thật, tải ước lượng và RMSE. Bốn ca có RMSE lần lượt 1,153373, 1,257535, 2,127086 và 1,988106 mm.
- Cả ba camera dùng cùng mẫu thời gian. Sàn, ánh sáng và cầu tải chỉ dùng để minh họa hình ảnh, vật lý mô phỏng chạy trên plant gốc. Preview đầu nền tối, sau đó thêm ánh sáng và sàn hiển thị. Kiểm tra trực quan video cuối và giải mã các tệp H.264 kích thước 1504 × 960, 24 fps, tổng 557 khung. [Log ghi hình](../artifacts/hac_report/video/render.log), [kiểm tra giải mã](../artifacts/hac_report/video/verification.log), [manifest](../artifacts/hac_report/video/manifest.json).
- `rtk .venv/bin/python -m b601.prepare_hac_report` sinh bảng LaTeX và đồ thị đổi tải trực tiếp từ benchmark và manifest. `rtk latexmk -gg -lualatex -interaction=nonstopmode -halt-on-error main.tex` tại thư mục nguồn biên dịch sạch bản 13 trang. Kiểm tra hiển thị và trích văn bản, sửa độ rộng bảng và ký tự ở lượt nháp. [PDF](../artifacts/hac_report/HAC_B601_RS.pdf), [nguồn và hình](../artifacts/hac_report/HAC_B601_RS_LaTeX.zip).

## HAC DE trên ba quỹ đạo dài · 2026-11-28

- `rtk .venv/bin/python -m b601.hac_extended benchmark`. Seed 671701–671703, giữ cấu hình DE, nhiễu, trễ 16 ms và giới hạn actuator. Tham chiếu số 8 không gian tạo bằng 161 nút IK, đối chiếu spline trên 801 điểm với sai số Cartesian tối đa cho phép 0,1 mm. Hai quỹ đạo còn lại dùng bảy đoạn bậc năm. Lần đầu ca quét chạm link3–link5, quỹ đạo nặng yêu cầu 106,8% trần. Giảm góc cổ tay ca quét và co biên J2–J5 của ca nặng còn 36% quanh tư thế đầu. Biên quay đế và cổ tay cuối ca nặng được bảo toàn. Trần momen nghịch động lực học sau sửa 83,3%, 66,5% và 82,2%. [Lần sàng lọc đầu](../artifacts/hac_extended/preflight_initial.log), [sàng lọc sau sửa](../artifacts/hac_extended/preflight.json).
- Số 8 tải 0,75 kg, 18,00 s chuyển động đặt, tầm ngang 0,699 m, TCP đi 2,419 m và RMSE 2,791 mm. Ca quét tải 1,25 kg, 17,20 s, TCP đi 5,584 m, J1 cách cận 0,120 rad và RMSE 6,163 mm. Ca đổi tải 2,5 lên 5 kg, 17,05 s, RMSE 0,775 mm và J4 đạt đỉnh 7,07 N·m. Tải đổi ở 6,60 s, bộ ước lượng vào dải ±0,5 kg sau 0,136 s. Cả ba ca có 0 tick tự tiếp xúc và không vi phạm trần actuator hoặc slew. J2 vượt định mức 19,216 s ở ca số 8, J3 vượt 18,404 s ở ca quét và J4 vượt 8,436 s ở ca đổi tải. [Vết](../artifacts/hac_extended/traces.npz), [kết quả](../artifacts/hac_extended/benchmark.json).
- `rtk .venv/bin/python -m b601.plot_hac_extended` vẽ đường TCP, khoảng cách đến cận J1 và mômen J4. `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl .venv/bin/python -m b601.render_hac_extended` phát lại vết benchmark. Đã xác minh SHA-256, RMSE, mômen và đủ 1.346 khung khi giải mã video. Báo cáo mở rộng biên dịch sạch và kiểm tra hiển thị. [Đồ thị](../artifacts/hac_extended/boundaries.png), [log video](../artifacts/hac_extended/video/verification.log), [PDF](../artifacts/hac_extended/HAC_B601_RS_extended.pdf).

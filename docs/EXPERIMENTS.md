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

- Nguồn, môi trường và giả định trong [MODEL.md](simulation/MODEL.md). Lần cài bằng `python3 -m venv` mặc định thất bại vì thiếu `ensurepip`, launcher `virtualenv` cũng thiếu module. Phục hồi bằng `python3 -m venv --without-pip .venv` và `python3 -m pip --python .venv/bin/python install -r requirements.txt`.
- `rtk .venv/bin/python -m b601.audit`, seed 601, 200 cấu hình tĩnh. Thử truyền và bão hòa momen riêng. Thử tích phân qua quỹ đạo servo kiểm tra 2 s ở bước 0,5/1/2 ms, không tải. Không tuning.
- [Lần đầu](../archive/artifacts/model_audit_initial_contact.json) không đạt do 4 điểm tiếp xúc đế–khớp 1, mặc dù các chỉ số động học và tích phân đạt. Kiểm tra tiếp xúc tại HOME cho thấy chồng khoảng 10,4 mm ở mặt lắp cơ khí. Sau khi thêm loại trừ đúng cặp, [báo cáo](../artifacts/model_audit.json) đạt mọi ngưỡng và không có tiếp xúc ở cả ba bước. Chênh trọng lực tối đa 7,44×10⁻⁹ N·m, chênh quỹ đạo 1 ms so với 0,5 ms là 0,596 mrad.
- Kiểm tra IK thăm dò cho thấy đường từ `HOME + [0,-.15,.15,-.05,0,0]` với tịnh tiến `[0,.05,-.035]` m bị tự va chạm tại 0,931 s. Các đường benchmark được sàng lọc trước khi mô phỏng.

## M02a · Pilot cấu trúc phản hồi · 2026-11-27

- [Pilot đầu](../archive/artifacts/pilot_initial.json) dùng phản hồi HAC ở miền gia tốc, nhân qua ma trận khối lượng, và triệt damping theo vận tốc đo. Ca Cartesian tải 0,35 kg cho HAC RMSE TCP 184,66 mm và 50 tick lỗi. Ca bước pilot khác bị loại khi sàng lọc vì tham chiếu tự va chạm, trước khi chạy điều khiển.
- [Đổi sang momen phản hồi trực tiếp](../archive/artifacts/pilot_torque_feedback.json) và bù damping theo vận tốc đặt. Tải 0,35 kg còn khoảng 21,7 mm, không có tick lỗi, nhưng momen dao động tới 218,7 N·m/s RMS.
- [Pilot chốt miền](../archive/artifacts/pilot_final_domains.json) tăng miền tốc độ lỗi cho các trục nhạy. Cùng ca tải cho 21,93 mm, 37,9 N·m/s RMS và 0 tick lỗi. Trong ca chuyển đoạn tuning, RMS giảm từ 228,2 xuống 1,0 N·m/s. Những ca pilot không dùng làm tập kiểm thử độc lập.

## M02b · Kiểm thử giao diện và HAC tham chiếu · 2026-11-27

- `rtk .venv/bin/python -m pytest -q tests/test_upper_layer.py -k 'position or boundaries or invalid_motion or hal_state'`: 11 đạt, 3 bỏ theo bộ lọc. Chạy lại cùng kiểm thử tích hợp cho HAC trong suite `rtk .venv/bin/python -m pytest -q tests/test_hac.py tests/test_upper_layer.py`: 21 đạt. C++ biên dịch C++17 với `-Wall -Wextra -Werror`.
- Quỹ đạo khớp sáu chiều và đường TCP có định hướng cố định được thử đầu-cuối. Xác minh tay không bị tự va chạm trong các ca dương, từ chối IK ngoài miền, hết lệnh sau 80 ms, mẫu phản hồi cũ sau 12 ms, momen hữu hạn và kẹp trần/tốc độ đổi momen.

## M03 · Tìm kiếm ngoại tuyến · 2026-11-27

- Cấu hình và giới hạn chốt ở [HAC.md](simulation/HAC.md). `rtk .venv/bin/python -m b601.tune`. Seed 6711027, 36 ứng viên mỗi nhánh tuning, shortlist 5, cùng ca và giới hạn đối chứng. [Log](../archive/artifacts/tuning_run.log) và [lịch sử ứng viên](../artifacts/tuning.json).
- Điểm tập lựa chọn HAC gốc 0,656067, chỉ luật 0,491818, chỉ ngữ nghĩa 0,452682, kết hợp 0,432460. PD momen 0,378778 và servo vị trí 0,580432. Không dùng tập benchmark trong tìm kiếm. Hai hệ số Kp đối chứng đạt cận trên hộp tìm kiếm, nên kết luận giới hạn trong ngân sách này.

## M04 · Benchmark độc lập · 2026-11-27

- `rtk .venv/bin/python -m b601.benchmark`, seed 60401–60409. Quỹ đạo khớp, Cartesian, bước mượt, nhiễu đo, tải giả định, trễ 24 ms, xung momen và tổ hợp. Chu kỳ 4 ms, bước 1 ms, giữ cuối khoảng 750 ms. Giữ nguyên cấu hình và mã băm từ tập chọn.
- HAC kết hợp đạt 8/8 ca trong miền, RMSE khớp 0,005346 rad, TCP 7,573 mm trung bình theo ca. PD momen đạt 0,004553 rad và 6,296 mm. HAC kết hợp có RMS tốc độ đổi momen trung bình 22,82 N·m/s, riêng nhiễu đo 93,97 N·m/s. Ca tải 0,8 kg có 26,80% mẫu J3 vượt momen định mức.
- Ca quá tải 6 kg thất bại với TCP RMSE 626 mm, 21 tick có tiếp xúc, 150 tick vượt tốc độ. Quan sát 369 tick từ chối nối lại và 12,39% mẫu momen khớp chạm trần. [Báo cáo](simulation/BENCHMARK.md), [log](../archive/artifacts/benchmark_run.log), [vết](../artifacts/benchmark_traces.npz), [đồ thị](../artifacts/benchmark.png).
- Hai lần chạy `b601.demo --trajectory cartesian` chọn backend servo gốc rồi HAC kết hợp qua cùng giao diện. RMSE TCP 0,421 mm và 0,004 mm ở đúng đường danh nghĩa này. [Servo](../artifacts/baseline_demo/demo_position.json), [HAC](../artifacts/baseline_demo/demo_hac.json).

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
- [Pilot đầu](../archive/artifacts/adaptive/pilot.json) dùng bảng HAC gốc và bộ quan sát xung lượng 32 tick. Ca Cartesian 5 kg đạt 367,16 mm RMSE TCP, xuất hiện tiếp xúc sau khi mất bám J4. Độ nhạy theo tải khi bắt đầu thấp vì thành phần quán tính và trọng lực theo tải gần triệt tiêu trong chuyển động rơi ban đầu. Bỏ nhiễu hoặc trễ lệnh trong tái hiện vẫn mất bám.
- Giảm ngưỡng hồi quy chuẩn hóa từ 0,08 xuống 0,025, số mẫu tối thiểu từ 8 xuống 4, hằng số lọc từ 60 xuống 32 ms và nâng tốc độ đổi ước lượng tối đa từ 30 lên 80 kg/s. Cùng ca 5 kg về 14,98 mm, không có tiếp xúc, vào dải ±0,5 kg trong 0,112 s. Pilot mới đạt 23/23 ca tuning và chọn. Bốn ca đổi tải trên tập chọn đạt dải sau 0,128–0,140 s. [Thiết kế bộ quan sát](simulation/ADAPTIVE_HAC.md), [kết quả pilot đã sửa](../archive/artifacts/adaptive/pilot_revised.json).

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

- Nạp `rs_grasp_scene.xml` trực tiếp với MuJoCo 4.0.1, render qua EGL ở tư thế reset. Cả hai camera trả ảnh RGB 320 × 240 và depth hữu hạn, dương, có biến thiên. Phân đoạn của trình mô phỏng xác nhận khối xanh xuất hiện ở cả hai góc. Góc cổ tay có pixel depth xa tới 30,99 m, cần mặt nạ nền và giới hạn tầm đo khi xuất quan sát RGB-D. [Kết quả và mã băm nguồn](../artifacts/scene_preview/vla_scene_smoke.json).
- Xuất ảnh kiểm tra trực quan ở cùng tư thế reset qua EGL, với khung 640 × 480 cho mỗi góc nhìn. Bản đồ depth cổ tay dùng thang màu 0,08–0,60 m và tô xám điểm ngoài khoảng. [Ảnh kiểm tra](../artifacts/scene_preview/vla_scene_preview.png).
- Từ trạng thái reset, giữ sáu khớp bằng bù bias và PD tạm thời với Kp = 120, Kd = 6, dùng trần momen trong `b601.interface`. Kẹp nhận mục tiêu 25 rồi 3 mm mỗi ngón, mỗi pha 1 s ở bước mô phỏng 1 ms. PD kẹp dùng Kp = 500 N/m, Kd = 4 N·s/m và giới hạn lệnh ±8 N thử nghiệm. Hành trình cuối của khớp dẫn động lần lượt 24,98 và 3,02 mm, độ lệch tức thời lớn nhất giữa khớp dẫn động và hai ngón là 0,131 mm. Kẹp không tải, thử tại một tư thế.
- `rtk .venv/bin/python -m pytest -q tests/test_upper_layer.py` đạt 14 ca trên mô hình kiểm thử tầng trên hiện có. Chưa kiểm tra khả năng giữ và thả vật, replay rollout hoặc huấn luyện policy trong scene gắp.

## Bảng điều khiển desktop và MoveIt · 2026-11-27

- Kiểm tra GUI bằng thao tác đặt J1 = 8° và kẹp = 25 mm mỗi ngón. Phản hồi J1 là 0,139628 rad, khớp dẫn kẹp là 25,0002 mm. Đổi được ảnh sang camera D405. Demo servo vị trí chạy từ nút bấm đạt TCP RMSE 0,421 mm và có vết NPZ. [Nhật ký demo](../archive/artifacts/desktop/demo-1795798301566728135.log).
- Build ROS 2 Jazzy lần đầu thiếu hai phụ thuộc nội bộ của workspace Seeed. Đổi sang build theo cây phụ thuộc của `rebotarm_moveit_config`; build thành công bốn package. [Lần đầu](../archive/artifacts/desktop/ros-build.log), [build đạt](../archive/artifacts/desktop/ros-build-final.log).
- MoveIt ban đầu từ chối trạng thái J2 đo nằm thấp hơn cận dưới khoảng 11 µrad. Phiên ROS chuyển tư thế khởi tạo vào trong cận 0,02 rad. Lần chạy kế tiếp thực thi quỹ đạo tay thành công nhưng action kẹp trả `numpy.bool_`, bị hàm chuyển đổi của ROS từ chối. Chuẩn hóa kết quả kẹp về `bool` của Python. [Lỗi cận J2](../archive/artifacts/desktop/ros-plan-execute.log), [lỗi phản hồi kẹp](../archive/artifacts/desktop/ros-rviz-final.log).
- Mở GUI và bấm nút MoveIt/RViz trong kiểm thử. Gọi action `MoveGroup` với thực thi bật, MoveIt báo hoàn tất; J1 từ gần 0 tới −0,12002 rad. Action kẹp 25 mm báo đạt và trạng thái hai ngón đều khoảng 24,01 mm tại thời điểm ghi. Nút Dừng đóng container. [Kết quả](../artifacts/desktop/ros-e2e.log), [nhật ký ROS](../archive/artifacts/desktop/ros-1795798549128944927.log), [mã kiểm tra](../ros2/smoke.py).

## Kiểm tra co giãn GUI, ghi CSV và đồ thị · 2026-11-28

- Thử bằng các widget Tk thực ở cửa sổ 780 × 540 và 1380 × 860. Ảnh hiển thị tương ứng 411 × 308 và 840 × 630, giữ tỷ lệ 4:3. Chọn được J1 hoặc cả sáu khớp, đồng thời kiểm tra các đường góc tham chiếu và mômen lấy dữ liệu từ đúng nguồn đã chọn.
- Đặt J1 = 12° và kẹp = 25 mm trong MuJoCo cục bộ. CSV có 53 dòng mẫu cách đều 0,020 s và không thêm dòng khi tạm dừng. Mẫu cuối J1 = 0,20944 rad và kẹp = 24,981 mm. Đặt lại hoàn tất tệp đang ghi trước khi reset đồng hồ. [CSV trực tiếp](../artifacts/desktop/telemetry-ui-check.csv), [CSV trước khi reset](../archive/artifacts/desktop/telemetry-reset-check.csv).
- Chạy demo TCP từ nút bấm và xuất 531 mẫu. Đối chiếu cột mômen actuator với vết NPZ và kiểm tra đồ thị. `rtk .venv/bin/python -m pytest -q` đạt 33 ca. [CSV demo](../artifacts/desktop/demo-ui-check.csv), [đồ thị demo](../artifacts/desktop/telemetry-plots-check.png).

## Đồng bộ app, RViz và MuJoCo · 2026-11-28

- Trạng thái bắt đầu từ app với J1 gần 5° và khối xanh dịch 10 mm, sau đó mở MoveIt/RViz. Cả J1, vị trí khối xanh và thời gian được giữ qua lần chuyển. Action MoveIt thành công, app thấy J1 −0,03290 rad và phản hồi ROS của cùng động tác là −0,03299 rad. Lệnh ngược từ app đặt J1 = 9° và kẹp = 16 mm, sau đó dừng mô phỏng. J1 đọc từ app và ROS cùng bằng 0,15830136 rad, marker khối xanh trùng với vị trí MuJoCo. [Kết quả](../artifacts/desktop/shared-rviz-check.json), [log phiên](../archive/artifacts/desktop/ros-1795800234914200742.log).
- Lần thử đầu xác minh action nhưng bộ kiểm tra lấy sai định dạng `ros2 topic echo --field`. Chuyển sang đọc `JointState` bằng `rclpy`. Lần thử sau phát hiện gói trạng thái xác nhận tạm dừng tạo khoảng CSV 12 ms. Tách gói xác nhận trạng thái khỏi mẫu sau mỗi năm chu kỳ động lực học, ghi được 179 mẫu cách đều 0,020 s. Đặt lại khởi động timeline mới và nút Dừng đóng phiên Docker. [Log lần đầu](../archive/artifacts/desktop/ros-1795800013286154145.log), [CSV đạt](../artifacts/desktop/shared-rviz-telemetry.csv).
- Kiểm thử hồi quy đồng bộ góc khớp, vật, momen và lệnh qua socket, đóng kết nối và dọn thư mục tạm. `rtk .venv/bin/python -m pytest -q` đạt 34 ca. [Kiểm thử snapshot](../tests/test_sim_link.py).

## So sánh phản hồi HAC, PID và Mamdani · 2026-11-28

- Dùng PID song song với tích phân mômen, chống windup khi yêu cầu chạm trần hoặc slew và trạng thái khởi tạo bằng 0. Nhánh PID truyền thống dùng phản hồi P+I+D. Nhánh PID bù tải thêm cùng mômen danh nghĩa và phần tải ước lượng của HAC. Mamdani gồm sáu bảng 7×7, hàm thuộc tam giác, toán tử min–max, giải mờ trọng tâm. Các mặt Mamdani dùng cùng miền vật lý như HAC và được tuning trực tiếp nhãn luật. [Mamdani và Assilian, 1975](https://doi.org/10.1016/S0020-7373%2875%2980002-2).
- Giữ seed, quỹ đạo, mô hình, trần mômen, slew và chu kỳ 4 ms của benchmark 0–5 kg. Mỗi nhánh mới tuning 96 ứng viên trên 7 ca và xếp lại 5 ứng viên trên 16 ca chọn. Cùng hàm điểm và ngân sách như HAC. Benchmark sẽ chạy 22 ca đánh giá và ca âm HOME ở 5 kg sau khi khóa đối chứng. [Mã chạy](../b601/feedback_benchmark.py), [log tuning](../archive/artifacts/feedback_compare/tuning.log).
- `rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py` đạt 32 ca. Có kiểm thử đối chiếu trọng tâm Mamdani giải tích với tích phân số, phản đối xứng và điểm trung hòa, và PID tích phân được khi đủ dự phòng, dừng tăng khi bão hòa. [Log](../artifacts/feedback_compare/tests.log).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.feedback_benchmark tune --workers 8`. Lần chạy gián đoạn sau khi đã lưu đủ 96 ứng viên của từng nhánh. Chạy lại từ checkpoint: giữ các lượt chọn đã xong, thực thi shortlist còn thiếu của Mamdani có bù tải, khóa cấu hình. Điểm lựa chọn PID thuần 0,518746, PID có bù tải 0,200763, Mamdani danh nghĩa 22,461701 và Mamdani có bù tải 0,257864. [Log tuning](../archive/artifacts/feedback_compare/tuning.log), [cấu hình](../artifacts/feedback_compare/locked.json).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.feedback_benchmark benchmark`. PID thuần 22/22, RMSE TCP trung bình ca có tải 4,104 mm. Mamdani danh nghĩa 14/22 và 193,389 mm, HAC sáu bảng danh nghĩa 16/22 và 139,276 mm. Hai nhánh danh nghĩa có bù động lực học tay rỗng. PID thuần gửi P+I+D, với tham chiếu slew ở tick đầu theo cùng cơ chế bảo vệ của các nhánh.
- Khi chạy chung feedforward và bộ ước lượng tải, cả bốn nhánh đều đạt 22/22, vào dải ±0,5 kg ở cả bốn lần đổi tải trong tối đa 0,140 s. TCP RMSE trung bình ở 19 ca có tải lần lượt là 1,207 mm với PID, 1,811 mm với Mamdani, 1,734 mm với HAC sáu bảng, và 2,303 mm với HAC 18 bảng. RMS tốc độ đổi mômen trung bình ở 22 ca lần lượt là 31,91, 42,95, 25,61 và 23,60 N·m/s. Bản HAC sáu bảng đánh đổi sai số bám lấy mômen biến thiên ít hơn PID trong benchmark này.
- Cả bảy nhánh thất bại ở HOME 5 kg, có tự tiếp xúc trong ca âm. Chạy PID có bù tải ở 5 kg có ca một khớp vượt định mức đến 3,980 s. P99 thời gian cập nhật lớn nhất tính theo ca vượt 4 ms trên máy chạy benchmark, nên các số liệu chỉ chứng minh bước thời gian mô phỏng 4 ms. Vết NPZ xác minh RMSE của 161 lượt, không có vi phạm trần và tốc độ đổi mômen actuator. [Benchmark và lỗi từng ca](../artifacts/feedback_compare/benchmark.json), [tín hiệu gốc](../archive/artifacts/feedback_compare/traces.npz), [đồ thị](../artifacts/feedback_compare/comparison.png).

## Truy nguyên chênh lệch độ bám HAC và PID · 2026-11-28

- Tính độ dốc phản hồi HAC sáu bảng tại trung hòa từ hai luật trục kề `(W,W)` và miền vật lý đã khóa. Tất cả mẫu tracking của HAC trong 22 ca nằm trong bốn ô kề trung tâm, sau khi tái tạo nhiễu đo và căn trễ tham chiếu. Độ dốc theo sai số góc ở J3/J4 của PID là 208,27/112,81 N·m/rad và của HAC là 131,16/71,05 N·m/rad.
- Chạy chẩn đoán lại ba ca cố định 5 kg và bốn ca chuyển tải, giữ nguyên ước lượng, bù tải, điều kiện thử và hệ số đã khóa. TCP RMSE trung bình là 1,968 mm với PID, 1,855 mm khi đặt Ki = 0, và 2,710 mm khi tiếp tục thay P/D bằng độ dốc tại trung hòa của HAC. HAC gốc trên cùng bảy ca đạt 2,864 mm. Cả ba cấu hình chẩn đoán hoàn thành các ca. Thay P/D trong phép thử này làm tái hiện phần lớn chênh lệch, còn tích phân của cấu hình PID khóa không giải thích lợi thế quan sát ở bảy ca. Kết quả phục vụ giải thích benchmark hiện có. [Phép thử và hệ số từng khớp](../artifacts/feedback_compare/diagnostic.json).

## Tuning lại sáu mặt luật HAC · 2026-11-28

- Giữ bảng 7×7 cho từng khớp. Hai trục vào mỗi khớp có trọng số gia tử `α ∈ [0,15; 0,75]`. Nút đưa vào nội suy là `[−1, −α(2−α), −α, 0, α, α(2−α), 1]`. Mốc chuẩn hóa, miền vật lý, giới hạn actuator, ngữ nghĩa đầu ra và bù tải từ pha trước. Mục tiêu chính là giảm sai số TCP, kèm chi phí RMS tốc độ đổi mômen. Chọn cấu hình đạt 16/16 ca và bốn chuyển tải trên tập lựa chọn, với RMS tốc độ đổi mômen trung bình tối đa 116% của HAC cũ trên tập này.
- `rtk .venv/bin/python -m b601.hac_refine preflight`. Đã sàng lọc IK, tự tiếp xúc, giới hạn chuyển động và momen tham chiếu cho 22 quỹ đạo chưa dùng trong benchmark cũ, seed 671450–671471. Dự phòng momen tham chiếu nhỏ nhất 16,37% và HOME 5 kg bị loại. Lần tuning đầu gián đoạn trước khi ghi batch đầu; đã đối chiếu hash sàng lọc với nguồn và chạy lại. [Sàng lọc](../artifacts/hac_refine/preflight.json), [kiểm thử luật](../artifacts/hac_refine/focused_tests.log).
- Pilot sau khi khởi động lại lưu 80 ứng viên. Điểm phụ thuộc chủ yếu RMSE đưa các ứng viên hàng đầu vào vùng khoảng 43–49 N·m/s trên tập tuning, cao hơn HAC gốc 30,85 N·m/s. Dừng lượt pilot trước khi chạy tập đánh giá để đưa ngưỡng vào cả bước tìm kiếm. Lượt mới thêm chi phí 0,10 mm tương đương cho mỗi N·m/s vượt 116% giá trị HAC gốc ở tập tuning, vẫn giữ ngưỡng lựa chọn độc lập với tuning. [Tìm kiếm pilot](../archive/artifacts/hac_refine/pilot_tuning.log), [ứng viên pilot](../archive/artifacts/hac_refine/pilot_checkpoint.json).
- Lượt 96 ứng viên khép với 11 cấu hình xếp lại trên tập lựa chọn, gồm HAC cũ. HAC cũ đạt 1,746 mm và 27,57 N·m/s. Ứng viên có sai số nhỏ nhất đạt 1,058 mm và 33,70 N·m/s, ứng viên gần ngưỡng nhất đạt 1,153 mm và 32,07 N·m/s. Ngưỡng đã đặt là 31,98 N·m/s. Mở thêm lượt cục bộ, giảm độ dốc phản hồi qua co giãn hai bộ trọng số đầu vào. Chạy lại các phương án cục bộ trên tập tuning và lựa chọn. Tập đánh giá chưa phát sinh kết quả. [Lựa chọn ban đầu](../archive/artifacts/hac_refine/selection_initial.json), [log lượt cục bộ](../archive/artifacts/hac_refine/balance.log).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.hac_refine_balance --workers 8`. Từ các ứng viên bám sát hoặc gần ngưỡng nhất, sinh 22 biến thể tăng trọng số gia tử trên trục vào theo các hệ số cố định đã lưu trong mã. Chọn biến thể 3 từ ứng viên 80, RMSE 1,099 mm và tốc độ đổi mômen 31,81 N·m/s trên tập lựa chọn, đạt 16/16 và 4/4 chuyển tải. So với cấu hình cũ có hai ô luật thay đổi. Độ dốc momen theo sai số góc tại trung hòa tăng từ 131,16 lên 221,01 N·m/rad ở J3 và từ 71,04 lên 161,31 N·m/rad ở J4. [Checkpoint](../artifacts/hac_refine/balance_checkpoint.json), [cấu hình khóa](../artifacts/hac_refine/locked.json).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.hac_refine benchmark`, sau đó `rtk .venv/bin/python -m b601.hac_refine_plot`. Cùng quỹ đạo, giới hạn, tín hiệu nhiễu và bộ quan sát tải. Cả HAC cũ, HAC mới và PID có bù tải đều đạt 22/22. Trên 19 ca có tải, RMSE TCP lần lượt 1,752 / 1,192 / 1,297 mm. RMS tốc độ đổi mômen trên đủ 22 ca lần lượt 24,81 / 28,64 / 30,89 N·m/s. Trung bình riêng bốn ca đổi tải, RMSE lần lượt 3,255 / 1,884 / 2,199 mm. HAC mới vào dải ±0,5 kg sau tối đa 0,140 s.
- Ba ca tải cố định 5 kg theo thứ tự khớp nhiều đoạn, Cartesian và bước mượt cho HAC mới 1,362 / 1,700 / 2,618 mm và PID 1,299 / 1,553 / 2,288 mm. HAC mới không vi phạm trần và slew, nhưng J4 vượt momen định mức 4,048 s trong ca khớp 5 kg. Ca âm HOME 5 kg có tự tiếp xúc cả ba cấu hình. Đối chiếu 69 vết qua hash và tính lại RMSE. [Benchmark](../artifacts/hac_refine/benchmark.json), [vết](../archive/artifacts/hac_refine/traces.npz), [đồ thị](../artifacts/hac_refine/comparison.png).
- `rtk .venv/bin/python -m b601.demo --backend hac-refined --trajectory cartesian --payload 5` đạt RMSE TCP 1,700 mm với cấu hình khóa. Kiểm thử mô phỏng `rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py` đạt 34 ca. [Kết quả demo](../artifacts/hac_refine/demo_cartesian_5kg.json), [log kiểm thử](../artifacts/hac_refine/tests.log).

## Tối ưu bằng tìm kiếm tọa độ và Differential Evolution · 2026-11-28

- Hai nhánh xuất phát từ HAC sáu bảng đã khóa ở mốc trước, cùng 64 ứng viên gồm một cấu hình gốc. Không gian tìm kiếm gồm 12 trọng số gia tử trục vào và sáu chỉ số rời rạc cho mẫu luật trung tâm. Mỗi ô trung tâm được đổi tối đa một bậc, với ô phản đối xứng đi kèm. Từng mẫu được kiểm tra đơn điệu, dấu, trung hòa và bước nhãn. Số mẫu hợp lệ theo J1–J6 là 12, 8, 16, 12, 12, 12. DE/rand/1/bin dùng quần thể 16, hệ số vi sai 0,65, xác suất lai 0,66. Tìm kiếm tọa độ thử lân cận của các ứng viên tốt theo từng trục hoặc từng cặp bảng con của một khớp, với bước trọng số giảm theo ngân sách. [Bài báo DE của Storn và Price](https://doi.org/10.1023/A:1008202821328).
- Hàm mục tiêu dùng 62% RMSE TCP trung bình ca có tải và 38% RMSE ba ca cố định 5 kg, với phạt lỗi và tốc độ đổi mômen. Trên tập chọn ưu tiên hoàn thành ca, budget tốc độ đổi mômen tối đa 110% của HAC gốc, rồi cải thiện cả hai RMSE. Khóa ứng viên trước khi chạy benchmark. Seed tối ưu 671608.
- `rtk .venv/bin/python -m b601.hac_optimize preflight` sàng lọc các seed 671500–671507, 671520–671531 và 671540–671561 theo thứ tự tuning, chọn và độc lập. Lần đầu bốn ca 5 kg có J2 vượt 85% trần danh nghĩa. Chỉnh q2 thêm 0,027 rad, q3 bớt 0,038 rad tại điểm đầu của bốn ca theo sàng lọc, rồi thử lại. Cả 42 ca dương qua sàng lọc, HOME 5 kg bị loại. Các ca độc lập chỉ dùng tham chiếu và động lực học nghịch ở bước này. [Lần đầu](../archive/artifacts/hac_optimize/preflight_initial.json), [sau sửa](../artifacts/hac_optimize/preflight.json).
- `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.hac_optimize tune --workers 8`. Cả hai nhánh có 64 ứng viên khác nhau, shortlist 6 và cấu hình gốc trên cùng 12 ca chọn. Chọn DE ứng viên 61. RMSE ca có tải / ba ca 5 kg trên tập chọn lần lượt là 1,495 / 1,761 mm của HAC trước tối ưu, 1,374 / 1,640 mm của tìm kiếm tọa độ, và 1,308 / 1,566 mm của DE. DE sửa hai ô đối xứng J4, `(W,N) VN→N` và `(W,P) VP→P`, kèm các trọng số đầu vào. Tìm kiếm tọa độ sửa 18 ô tại J1, J5, J6. [Log và seed](../artifacts/hac_optimize/tuning.log), [cấu hình khóa](../artifacts/hac_optimize/locked.json).
- `rtk .venv/bin/python -m b601.hac_optimize benchmark` và `rtk .venv/bin/python -m b601.hac_optimize_plot`. HAC trước tối ưu, tọa độ, DE và PID có bù tải đều đạt 22/22. RMSE ca có tải lần lượt là 1,264 / 1,205 / 1,174 / 1,296 mm. Ba ca cố định 5 kg đạt trung bình 1,724 / 1,584 / 1,513 / 1,678 mm. RMS tốc độ đổi mômen trên 22 ca là 28,90 / 27,66 / 28,07 / 31,55 N·m/s.
- DE đủ bốn chuyển tải và có thời gian vào dải ±0,5 kg tối đa 0,136 s. Ca Cartesian 5 kg đạt 1,258 mm RMSE và J4 vượt mômen định mức 3,768 s. HOME 5 kg có tự tiếp xúc ở cả bốn cấu hình khi cố chạy ca âm. Tính lại RMSE, trần momen và slew actuator từ 92 vết NPZ. `rtk .venv/bin/python -m b601.demo --backend hac-optimized --trajectory cartesian --payload 5` tái hiện 1,258 mm. [Vết](../artifacts/hac_optimize/traces.npz), [benchmark](../artifacts/hac_optimize/benchmark.json), [đồ thị](../artifacts/hac_optimize/comparison.png), [demo](../artifacts/hac_optimize/demo_cartesian_5kg.json).

## Báo cáo và ghi hình bốn quỹ đạo · 2026-11-28

- `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl .venv/bin/python -m b601.render_hac_report`. Lần chạy dùng bộ FFmpeg thực thi từ gói `imageio-ffmpeg` trong thư mục tạm vì máy thiếu lệnh `ffmpeg` hệ thống. Tái chạy cấu hình DE ứng viên 61 từ hash đã khóa. So với vết benchmark, đối chiếu thời gian, vị trí, TCP đo/đặt, tải thật, tải ước lượng và RMSE. Bốn ca có RMSE lần lượt 1,153373, 1,257535, 2,127086 và 1,988106 mm.
- Cả ba camera dùng cùng mẫu thời gian. Sàn, ánh sáng và cầu tải chỉ dùng để minh họa hình ảnh, vật lý mô phỏng chạy trên plant gốc. Preview đầu nền tối, sau đó thêm ánh sáng và sàn hiển thị. Kiểm tra trực quan video cuối và giải mã các tệp H.264 kích thước 1504 × 960, 24 fps, tổng 557 khung. [Log ghi hình](../artifacts/hac_report/video/render.log), [kiểm tra giải mã](../artifacts/hac_report/video/verification.log), [manifest](../artifacts/hac_report/video/manifest.json).
- `rtk .venv/bin/python -m b601.prepare_hac_report` sinh bảng LaTeX và đồ thị đổi tải trực tiếp từ benchmark và manifest. `rtk latexmk -gg -lualatex -interaction=nonstopmode -halt-on-error main.tex` tại thư mục nguồn biên dịch sạch bản 13 trang. Kiểm tra hiển thị và trích văn bản, sửa độ rộng bảng và ký tự ở lượt nháp. [PDF](../artifacts/hac_report/HAC_B601_RS.pdf), [nguồn và hình](../artifacts/hac_report/HAC_B601_RS_LaTeX.zip).

## HAC DE trên ba quỹ đạo dài · 2026-11-28

- `rtk .venv/bin/python -m b601.hac_extended benchmark`. Seed 671701–671703, giữ cấu hình DE, nhiễu, trễ 16 ms và giới hạn actuator. Tham chiếu số 8 không gian tạo bằng 161 nút IK, đối chiếu spline trên 801 điểm với sai số Cartesian tối đa cho phép 0,1 mm. Hai quỹ đạo còn lại dùng bảy đoạn bậc năm. Lần đầu ca quét chạm link3–link5, quỹ đạo nặng yêu cầu 106,8% trần. Giảm góc cổ tay ca quét và co biên J2–J5 của ca nặng còn 36% quanh tư thế đầu. Biên quay đế và cổ tay cuối ca nặng được bảo toàn. Trần momen nghịch động lực học sau sửa 83,3%, 66,5% và 82,2%. [Lần sàng lọc đầu](../archive/artifacts/hac_extended/preflight_initial.log), [sàng lọc sau sửa](../artifacts/hac_extended/preflight.json).
- Số 8 tải 0,75 kg, 18,00 s chuyển động đặt, tầm ngang 0,699 m, TCP đi 2,419 m và RMSE 2,791 mm. Ca quét tải 1,25 kg, 17,20 s, TCP đi 5,584 m, J1 cách cận 0,120 rad và RMSE 6,163 mm. Ca đổi tải 2,5 lên 5 kg, 17,05 s, RMSE 0,775 mm và J4 đạt đỉnh 7,07 N·m. Tải đổi ở 6,60 s, bộ ước lượng vào dải ±0,5 kg sau 0,136 s. Cả ba ca có 0 tick tự tiếp xúc và không vi phạm trần actuator hoặc slew. J2 vượt định mức 19,216 s ở ca số 8, J3 vượt 18,404 s ở ca quét và J4 vượt 8,436 s ở ca đổi tải. [Vết](../artifacts/hac_extended/traces.npz), [kết quả](../artifacts/hac_extended/benchmark.json).
- `rtk .venv/bin/python -m b601.plot_hac_extended` vẽ đường TCP, khoảng cách đến cận J1 và mômen J4. `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl .venv/bin/python -m b601.render_hac_extended` phát lại vết benchmark. Đã xác minh SHA-256, RMSE, mômen và đủ 1.346 khung khi giải mã video. Báo cáo mở rộng biên dịch sạch và kiểm tra hiển thị. [Đồ thị](../artifacts/hac_extended/boundaries.png), [log video](../artifacts/hac_extended/video/verification.log), [PDF](../artifacts/hac_extended/HAC_B601_RS_extended.pdf).

## Bản đồ tải–tầm với và số 8 trong ngân sách mômen · 2026-11-28

- Tính lại mômen trọng lực trên các tham chiếu cũ tại chu kỳ 4 ms. Đỉnh số 8 là 16,65 N·m tại J2, đỉnh đoạn quét 1,25 kg là 13,05 N·m tại J2, đỉnh đoạn đổi lên 5 kg là 6,54 N·m tại J4. Các đỉnh lần lượt là 151,4%, 118,7% và 130,8% định mức ngay khi vận tốc bằng 0. Giảm tốc đơn thuần không giải quyết phần trọng lực. Ngân sách so sánh theo J1–J6 là `[11, 11, 11, 5, 5, 5]` N·m. [Kiểm tra ba đường cũ](../artifacts/torque_workspace/verification.json).
- Lấy 49.152 mẫu Sobol từ hai miền tư thế với J1 bằng 0. Loại 10.213 mẫu tự tiếp xúc và 5.745 mẫu ngoài miền bản đồ. Với 33.194 mẫu còn lại, tính mômen giữ tĩnh theo tải gắn tại điểm tải của mô hình HAC. Giá trị xa nhất quan sát được của từng mức 0,75 / 1,25 / 2,5 / 5 kg là 0,555 / 0,498 / 0,355 / 0,275 m. Mỗi ô màu dùng tư thế có mômen chuẩn hóa thấp nhất đã gặp tại ô đó. Hướng công cụ có thể khác giữa ô và giữa tải. Kết quả lấy mẫu chưa bao hàm ràng buộc hướng cụ thể, bàn thao tác, gia tốc hoặc nhiệt. [Mã](../b601/torque_workspace.py), [dữ liệu](../artifacts/torque_workspace/workspace.npz), [bản đồ](../artifacts/torque_workspace/workspace.png).
- Chọn đường số 8 xa nhất trong các ứng viên đã thử đáp ứng toàn bộ kiểm tra, giữ 18 s cùng biên độ và HAC DE khóa. TCP thực đi 1,878 m, tầm ngang 0,533 m, RMSE 2,102 mm, mômen đỉnh 98,0% định mức, 0 tick vượt định mức hoặc tự tiếp xúc. Đường cũ có tầm ngang 0,699 m, RMSE 2,791 mm và đỉnh 156,7%. Video đường mới có 463 khung ở 24 fps, gồm các đoạn giữ đầu và cuối. [Tìm kiếm](../artifacts/torque_workspace/search.json), [vết](../artifacts/torque_workspace/figure_eight.npz), [benchmark](../artifacts/torque_workspace/benchmark.json), [đồ thị](../artifacts/torque_workspace/figure_eight.png), [video](../artifacts/torque_workspace/so_8_trong_ngan_sach_momen.mp4).

## Gắp–đặt MoveIt/MuJoCo với servo góc và HAC DE · 2026-11-28

- Dùng scene có kẹp đóng mở và vật tự do 50 g. Tâm khối ban đầu `(0,34, 0,06, 0,119)` m và tâm vùng đích `(0,49, 0)` m, vùng đích rộng 80 × 80 mm. Thử IK hướng thẳng xuống ở điểm tiếp cận và đích không hội tụ trong giới hạn đặt. Chọn hướng dụng cụ chúi 35° và hạ thẳng đứng, độ nâng đặt 80 mm. Thử tĩnh trước khi lập kế hoạch xác nhận hai ngón tiếp xúc và vật nâng được. Tọa độ đầu vào lấy từ scene, khép kẹp với trần lực mô hình 8 N. [Mã và tham số](../b601/pick_place_study.py), [yêu cầu lập kế hoạch](../artifacts/torque_workspace/grasp_request.json).
- Hai đoạn plan-only dùng MoveIt Jazzy và OMPL RRTConnect. Đưa bàn, khối đỏ, khối xanh và trụ vàng vào planning scene. Kiểm tra âm bằng hộp 200 mm ở TCP trả về va chạm với ba link kẹp. Với đoạn chuyển, khối xanh là vật va chạm gắn tại TCP và chỉ cho phép tiếp xúc với link kẹp đã khai báo. Lượt đầu dịch chuyển vật từ world sang attached bằng hai thao tác trong cùng diff bị từ chối vì thao tác gắn đã bỏ khối khỏi world. Bỏ lệnh xóa trùng, xác nhận lại world và attached bằng dịch vụ rồi lập thành công hai đoạn 23 và 31 điểm. [Mã ROS](../ros2/pick_place_plan.py), [lỗi lần đầu](../archive/artifacts/torque_workspace/moveit_attempt1.log), [kết quả dịch vụ và action](../artifacts/torque_workspace/moveit_plans.json), [log MoveIt](../artifacts/torque_workspace/moveit_server.log).
- `rtk .venv/bin/python -m b601.pick_place_study benchmark` chạy mỗi backend một lượt trên cùng tham chiếu 4 ms, không thêm nhiễu hay trễ. Nội suy và giãn thời gian hai đoạn MoveIt, nối với các đoạn thẳng đứng từ IK. Hai lượt không có cặp tiếp xúc bất ngờ ở các mẫu đo và có 1.863 mẫu hai ngón cùng tiếp xúc trong mỗi lượt. Trong pha chuyển, độ nâng nhỏ nhất là 76,62 mm với servo góc và 79,67 mm với HAC DE. Chấm theo toàn bộ hình chiếu của khối trong vùng đích, sai lệch tâm lần lượt 1,926 và 0,509 mm. Đỉnh mômen sáu khớp tương ứng 69,26% và 68,97% định mức. Cả hai đạt kiểm tra slew. [Vết](../artifacts/torque_workspace/pick_place.npz), [kết quả](../artifacts/torque_workspace/pick_place.json).
- Vẽ đồ thị từ vết và ghi lại snapshot vật lý với góc toàn cảnh và camera trên cao. Đọc lại hash, tính lại kết quả từ vết, phục hồi tư thế vật cuối và xác minh hai video H.264 1504 × 960 ở 24 fps. `rtk .venv/bin/python -m pytest -q --ignore=tests/test_can_audit.py` đạt 36 ca. Các kết quả phản ánh một kịch bản MuJoCo với vị trí vật biết trước và khối 50 g. [Video đối chiếu](../artifacts/torque_workspace/gap_dat_servo_va_hac.mp4), [đồ thị](../artifacts/torque_workspace/pick_place.png), [kiểm chứng](../artifacts/torque_workspace/verification.json).

## Kiểm tra sau khi dọn dữ liệu · 2026-11-28

- Chuyển 66 tệp với tổng dung lượng 129,43 MiB vào `archive/artifacts/` và đối chiếu từng tệp bằng `rtk sha256sum --check --quiet archive/SHA256SUMS`. Bỏ tệp biên dịch LaTeX trung gian sau khi xác nhận hai PDF trùng mã băm với bản phát hành. Tệp khóa chạy rỗng và các log desktop có timestamp được bỏ qua trong Git khi phát sinh lại. [Danh sách mã băm](../archive/SHA256SUMS).
- Chạy `b601.adaptive_report`, `b601.feedback_plot` và `b601.hac_refine_plot` khi các vết cũ chỉ có trong kho lưu trữ. Kiểm tra đủ 115 ca của adaptive report và các tệp sinh lại trùng byte với tệp ban đầu. Demo HAC DE Cartesian 5 kg đạt 1,257535 mm. Các bản ZIP LaTeX, mã băm hai video gần nhất và kết quả của số 8 và gắp–đặt đều qua đối chiếu. Bộ kiểm thử mô phỏng đạt 36 ca.

## Chuẩn bị Giai đoạn A nối robot thật (B601-RS + CANable) · 2026-11-28

- Mục tiêu: xây dựng lõi C++17 thời gian thực cho HAC DE + bộ quan sát tải, tách động lực học Pinocchio khỏi MuJoCo, triển khai codec RobStride CAN 2.0, SocketCAN chỉ đọc và công cụ chẩn đoán/shadow replay cho B601-RS + CANable; hoàn toàn ngoại tuyến, không phát lệnh CAN.
- Lần biên dịch đầu giữ thay đổi trong `native/hac.cpp` làm `tests/test_hac_optimize.py` báo lệch mã băm vì `b601/tune.py` (`FROZEN_FILES`) khóa SHA-256 của `native/hac.cpp`. Đã khôi phục `native/hac.cpp` về bản khóa gốc và tách phần RT mới sang `native/hac_rt.cpp` (`artifacts/libb601_hac_rt.so`). Ngoài ra sửa lỗi vectơ 6 chiều cho `dqd` trong `tests/test_native_rt.py`.
- `rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/hac.cpp -o artifacts/libb601_hac.so && rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/hac_rt.cpp -o artifacts/libb601_hac_rt.so`: biên dịch sạch 0 cảnh báo.
- Đối chiếu parity: `NativeRefinedHac` (C++17) vs `RefinedBank` (Python) trên 1.000 mẫu đạt sai khác tối đa `0,000e+00 N·m`; `NativePayloadObserver` khớp `PayloadObserver` trong `< 1e-12` qua 45 bước có đổi tải. `PinocchioDynamics` (dùng `SIM_DAMPING`) vs `MuJoCoDynamics` trên 200 tư thế ngẫu nhiên đạt sai khác tối đa `3,000e-09 kg·m²` và `1,002e-08 N·m` ở 0 kg; `4,798e-09 kg·m²` và `2,186e-08 N·m` ở 1 kg.
- `rtk .venv/bin/python -m pytest -q`: đạt **55/55 ca** trong 5,75 s (bao gồm `test_can_audit.py`, `test_native_rt.py`, `test_robstride_can.py`, `test_hw_safety.py`).
- `rtk .venv/bin/python -m b601.hw_probe rt-benchmark --ticks 2000 --out artifacts/hardware/rt_benchmark.json`: 2.000 chu kỳ `ArmLoop(PinocchioDynamics, NativeRefinedHac)` trên CPU đạt `p50 = 128,91 µs`, `p95 = 170,87 µs`, `p99 = 202,65 µs`, `max = 338,44 µs`, `mean = 134,06 µs` so với chu kỳ `4.000 µs`.
- `rtk .venv/bin/python -m b601.hw_probe check-iface`: chưa thấy `can*` hay `/dev/ttyACM*` đang cắm trên máy. Chờ Giai đoạn B với phần cứng thật để đo ma sát nhớt, tải bus CAN thực tế, dấu/zero khớp và ứng xử firmware. [Báo cáo RT](../artifacts/hardware/rt_benchmark.json), [cấu hình mặc định](../configs/b601_rs_bringup.json), [tài liệu phần cứng](HARDWARE.md).

## Lớp camera thật D405 + D435i và hiệu chuẩn tay–mắt · 2026-11-28

- Mục tiêu: chuẩn bị HAL đọc đồng thời D405 (cổ tay) và D435i (toàn cảnh) dùng `librealsense2` 2.56.5 của hệ thống, chiếu ngược point cloud, đồng bộ timestamp với CAN (`CLOCK_MONOTONIC`) và giải hiệu chuẩn tay–mắt qua Pinocchio FK.
- `rtk proxy git checkout -- native/hac.cpp && rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/hac.cpp -o artifacts/libb601_hac.so && rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/realsense_bridge.cpp -o artifacts/libb601_realsense.so -lrealsense2`: biên dịch sạch 0 cảnh báo.
- `rtk .venv/bin/python -m pytest -q`: đạt **60/60 ca** trong 6,88 s (bao gồm `tests/test_hac_optimize.py` và 5 ca mới trong `tests/test_hw_cameras.py`).
- Kiểm chứng giải thuật hiệu chuẩn tay–mắt trên 14 tư thế FK Pinocchio 6 DOF: `eye_in_hand` đạt `1,87e-14 mm / 9,47e-15°` (không nhiễu) và `0,202 mm / 0,084°` (nhiễu chuẩn `0,5 mm / 0,2°`); `eye_to_hand` đạt `4,81e-13 mm / 1,40e-14°`.
- `rtk .venv/bin/python -m b601.hw_camera_probe discover`: trả về `count = 0` do chưa cắm camera vật lý. Chưa kiểm chứng luồng RGB-D thật, bộ phát hiện vật 3D trên ảnh thật hoặc USB passthrough vào Docker ROS 2. [Cấu hình camera](../configs/b601_rs_cameras.json), [kiểm thử camera](../tests/test_hw_cameras.py).

## Kiểm chứng ứng dụng B601-RS Control Studio · 2026-11-28

- Mục tiêu: hợp nhất điều khiển & debug Mô phỏng MuJoCo, Giả lập CAN Loopback và Robot thật CANable + D405/D435i vào một ứng dụng Desktop mô-đun không cần dùng Terminal.
- Nâng cấp `b601/grasp_sim.py` hỗ trợ chuyển trực tiếp `PositionServo` ↔ `HAC DE C++17`, bổ sung `b601/gripper_hw.py` (ánh xạ kẹp thanh răng–bánh răng ID 7 bán kính vòng chia 8 mm), `b601/app_session.py`, `b601/desktop_panels.py` và nâng cấp `b601/desktop.py` + menu entry `B601-RS Control Studio`.
- `rtk .venv/bin/python -m pytest -q`: đạt **66/66 ca** trong 14,91 s (gồm 6 ca mới trong `tests/test_control_studio.py` kiểm chứng đổi nóng bộ điều khiển, ánh xạ & khóa an toàn kẹp ID 7, chế độ `HW_LOOPBACK` + `REAL_HARDWARE` mặc định `passive_only`, dừng giảm chấn `damped_hold`, render bản đồ màu Depth, và dựng thực cửa sổ Tkinter chuyển 3 chế độ cùng chế độ xem ghép 2×2).
- Giới hạn: các thao tác trên robot thật và camera thật chưa được thực thi trên thiết bị vật lý; khi mở chế độ `Robot Thật` luôn khóa ở `passive_only` cho đến khi đủ phản hồi CAN, xác minh dấu/zero và người vận hành xác nhận an toàn. [Kiểm thử Control Studio](../tests/test_control_studio.py).

## M10 · Kiểm toán lỗ hổng gốc trước khi vá · 2026-11-29

- Mục tiêu: tái hiện thực nghiệm và định lượng các lỗ hổng an toàn CAN, kẹp ID 7, vòng lặp 250 Hz, loopback, hành trình kẹp và bộ quan sát tải trước khi sửa mã.
- Lệnh: `rtk .venv/bin/python -m pytest -q` (66/66 đạt, 13,96 s) và `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl .venv/bin/python -m b601.fault_audit --out artifacts/real_tasks/baseline_vulnerabilities.json`.
- Kết quả đo: tái hiện **5/5 ca P0** và **2/2 ca P1** (`P0-1`: 150 khung TX vẫn phát trong 60 ms đứt J3; `P0-2`: 0 khung TX cho ID 7; `P0-3`: 0 `ENABLE`/0 `STOP`, `_tau_prev_cmd = 0` so với `7,685 N·m`, luồng 250 Hz sập khi có ngoại lệ; `P0-4`: thiếu hụt `1,481 N·m` giữ trọng lực tại J3 ở `LOW_ENERGY_HAC`; `P0-5`: sai lệch `1,950 rad` với `sign=-1`/`zero_offset!=0` và 0 khung TX trên bus; `P1-1`: cắt 8,00 mm hành trình kẹp; `P1-2`: tải giả `0,819 kg` khi có ngoại lực tiếp xúc 8 N).
- Bằng chứng: [Mã kiểm toán](../b601/fault_audit.py), [kết quả gốc](../artifacts/real_tasks/baseline_vulnerabilities.json). Bước tiếp theo: M11 vá triệt để P0-1..P0-5, P1-1, P1-3 và dựng `VirtualCanPlant`.

## M11 · Vá an toàn CAN, kẹp ID 7, Virtual CAN HIL và xác minh sau vá · 2026-11-29

- Mục tiêu: khắc phục toàn bộ lỗ hổng P0-1..P0-5, P1-1, P1-3 và nối `SessionMode.HW_LOOPBACK` qua bus CAN 29-bit ảo 7 motor.
- Lưu ý trong lần chạy `pytest` đầu tiên sau vá: `test_grasp_simulation_with_arm_loop_and_ddq` và `test_virtual_can_plant_sign_zero_and_modes` phát hiện thêm việc `HardwareSession` tạo `dq_d` nhảy bậc tức thời làm `CommandGuard` (`ACCELERATION = 10 rad/s²`) từ chối chuyển động; đã sửa bằng bộ tạo ramp giới hạn gia tốc `8,0 rad/s²`. Ngoài ra một lần chạy không giới hạn luồng BLAS gặp spike CPU tại `test_rt_loop_latency_under_budget` (`p99 = 11 ms`); chạy với `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` đạt **74/74 ca** (45,93 s).
- `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl .venv/bin/python -m b601.fault_audit --out artifacts/real_tasks/post_fix_vulnerabilities.json`: **0 lỗ hổng P0** còn tái hiện (`P0-1`: phát hiện sau `16,0 ms`; `P0-2`: 3 khung TX ID 7; `P0-3`: đủ `ENABLE`/`STOP` 1–7, `_tau_prev_cmd = 7,685 N·m`, thread sống sau ngoại lệ; `P0-4`: hụt trọng lực `0,0 N·m`; `P0-5`: sai lệch loopback có `sign`/`zero_offset` chỉ `0,286 mrad` với 147 khung TX).
- Bằng chứng: [post_fix_vulnerabilities.json](../artifacts/real_tasks/post_fix_vulnerabilities.json), [virtual_can_plant.py](../b601/virtual_can_plant.py), [test_fault_hardening.py](../tests/test_fault_hardening.py), [test_virtual_can_plant.py](../tests/test_virtual_can_plant.py). Bước tiếp theo: M12 mở rộng `hac_rt.cpp` và `plant_perturbations.py`.

## M12 · Nâng cấp C++17 Observer (dt biến thiên + contact_freeze) & Nhiễu Sim-to-Real · 2026-11-29

- Mục tiêu: khắc phục P1-2 (`PayloadObserver` vọt tải giả khi có ngoại lực tiếp xúc 8 N hoặc jitter chu kỳ) mà không phá vỡ ABI mô phỏng/phần cứng cũ.
- Lệnh: `rtk g++ -std=c++17 -O3 -Wall -Wextra -Werror -fPIC -shared native/hac_rt.cpp -o artifacts/libb601_hac_rt.so`, `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.plant_perturbations --out artifacts/real_tasks` và `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q`.
- Kết quả: 0 cảnh báo biên dịch; **75/75 ca kiểm thử** đạt (24,48 s). Khi giữ `dt = 0,004` và `freeze = False`, `b601_observer_update_dt` khớp `b601_observer_update` trong `< 1e-12`. Trên benchmark lực tiếp xúc 8 N tại TCP trên tay 0 kg, tải giả giảm từ `0,818 kg` (không gating) xuống `0,023 kg` (bật `contact_freeze` + jitter `3,2–5,2 ms`) và `0,089 kg` (khi cộng thêm ma sát Coulomb `0,35 N·m`).
- Bằng chứng: [hac_rt.cpp](../native/hac_rt.cpp), [plant_perturbations.py](../b601/plant_perturbations.py), [observer_contact_jitter.json](../artifacts/real_tasks/observer_contact_jitter.json), [contact_observer.png](../artifacts/real_tasks/contact_observer.png). Bước tiếp theo: M13 khép vòng RGB-D D435i + D405 và kiểm chứng Hand-Eye.

## M13 · Khép vòng RGB-D D435i + D405, Hand-Eye & Nhận thức 3D · 2026-11-29

- Mục tiêu: loại bỏ đọc tọa độ ground-truth MuJoCo (`xpos`), định vị 3D đa vật chỉ từ `RgbdFrame` + `CameraExtrinsics` + Pinocchio FK, và kiểm chứng bộ giải Hand-Eye trên tư thế MuJoCo.
- Lệnh: `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q` → **77/77 ca đạt** (24,08 s).
- Phát hiện thực tế trong quá trình thử: (1) ở `HOME`, liên kết tay máy tự che `blue_block` khỏi `overhead_rgb`, cần tư thế quan sát tránh vùng làm việc (`J1 = 2,5 rad`); (2) `red_cube` tại `y = −0,30 m` trong scene gốc chạm đúng mép VFOV 48° của `overhead_rgb` (`±0,303 m`), bị cắt nửa hình (`20,41 mm`); (3) với ánh sáng đặc biệt của MuJoCo, đỉnh phản chiếu màu xanh dương có Hue `0,522`, đã mở rộng dải Hue sang `0,49–0,73`; (4) khi chụp cận cảnh D405 cần mở ngón kẹp (`30 mm`) và lọc chiều cao vật (`≤ 9 cm` trên mặt bàn) để tránh ngón tay che/nhiễu đám mây điểm.
- Kết quả đo: D435i sạch đạt `0,145 mm` (`blue`) và `1,108 mm` (`yellow`); có nhiễu D435i + D405 đạt `1,204 mm` (`overhead`) và `1,606 mm` (`wrist`). Hand-Eye 14 tư thế có nhiễu (`0,5 mm / 0,2°`) đạt `0,929 mm / 0,224°` (`eye_in_hand`) và `0,793 mm / 0,065°` (`eye_to_hand`).
- Bằng chứng: [sim_cameras.py](../b601/sim_cameras.py), [perception.py](../b601/perception.py), [perception_audit.json](../artifacts/real_tasks/perception_audit.json), [hand_eye_sim_check.json](../artifacts/real_tasks/hand_eye_sim_check.json). Bước tiếp theo: M14 xây dựng bộ 7 kịch bản tác vụ thực tế T1–T7.

## M14 · Bộ 7 kịch bản thực tế T1–T7 (MuJoCo + Virtual CAN HIL) · 2026-11-29

- Mục tiêu: kiểm chứng tích hợp Perception + IK/RRT-Connect + `ArmLoop` + `HAC DE C++17` + `contact_freeze` + `VirtualCanPlant` qua 7 tác vụ giống thật và đối chứng với `PositionServo`.
- Lệnh: `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.task_runner --scenarios t1,t2,t3,t4,t5,t6,t7 --controllers position,hac_de --out artifacts/real_tasks` và `rtk env ... .venv/bin/python -m pytest -q`.
- Lưu ý kỹ thuật phát hiện trong quá trình xây dựng: (1) PD kẹp gốc `kp = 500 N/m` tại `target = 2 mm` chỉ tạo tối đa `7 N` trên khối 32 mm bất kể trần lực, cần `kp_grip = max(500, 50*cap)` và `target = 0 mm` mới tận dụng được lực kẹp RS00 (giả định `60 N` ≈ 40% lực lý thuyết `150 N` ở `1,2 N·m` trên bán kính 8 mm); (2) `RRT-Connect` ban đầu đảo chiều đường đi ở vòng lặp lẻ khi hoán đổi cây, đã sửa bằng biến `swapped`; (3) chuyển tiếp từ `Q_OBSERVE` cần `_safe_move_duration` và `_safe_spline_duration` để không vượt giới hạn `CommandGuard` (`2,0 rad/s`, `10,0 rad/s²`).
- Kết quả: `tests/test_real_scenarios.py` đạt **7/7**, toàn bộ `pytest -q` đạt **84/84** (49,70 s). Trên benchmark đối chứng có nhiễu (`realistic_default_profile`, 19 lượt), **13/19 lượt đạt**: `HAC DE` vượt trội ở T2 (`0,171` vs `2,886 mm`), T3 `1,5 kg` (đạt `0,91 mm` trong khi `PositionServo` rơi vật) và giảm RMSE khớp 5× ở T1/T4/T6; 6 lượt âm giải thích rõ giới hạn vật lý (`T3 2,5 kg` chạm trần `20 N·m`, `T3 1,5 kg` @ `8 N` trượt rơi, `T3 1,5 kg PositionServo` võng rơi, và `T5` có ma sát Coulomb không bù chỉ phủ `83,54%`/`61,34%` < `85%`).
- Bằng chứng: [real_scenes.py](../b601/real_scenes.py), [real_scenarios.py](../b601/real_scenarios.py), [scenarios_t1_t7.json](../artifacts/real_tasks/scenarios_t1_t7.json), [fault_recovery.png](../artifacts/real_tasks/fault_recovery.png). Bước tiếp theo: M15 chạy ma trận Domain Randomization T8.

## M15 · Ma trận Sim-to-Real Domain Randomization T8 · 2026-11-29

- Mục tiêu: đo biên chịu đựng đồng thời của T1 (thị giác RGB-D) và T3 (tải 1,0 kg) dưới ma sát Coulomb khớp, sai lệch damping/mass, sai số ngoại tham số camera, ma sát vật `μ`, lệch tâm COM và jitter chu kỳ.
- Lệnh: `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.task_runner --scenarios t8 --t8-cases 20 --out artifacts/real_tasks`.
- Kết quả: T1 đạt **20/20** (sai số đặt `0,83–11,65 mm`); T3 `1,0 kg` đạt **16/20** (`0,11–1,93 mm` ở toàn bộ 10 ca quét biên đơn trục và 6/10 ca Monte Carlo). 4 ca thất bại (`mc_03/04/05/09`, stress `0,9–1,1`) phơi bày giới hạn vật lý thực: khi `payload_com_offset_m` ngẫu nhiên lớn hơn `~20 mm`, mômen xoắn lệch tâm làm vật lật trượt khỏi má kẹp song song hẹp dù lực kẹp 60 N đủ giữ tịnh tiến.
- Bằng chứng: [domain_randomization.json](../artifacts/real_tasks/domain_randomization.json), [domain_randomization.png](../artifacts/real_tasks/domain_randomization.png). Bước tiếp theo: M16 tích hợp Control Studio, video showcase và hoàn tất kiểm toán cuối.


## M16 · Control Studio, Video Đa Góc Nhìn & Kiểm Toán Cuối · 2026-11-29

- Mục tiêu: tích hợp tab T1–T8 vào Control Studio, tạo video showcase kiểm chứng bằng giải mã khung hình, rà soát SHA-256 `FROZEN_FILES`, cấu hình an toàn mặc định và chạy lại toàn bộ `pytest -q`.
- Lệnh & kết quả:
  - Render video: `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl .venv/bin/python -m b601.render_real_tasks --out artifacts/real_tasks` -> [real_tasks_showcase.mp4](../artifacts/real_tasks/real_tasks_showcase.mp4) (`432/432` khung hình giải mã hợp lệ, `1280×560` @ 24 fps) và [video_verification.json](../artifacts/real_tasks/video_verification.json).
  - Kiểm thử toàn bộ: `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q` -> **84 passed in 44.23s** (gồm 66 ca gốc + các ca hardening/virtual CAN/native observer/perception/real scenarios/UI mới).
  - Xác nhận cấu hình an toàn mặc định (`profile="passive_only"`, mọi `verified=false`) và `FROZEN_FILES`/`locked.json`/`VLA/`/`models/upstream/` không bị chỉnh sửa qua `git status -s` và kiểm tra băm SHA-256.
- Cập nhật hồ sơ kỹ thuật trong [HARDWARE.md](HARDWARE.md) và [PROGRESS.md](PROGRESS.md). Kết quả mô phỏng/Virtual CAN HIL chỉ dùng đánh giá trước khi lên bàn thử, không thay thế kiểm chứng phần cứng thật.

## Kiểm tra bố cục phát hành · 2026-11-29

Tạo bản sao tạm từ các tệp Git theo dõi và các tệp mới ngoài quy tắc ignore. Dùng môi trường Python đã cài và mô hình Seeed đã tải đúng revision. Biên dịch lại hai thư viện HAC từ C++ trong bản sao. Chạy `tests/test_upper_layer.py` và `tests/test_hac_optimize.py` đạt 16 ca. Demo Cartesian HAC DE tải 5 kg tái hiện TCP RMSE 1,257535 mm trong MuJoCo. Đối chiếu đích của các liên kết tới tệp và thư mục trên trang chính, mục lục và tài liệu. [Lệnh tái lập](guides/simulation.md).

## Đối chiếu hồ sơ báo cáo và kiểm thử checkout · 2026-11-29

- `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q` dừng ở bước thu thập `tests/test_control_studio.py` với `ImportError: cannot import name 'RealTasksTab' from 'b601.desktop_panels'`. Chạy cùng lệnh với `--ignore=tests/test_control_studio.py` đạt **78/78 ca** trong 36,11 s.
- Đối chiếu 47 bản sao với nguồn bằng SHA-256, kiểm tra 39 liên kết của trang mở đầu và giải mã đủ 3.152 khung hình của 5 video. Bằng chứng trong `~/Desktop/B601_Ket_qua_bao_cao_2026-11-29` gồm `pytest.log`, `pytest_mo_phong.log`, `Video/KIEM_TRA_VIDEO.txt` và `SHA256SUMS`.

## Rerun T1–T6 với bố trí mở rộng · 2026-11-29

- Tái lập bằng `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.report_task_video --out /tmp/b601_expanded`. Lưu vết TCP, mômen, lực pháp tuyến và trạng thái mô phỏng cho bảy lượt mở rộng. Bộ điều khiển HAC DE, profile nhiễu và tiêu chí đánh giá dùng chung giữa hai bố trí.
- Bảy lượt mở rộng đạt 6/7. T6 có khoảng cách gắp–đích 0,500 m so với 0,280 m ở bố trí gốc, độ dài vết TCP toàn lượt 1,062 m so với 1,120 m. T5 mở rộng tăng vùng bao của TCP từ 60 × 110 lên 100 × 196 mm, tỷ lệ tiếp xúc giảm từ 83,54% xuống 76,24%. T3 ở 1,5 kg đặt lệch 0,938 mm, đỉnh mômen 164,2% định mức. Số liệu trong `~/Desktop/B601_Ket_qua_bao_cao_2026-11-29/So_lieu/Quy_dao_mo_rong_T1_T6/task_trials.json`.
- `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q tests/test_real_scenarios.py tests/test_hac_optimize.py` đạt 9/9 ca. Giải mã 2.656/2.656 khung của video tổng hợp và đối chiếu bảy clip riêng với vết mô phỏng. Kiểm tra 29 liên kết, bảy cặp hình PNG/PDF và SHA-256 toàn bộ hồ sơ.

## Sàng lọc tư thế quan sát gọn cho T1, T2 và T4 · 2026-11-29

- Thử các tư thế IK trên scene T1 mở rộng với nhiễu RGB-D seed 601. Chọn `REPORT_OBSERVE_Q = [0.461, 0.5257, 1.3392, -1.1626, -0.0243, -0.0088] rad`. Khoảng cách ngang TCP tới trục gốc giảm từ 0,421 m xuống 0,192 m. T1 mở rộng nhận đủ ba vật và đặt lệch 1,59–5,73 mm. T2 lệch ngang 5,52 mm và T4 lệch xuyên tâm 1,39 mm, đều đạt tiêu chí của kịch bản.
- Hai bố trí của T1, T2 và T4 đều đạt, 9/9 kiểm thử liên quan đạt. Video tổng hợp 97,72 s có 2.443/2.443 khung giải mã. Dữ liệu và log ở `~/Desktop/B601_Ket_qua_bao_cao_2026-11-29/So_lieu/Quy_dao_mo_rong_T1_T6/`.

## Bám quỹ đạo và ảnh hưởng khối lượng trên cùng bài T3 · 2026-11-29

- Tái lập bằng `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.report_tracking --out /tmp/b601_tracking`. Sai số vị trí là khoảng cách Euclid giữa đầu kẹp đo và đặt lệnh ở đầu mỗi chu kỳ. Lấy căn trung bình bình phương sai số theo thời gian để tính RMSE.
- Sáu tải dùng cùng dãy thời gian và vị trí tham chiếu, đối chiếu khớp từng mẫu, cùng HAC DE, trần lực kẹp 60 N, lệch COM 15/−10/0 mm. RMSE ở 0,5/1/2/3/4/5 kg lần lượt 4,681/9,387/6,878/213,199/211,343/211,848 mm. Vật ở tải 2 kg được nâng 84,31 mm, kết thúc cách đích 239,80 mm. Các ca 3–5 kg có đỉnh mômen 181,8% định mức, độ cao nâng không đạt ngưỡng 50 mm.
- Thư mục Desktop `B601_Ket_qua_bao_cao_2026-11-29` có `So_lieu/Bam_quy_dao/tracking_summary.json`, các vết đo, clip T6 ghép đồ thị và ba hình PNG/PDF. Xác minh 34 liên kết, 126 tệp SHA-256, 274 khung clip và 9/9 kiểm thử (`tests/test_real_scenarios.py tests/test_hac_optimize.py`).

## RMSE trong đoạn nâng–chuyển–hạ và video sáu tải · 2026-11-29

- Chạy `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.report_tracking --payloads-only --out /tmp/b601_loaded`. Sáu lượt có cùng tham chiếu, thời gian và trạng thái replay khớp với lượt quét trước. Cửa sổ 1,552–5,652 s gồm 1.025 mẫu vị trí ở 250 Hz. RMSE tích lũy tại thời điểm t tính từ đầu cửa sổ đến t.
- RMSE cả cửa sổ ở 0,5/1/2/3/4/5 kg lần lượt 2,307/4,247/9,860/211,845/210,184/210,861 mm. Xét riêng các mẫu replay 50 Hz có tiếp xúc hai ngón và tâm vật tăng cao ít nhất 20 mm, các tải 0,5/1/2 kg có RMSE 1,136/2,264/7,725 mm với 160/158/54 mẫu. Các tải 3–5 kg có 0 mẫu hợp lệ cho chỉ số giữ trên không.
- Bằng chứng trong `~/Desktop/B601_Ket_qua_bao_cao_2026-11-29/So_lieu/Bam_quy_dao/T3_nang_chuyen_ha`, video `Video/T3_RMSE_gap_tai_0p5_den_5kg.mp4` và đồ thị `Hinh_anh/11_duong_rmse_tai_theo_thoi_gian.pdf`. Giải mã đủ 217 khung mỗi clip, 1.302 khung bản ghép, kiểm tra SHA-256 và 9/9 kiểm thử liên quan.

## Phân biệt tác động của lực kẹp và ma sát trong T3 · 2026-11-29

- Tái lập bằng `rtk env MUJOCO_GL=egl PYOPENGL_PLATFORM=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.report_grip_sweep --out /tmp/b601_grip_sweep`. Các cặp trần lệnh kẹp và μ ngón kẹp là (60 N, 0,60), (120 N, 0,60), (60 N, 0,90), (120 N, 0,90). Luật kẹp hiện hành tăng hệ số P từ 3.000 lên 6.000 N/m theo cài đặt trần lệnh. Chỉ đổi ma sát trượt trên hình học ngón kẹp. Đối chiếu tham chiếu từng mẫu giữa 16 lượt và xác nhận bốn lượt gốc khớp replay đã công bố.
- Ở 2 kg, lần lượt lệch đích 239,80/0,91/4,64/1,51 mm và giữ vật trên không 1,08/3,16/3,10/3,16 s. Với cùng μ = 0,60, đỉnh lệnh actuator kẹp trong đoạn nâng–chuyển–hạ tăng từ 47,2 lên 88,7 N. Trong lượt 3 kg ở mức 120 N, μ = 0,90, J3 chạm trần 20 N·m trong 773 mẫu (3,092 s) và J4 chạm trần 8 N·m trong 295 mẫu (1,180 s). Không có lượt 3–5 kg đạt tác vụ.
- Bằng chứng trong `~/Desktop/B601_Ket_qua_bao_cao_2026-11-29/So_lieu/Bam_quy_dao/T3_tang_luc_kep/grip_sweep.json`, video `Video/T3_2kg_tang_luc_kep.mp4` và hình `Hinh_anh/13_luc_kep_va_ma_sat_tai_2kg.pdf`. Toàn bộ 217 khung, 50 liên kết, 216 tệp và 9/9 kiểm thử liên quan đã kiểm tra.

## Kiểm tra hình học tay thu dữ liệu có cò bóp · 2026-11-29

- Dùng FreeCAD 1.1.4 kiểm tra thể tích giao ở 21 mức cò từ 0 đến 1. Thể tích giao giữa cò và thân, báng, vành bảo vệ, bao hình bo Hall, cảm biến và lò xo bằng 0 ở các mức thử. Hai ngón trượt đối xứng 12 mm mỗi bên và cò xoay 16°. Kiểm tra ăn khớp hình học bánh răng–thanh răng cho năm mốc cò 0%, 25%, 50%, 75% và 100% có thể tích giao bằng 0 sau khi đặt pha bánh răng 9,35°.
- Bản dựng đầu phát hiện giao hình học tại báng–thân, vành bảo vệ–báng và hai giá cảm biến. Đã sửa bằng hốc lắp, tách chân giá, chỉnh tấm đỡ camera và giảm vật liệu mặt gá Tracker. Bản chốt có thể tích giao bằng 0 ở các cặp kiểm tra. Kết quả trong `~/Downloads/.b601_cad.06Fp96/validation.json` và `validation_static.json` cùng thư mục.
- Dùng CAD HTC cho Tracker 3.0. D405, bo Hall, nam châm và lò xo được kiểm tra theo bao hình lắp. Lệnh kiểm tra thay đổi `Setup.TriggerFraction` chạy qua `freecad-mcp` trong GUI, sau đó lưu lại vị trí nhả cò. Các phép thử xác nhận vị trí lắp và chuyển động hình học ở các mốc đã xét. Độ bền, cảm biến và lực kẹp cần đo trên nguyên mẫu.
- File FreeCAD có 39 đối tượng chi tiết với hình học hợp lệ sau khi mở lại. File STEP mở lại có 58 khối đặc hợp lệ. Khi xuất STEP, chuyển 10 vỏ kín của RS00 thành khối đặc và lược một vỏ mở gây lỗi kiểm tra khi nhập lại. Dữ liệu motor đầy đủ nằm trong file FreeCAD.

## Đối chiếu gá camera gốc khi thay sang D435 · 2026-11-29

- Xác nhận thể tích và sáu biên tọa độ của gá `Part__Feature263` trùng với hình học `D435_Gemini2_Mount.step` đã chuyển cứng sang hệ trục đầu kẹp. Mặt đặt D435 hướng xuống 30° và hai lỗ trên gá cách nhau 44,915 mm, lệch 0,085 mm so với bước danh nghĩa 45 mm của D435.
- Bao hình D435 và Tracker có thể tích giao bằng 0. Kiểm tra 2.925 điểm lấy mẫu trên vỏ ngoài `d435.dae` của RealSense ROS với gá gốc cho 56 điểm lọt vào khối gá ở mép trên. Phép giao bao hình còn cho thấy vùng giao ở hai đầu. Chân gá gốc có vùng giao với mô hình motor và tấm giữ ray ở vị trí cũ. Dữ liệu trong `~/Downloads/.b601_cad.06Fp96/d435_revision/validation.json` và `fit_diagnose2.log`. Kết quả CAD cần đối chiếu trên cụm thực để xác định dung sai và biến dạng gá.
- Mở lại FreeCAD có 40 đối tượng chi tiết hợp lệ, cò và hai ngón phản hồi đúng ở ba mức nhả, giữa và bóp hết. STEP mở lại có 59 khối đặc hợp lệ. Ảnh lắp ghép dùng mô hình D435 mới và cả hai trạng thái cò.

## Kiểm tra cò trượt, bánh răng đo góc và AS5048A · 2026-11-29

- Dùng FreeCAD kiểm tra 13 mức cò chia đều. Hành trình 0–12 mm cho góc 0–95,493° với bán kính vòng chia 7,2 mm. Cữ cơ khí tiếp xúc ở hai đầu. Phần xoắn của lò xo đổi từ 36,2 xuống 24,2 mm. Thể tích giao bằng 0 giữa thanh răng và bánh răng, cò và ray, cò và vành, lò xo và các chi tiết dẫn trong các trường hợp đã kiểm.
- Bản dựng đầu có cấn giữa cò và dầm dẫn, chạm vành phía trước và cấn ở chân lò xo. Đã đưa dầm dẫn ra hai bên, thay biên dạng cò và sửa hốc lò xo. Bản chốt có khe nam châm–IC 1,50 mm, không có thể tích giao của thân với motor và ổ nam châm với trục D ở vị trí lắp. Hình học và log trong `~/Downloads/.b601_cad.06Fp96/encoder_revision/validation.json` và `build6.log`.
- Đã kiểm thử C++ parity trên mọi từ 16 bit, chiều biến thiên thuận/nghịch, quấn vòng, hai điểm hiệu chuẩn và bão hòa vị trí đặt. Mô phỏng luồng sketch nhận SPI và các lệnh `r`, `p`, `m` rồi kiểm tra CSV. Mẫu có lỗi SPI hoặc lỗi từ trường để trống giá trị đặt. Chưa thử với bo ESP32 hoặc motor thật.
- Bản STEP trạng thái nhả cò mở lại được 93 khối đặc hợp lệ. Ảnh lắp ghép và hai khung cơ cấu cò lấy từ chính hình học CAD của bản chốt.

## Kiểm tra lắp ghép M3/M2 và bộ STL in 3D cụm sau AS5048A · 2026-11-29

- Tái lập bằng `build_m3_m2.py` và `export_step_and_meshes.py` trong `~/Downloads/.b601_cad.06Fp96/m3_m2_revision` qua MCP `freecad` (FreeCAD 1.1.4). Mở và kiểm tra chuyển động trực tiếp trên GUI FreeCAD ở các mức `TriggerFraction = 0; 0,5; 1,0`.
- Trên bản cũ, lỗ bắt `TrackerMount` dùng `Ø4,4 mm`, bích sau thân cấn thể tích với hai giắc `XT30` (`MotorPlugA/B`), `TriggerGuard` tách thành 3 mảnh rời và thanh răng ghép bằng vít dọc sát chân răng. Bản chốt chuyển sang phương án lai tối ưu cho in 3D FDM: dùng lỗ hẹp tự taro có miệng vát côn dẫn hướng (`Ø2,75 mm` cho `M3×10`/`M3×12`, `Ø1,75 mm` cho `M2×5`/`M2×8`/`M2×10`/`M2×3`) ở toàn bộ nắp sau, đế Tracker, khung cò, mũi vành cò, vỏ bảo vệ/PCB `AS5048A` và thanh răng (`0` đai ốc `M2`), đồng thời chỉ giữ `3` đai ốc `M3` âm hốc lục giác tại cổ mộng báng tay cầm chính (`2 × M3×40` và `1 × M3×30`).
- Đối chiếu hình học tự động trên 47 cặp khe hở tĩnh (gồm thân–motor, thân–giắc `XT30`, vành cò–motor/giắc `XT30`/giá ray, thân–gá `D435`, các mộng ghép, `EncoderHousing` với PCB/IC/tụ/mối hàn `AS5048A`, đầu ốc và lỗ thông) cùng 13 mức hành trình cò đều cho thể tích giao `0,0 mm³`, trong khi cả 8 nhóm ốc tự taro đều có thể tích ăn ren dương vào thành lỗ dẫn hướng. Khoảng hở ngang luồn ngón trỏ trước mặt cò ở trạng thái nhả (`TriggerFraction = 0`, `Z = -68,5 mm`) tăng từ `5,0 mm` lên `26,2 mm` (chiều cao cửa luồn ngón `32,5 mm`). Khoảng cách tới cữ cơ khí ở `TriggerFraction = 0` và `1` đều bằng `0,0 mm`, khe hở mặt nam châm–IC giữ `1,50 mm`.
- Toàn bộ 11 chi tiết in 3D đều là khối đặc kín đơn nhất (`1 solid`), mặt ngoài liền lạc không còn rãnh hốc đai ốc hông, đã xoay mặt phẳng chuẩn về `Z = 0` trong `~/Downloads/B601_Data_Gripper/AS5048A/STL_In_3D`. File `B601_Tay_Thu_Du_Lieu_AS5048A.step` đọc lại hợp lệ với `122` khối đặc; biên bản lưu tại `~/Downloads/.b601_cad.06Fp96/m3_m2_revision/validation.json`. Dung sai lỗ tự taro thực tế phụ thuộc máy in FDM và số vòng tường, cần kiểm tra trên mẫu in đầu tiên.

## Thay thế mô hình `IntelRealsense_D435_Multibody.STEP` vào tay thu dữ liệu AS5048A · 2026-11-29

- Đọc trực tiếp `models/upstream/hardware/IntelRealsense_D435_Multibody.STEP` (`8` khối đặc, tổng thể tích `44.825 mm³`, bao hình cục bộ `X = [-45,04; +45,04]`, `Y = [-12,75; +12,55]`, `Z = [-25,00; 0,00] mm`), bỏ 6 đối tượng bao hình giản lược cũ và ánh xạ mặt chuẩn lưng `Z = -25,00 mm` (hai lỗ ren M3 `R = 1,25 mm` tại `X = ±22,5 mm`) áp khít lên `Faces[82]` cùng tâm cặp lỗ `Faces[101]`/`Faces[108]` (`44,915 mm`) của `D435OriginalMount`. Hướng lắp đặt lỗ tripod `1/4"-20` ở mặt dưới và đưa khối nắp che cổng `USB-C` (`Solid 0`, `X = [-45,04; -28,07]`) trùng đúng ô khoét luồn cáp bên hông `-Y` của gá gốc. Bổ sung `2 × M3×6` xuyên qua thành gá dày `3,0 mm` ăn sâu `3,0 mm` vào lỗ M3 mặt lưng camera (`11,836 mm³` thể tích ăn ren).
- Chạy lại kiểm chứng tự động qua `freecadcmd` (`build_m3_m2.py` và `export_step_and_meshes.py`): toàn bộ 52 cặp khe hở tĩnh (`D435_MainBody` với `Tracker`, `TrackerMount`, `IntegratedHandle`, `Motor`; `Screws_D435_M3x6` với `D435OriginalMount`...) và 13 mức cò (`0–12 mm`) đều có thể tích giao `0,0 mm³`. Riêng giữa `D435_MainBody` chuẩn hãng (`Y_max = +12,55 mm`) và gờ ôm trên của chi tiết gốc `D435OriginalMount` (`Face 96` tại `12,24–12,46 mm`, giữ nguyên không sửa hình học nguồn) ghi nhận giao dung sai `34,705 mm³` (~`0,25 mm` độ dôi ép khít mép trên, nhất quán với kết quả kiểm tra `d435.dae` trước đó). File STEP tổng thể xuất lại đạt `124` khối đặc hợp lệ; đồng thời `export_per_part_steps.py` xuất và kiểm tra `Part.read().isValid()` cho toàn bộ `65` file STEP rời từng part trong `models/upstream/hardware/B601_Data_Gripper_AS5048A/STEP_Tung_Part` (kèm `manifest_step_parts.json`). Đã tải lại trong GUI FreeCAD và lưu kèm bảng kết quả tại `~/Downloads/.b601_cad.06Fp96/m3_m2_revision/validation.json`.

## Smoke test đồ thị Graphify B601

- Graphify 0.9.123 dựng 2.217 nút, 5.873 cạnh và 147 cụm từ workspace. Cả 5.873 cạnh xuất ra có đầu mút hợp lệ. Chẩn đoán dữ liệu thô ghi nhận 272 cạnh cùng cặp đầu mút được gộp khi dựng đồ thị đơn. Báo cáo có chi tiết nguồn và phạm vi tại `graphify-out/GRAPH_REPORT.md`.
- Truy vấn đường đi đã xác nhận liên kết `EXTRACTED` từ báo cáo ứng viên HAC DE 61 đến `b601_hac_de_infer()` trong `native/hac_rt.cpp`. Benchmark bốn câu hỏi mẫu ước tính trung bình 1.627 token/truy vấn trên đồ thị này.

## Kiểm tra CAD báng B601 với hai nút · 2026-11-29

- Cổ báng bản đầu giao với giắc XT30 dưới của RS00 khoảng 2.072,90 mm³. Bản sửa tách cổ thành hai gân quanh hốc giắc, mở đường cáp về sau, dời cụm nút lên vai trước. Phép giao với bao giắc kéo dài 16 mm theo hướng rút và bao động cơ đều bằng 0 mm³. Bốn đường đưa chìa lục giác vào vít động cơ đều thông.
- Kiểm tra 13 trạng thái mô hình từ mở đến đóng và dùng bao quét bảo thủ cho toàn hành trình. Phần mới cách bao chuyển động của hai ngón và pinion ít nhất 12 mm. Hai lỗ nút, khoang đai ốc Ø16, khoang chiều sâu 23 mm, nắp và vít đã được kiểm tra hình học đi kèm.
- Phép xuất ban đầu dùng hộp bao mặc định của bề mặt loft, khiến mesh báng ở cao hơn bàn in 7,48 mm. Đổi sang cận hình học chính xác của FreeCAD. Đọc lại cả hai STL thấy mesh kín và nằm ở Z = 0. Khi xuất STEP thẳng từ cụm FreeCAD, kết quả đọc lại có shell motor không hợp lệ. Chuyển các shell kín của bản CAD RS00 sang khối đặc theo quy trình xuất bản AS5048A. STEP tổng đọc lại có 69 khối đặc hợp lệ.
- Với sáu tổ hợp giả định khối lượng và cụm chưa gắp vật, cánh tay đòn trọng lực dọc trục X ước tính giảm từ 94,72–108,36 mm xuống 6,19–13,77 mm ở tư thế cầm ngang. RS00 dùng khối lượng hãng 310 g, D435 và VIVE Tracker dùng 75 g mỗi thiết bị. Đường dẫn kết quả và macro dựng lại ở `~/Downloads/B601_Data_Gripper/Hai_Nut`.

## Kiểm tra đường điều khiển Cartesian cho lộ trình VLA · 2026-11-30

Từ thư mục gốc, chạy ngoại tuyến `rtk .venv/bin/python -m b601.demo --backend position --trajectory cartesian`. MuJoCo trả mã 0, `complete=true`, 531 tick bám quỹ đạo, 0 tick tiếp xúc và TCP RMSE 0,4214 mm. Phép thử kiểm tra servo vị trí trên quỹ đạo Cartesian đặt trước. [Ghi nhận lần chạy](<../research_notes/Hướng nghiên cứu VLA cho B601/local.md>)

## Kiểm tra bỏ đầu cắm XT30 dưới RS00 · 2026-11-30

- Phép so sánh trước và sau xác nhận đã bỏ đúng `MotorPlugA` gồm hai khối đặc. Đối chiếu BREP của báng, nắp, hai nút, motor, đầu cắm trên và thân D435. Kiểm tra lại cặp ngón tại 0%, 50% và 100% hành trình đóng, thu được độ dịch mỗi bên 12, 6 và 0 mm tính từ vị trí đóng.
- Đầu cắm trên tại vị trí lắp cách thân tay cầm 4,294 mm và gá D435 15,941 mm trong CAD. STEP xuất lại có đủ 67 khối đặc hợp lệ. Biên bản `~/Downloads/B601_Data_Gripper/Hai_Nut/Kiem_Tra_CAD.json`. Phép đo dùng đầu cắm cứng, chưa xác minh đường uốn dây trên cụm thật.
- Hộp thoại khôi phục của FreeCAD chặn chạy qua MCP. Phiên chạy macro riêng xử lý được mô hình, lần đầu lỗi xuất ảnh do thiếu liên kết Pivy. Đã khai báo Pivy trong macro và chạy lại thành công. Nhật ký và bản sao trước cập nhật ở `~/Downloads/.b601_xt30.6iN6G6/`.

## Kiểm tra báng ghép dọc và lắp nút M16 × 1 · 2026-11-30

- Đo tiết diện dọc trục của STEP nút ở bốn góc hướng kính. Biên sườn lặp mỗi 1 mm và pha tăng 0,25 mm khi quay 90°, xác nhận ren xoắn phải M16 × 1. Mô hình nút giữ bảy khối đặc sau khi bỏ đai ốc. Cắt ren trong với chiều sâu vùng ren 8,6 mm, đường kính chân lỗ 15,24 mm và đường kính lớn của rãnh 16,46 mm. Phép lắp tại vị trí sát vai, lùi 0,5 vòng và lùi 2,25 vòng đều có giao thể tích 0 mm³.
- Kiểm tra hai nút cùng lắp, hai nửa báng và ba vị trí tháo ốp cho giao thể tích 0 mm³. Bao dây Ø6 mm đi thông qua cổ báng đến khoang trên trong đường Ø9 mm. Bao quét hai ngón giữ cách chi tiết mới ít nhất 12 mm. STEP tổng đọc lại có 80 khối đặc hợp lệ.
- Bản dựng ốp đầu xuất hiện một mảnh rời 0,000019 mm³ ở mép hốc dây. Thu gọn tiết diện hốc tại Z = −82 mm để ốp còn một khối. Cận của mặt loft đã cắt làm sai cao độ in ốp 3,37 mm trong lượt xuất đầu. Đặt lại cữ theo lưới bề mặt. Ba STL cuối đều kín và ở Z = 0. Tách tính toán hình học và xuất hình sang hai phiên FreeCAD sau khi tiến trình GUI thoát với mã 137. Biên bản và ảnh ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton/`.

## Kiểm tra vị trí mặt nhấn và ren trên báng B601 V2 · 2026-11-30

- Tâm mặt nhấn V2 dịch so với V1 `[-3,90; 0; -11,00] mm` với nút trước và `[+1,73; -7,26; -15,00] mm` với nút trái trong hệ trục cụm. Mặt nút trái nghiêng 24° về phía sau. Đo dịch chuyển từ CAD, chưa đo trên bàn tay thật.
- Phép lắp hai nút, ghép và tháo ốp đều cho giao thể tích 0 mm³. Đọc lại FreeCAD xác nhận 100% vành kiểm Ø17,10–19,00 mm quanh đoạn ren sâu 1–8,3 mm có vật liệu. Phép thử ren với nút STEP vẫn cho giao thể tích 0 mm³ ở ba vị trí xoáy. Bao dây Ø6 mm đi thông lên khoang trên trong đường Ø9 mm. STEP đọc lại có 80 khối đặc và ba STL kiểm tra kín, đặt tại Z = 0. Tệp bằng chứng nằm trong `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V2/`.

## Kiểm tra máng dưới RS00 và hai nút mặt trước · V3 · 2026-11-30

- Tiết diện hướng kính CAD RS00 đo được R28,5 mm tại các vị trí vỏ có mặt trụ. Máng V3 có bán kính trong 29,5 mm, khe nhỏ nhất tới bề mặt STEP đo được 1,000 mm, vươn dọc thân motor 45,5 mm và dừng trước tấm giữ ray 5,5 mm. Phép giao máng và cổ báng với bao motor, gá, camera và các chi tiết lắp cố định cho thể tích 0 mm³. Tất cả bốn đường vào vít motor thông.
- Diện tích tiết diện trung bình trong lát dày 0,2 mm tại X = +15 mm, Z trong khoảng −60 đến −12 mm, tăng từ 927,10 mm² lên 1.487,64 mm². Đây là chỉ số hình học tại một vị trí, độ cứng vật lý chưa đo.
- Hai nút và ốp không có giao thể tích ngoài ý muốn. Vành vật liệu kiểm quanh hai ổ ren đầy đủ, đường Ø9 mm thông với khoang trên qua phép thử bao dây Ø6 mm. Đã đọc lại STEP 80 khối đặc. Ba STL kín và nằm tại Z = 0. Biên bản và ảnh trong `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V3/`.

## Kiểm tra hình dáng và lắp ghép báng V4 · 2026-11-30

- Đo tâm hai mặt tựa cùng nằm trên mặt phẳng nghiêng 7,75°. Hai nút cách nhau 24 mm theo chiều cao. Phép kiểm lắp ren, tháo ốp và giao với chi tiết cố định đều cho giao thể tích 0 mm³. Khe nhỏ nhất từ máng tới STEP RS00 là 1,000 mm. Bao dây Ø6 đi qua đường Ø9 lên khoang trên.
- Mở lại FreeCAD, kiểm tra hai ngón tại 0%, 50% và 100% hành trình. Mặt cắt báng tại X = 15 mm, Z từ −60 đến −12 mm là 1.469,87 mm², so với 1.487,64 mm² ở V3. STEP tổng có 80 khối đặc hợp lệ và cả ba STL đều kín ở Z = 0.
- Biên bản, ảnh cận cảnh và tệp sản xuất ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V4/`.

## Kiểm tra các mối ghép in rời và mép máng RS00 V5 · 2026-11-30

- Thử bo đồng thời tám cạnh vai của loft bằng R5 thất bại trong OCC. Thay bằng một đoạn chuyển cao 10 mm, nối hai tiết diện thẳng bằng các tiết diện nội suy theo đường bậc hai. Mép dọc của máng dùng cung nửa tròn R2,875, hai đầu bo R1,2. Đo được khe tới mặt trụ RS00 bằng STEP là 0,55 mm, khe nhỏ nhất ở mép sau của toàn chi tiết máng là 0,25 mm.
- Phương án mộng chìa liền xuống dưới máng chỉ cho hai vùng kê khoảng 96 mm² mỗi vùng khi đặt thẳng. Đổi sang hai chốt trụ rời Ø3 × 10 và vít M3 × 25 đi từ lòng máng xuống trước khi lắp motor. Mặt bàn của máng đạt 2.137 mm². Mối hộp–máng dùng bốn vít M3 × 14. Các lỗ mồi ăn ren 6–9 mm. Phép thử giao ban đầu đếm cả ăn ren chủ ý của vít nắp và gá tracker là va chạm. Đối chiếu với V4 xác nhận thể tích ăn ren của hai nhóm vít gốc giữ nguyên.
- Đo mặt tựa hộp–máng 1.354,14 mm², máng–báng 2.137,36 mm². Ba vai đỡ ốp có diện tích tiếp xúc 18,03 / 53,13 / 18,03 mm². Sáu cặp chi tiết chính cho giao thể tích 0 mm³ và các phép tách dọc trục 0,5 / 5 / 25 mm đều đạt. Đường chìa, chốt và bao dây Ø6 đã kiểm trong CAD. Bịt hai cửa chữ nhật và hai lỗ vít của gá cũ dưới hộp.
- Đọc lại STEP tổng có 90 khối đặc hợp lệ và sáu STL, mỗi STL kín, liên thông một thành phần và ở Z = 0 trong sai số 0,002 mm. Mở lại FreeCAD sau khi xuất ảnh, xác nhận tư thế lắp và bao hành trình kẹp ở 0%, 50%, 100% với khoảng tránh 12 mm so với bốn chi tiết chính. Bằng chứng trong `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V5/Kiem_Tra_CAD.json`, `Cac_Part_Thao_Roi.png` và `Ghep_Sat_RS00.png`. Chưa xác nhận dung sai và độ bền trên vật in.

- Rà thứ tự lắp VIVE Tracker 3.0 trên V5. Tracker che cả bốn đường chìa thẳng phía trên M3 × 12. Hộp che đường vào hốc vít 1/4″–20 từ dưới khi đế đã lắp. Kiểm bao chìa lục giác 2,5 mm trên bốn đầu vít với cán dài 58 mm, tâm cán cao hơn mặt đầu vít 4,5 mm, quét ±30° từ hướng ngang ra ngoài, hành trình 8,5 mm và nâng thêm 1,8 mm để đổi góc. Khoảng cách tối thiểu từ đường tâm cán tới VIVE là 2,25 mm và tới thành đế là 1,50 mm. Với bán kính bao 1,45 mm chỉ còn 0,05 mm sát đế. Đã bổ sung thứ tự lắp và giới hạn dụng cụ vào README của V5.

## Kiểm tra gá trượt VIVE và giao diện chuyển cụm M7 · V6 · 2026-11-30

- Gá VIVE giữ mặt tỳ, chốt chống xoay và vít 1/4″–20. Lượt đầu cữ cuối giao với mép đế 33,06 mm³ và đáy đai ốc M4 lấn vào ray 6,93 mm³. Dời cữ và nâng trục khóa. Bản cuối kiểm đế cùng tracker mỗi 3 mm trong 63 mm, giao thể tích 0 mm³. Kiểm hình bao dụng cụ thẳng Ø9 ở vít M4 và Ø5,4 ở bốn vít M3 khi đế đã được tháo.
- Đọc 1-O-CLIP, 2-M7-STATOR, 2-M6-ROTOR và RS00 từ `Assem1arm.STEP`. Sau căn hệ trục, sai khác cận hình học RS00 dưới 0,002 mm. Bản đầu nối rotor trực tiếp vào vành côn trả khối đặc không hợp lệ trong OCC. Sửa sang trụ nối quanh lỗ giữa và giữ khối hợp lệ trước phép gộp mặt đồng phẳng. Kiểm phần rotor gốc còn đủ thể tích. Đầu nhận lắp vào hộp bằng bốn M3 × 14.
- Hiệu chỉnh máng sau khi phát hiện clip gốc có tầm hướng kính lớn hơn 33,65 mm. Hạ hai đầu vít cổ, tách đường dây khỏi lối chìa dưới, và nối lại máng tiếp xúc gần thân motor trong khoảng X = 12–35 mm. Lượt thử nâng sau rút 6 mm còn vướng mặt ghép và thử rút 7 mm với vít cổ cũ còn giao 0,31 mm³. Bản cuối rút 7 mm rồi nhấc lên cho giao thể tích 0 mm³ tại các vị trí thử. Khe nhỏ nhất giữa máng với clip và stator lần lượt 0,25 và 0,65 mm. Đường chìa của ba khóa hướng kính được kiểm bằng bao Ø5,2.
- STEP tổng đọc lại có 96 khối hợp lệ. Tệp ghi dung sai và kích thước in ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V6/Kiem_Tra_CAD.json`. Chưa kiểm VIVE, ren khóa hướng kính OEM và cơ cấu lắp trên phần cứng.

## Kiểm tra mặt cắt và lắp ghép sau gia cường RS00 V7 · 2026-11-30

- Đo lát cắt dày 0,08 mm tại X = −22,6 mm, diện tích kim loại tăng từ 165,50 lên 580,57 mm². Ở X = −4 mm, máng in tăng từ 700,98 lên 979,02 mm², tương đương 39,7%. Các lát và đường dẫn dữ liệu nằm trong `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V7/Kiem_Tra_CAD.json`.
- Lượt cắt khối gia cường ban đầu trả hình rỗng khi đưa cả vỏ STEP của giắc nằm ngoài vùng bao vào phép Boolean. Tách phép cắt theo từng vùng có bao giao. Vật liệu thêm sau đó giao thân vít cổ 21,40 mm³. Bổ sung dao trụ Ø3,4 mm đi xuyên từ đáy hốc đầu vít. Bản cuối kiểm giá đỡ, các vít, dây và dụng cụ có giao thể tích 0 mm³.
- Kiểm tra cụm M7 ở 10 vị trí rút trong 7 mm và 8 cao độ khi nhấc. Giao thể tích với máng và đầu nhận đều 0 mm³ tại các vị trí thử. Khe nhỏ nhất tới clip 0,25 mm và tới stator 0,45 mm. Chưa thử tải hoặc lắp vật thật.

## Kiểm tra máng dựng lại theo thân vát · V8 · 2026-11-30

- Hai lượt thử dùng các tiết diện ngang trục motor vẫn thấy gờ tại chỗ nhập vai báng. Một lượt chỉ còn 1.228,31 mm² tại X = 12 mm. Bản cuối dùng ba tiết diện phẳng theo chiều cao, mặt hông vát và phần cắt mép phía hộp. Tại X = 12 mm đạt 1.372,88 mm², so với 1.386,04 mm² ở V7.
- Lát dày 0,08 mm ở X = 0 có diện tích 1.096,28 mm² so với 981,83 mm². Tại X = −19,5 qua đường chìa dưới đạt 1.099,28 mm² so với 1.241,33 mm² ở V7 và 978,58 mm² ở V6. Diện tích tỳ lên thân báng là 2.102,03 mm² so với 2.098,37 mm² ở V7.
- Kiểm tĩnh bốn vít hộp, hai vít cổ, ba đường chìa M7 và bao dây. Kiểm 10 vị trí rút theo trục trong 7 mm, 8 vị trí nhấc và bao RS00, không ghi nhận giao thể tích. Khe nhỏ nhất tới clip và stator lần lượt 0,25 mm và 0,45 mm. Đã đối chiếu ảnh trực tiếp với bản CAD cuối. Chưa kiểm lắp trên mẫu in và thử tải.

## Audit lắp báng và máng B601 · V9 · 2026-11-30

- Đo lại trực tiếp trên FCStd V8. Mỗi chốt Ø3 × 10 lấn vào máng 35,343 mm³, tương đương toàn bộ 5 mm đầu chốt. Đoạn bao chìa M7 Ø5,2 kéo dài từ khóa ra ngoài báng giao với gót 72,645 mm³. Vít thứ tư từ máng vào hộp giao 6,626 mm³ với bao dây Ø6. Phép kiểm V8 trước đó chỉ dùng chìa dài 65 mm và chưa đối chiếu từng chốt, từng vít với máng và dây.
- Lát hông ở hai phía của cao độ Z = −50,25 xác nhận một bậc nhô cạnh đường ráp. Tại X = −30 mm, nửa bề ngang thu đột ngột 0,342 mm trong độ cao 0,02 mm. So lại hình chiếu và mặt cắt để sửa biên tỳ quanh vai.
- Lượt sửa đầu giữ đường dây Ø9 sát hai hốc vít, tuy đã hết giao với vít nhưng vách mỏng nhất chỉ còn 0,228 mm. Lượt cuối dùng họng Ø7,1 cho bao dây Ø6 qua giữa hai hốc vít. Khi kiểm diện tích tiếp xúc cần trừ hai miệng lỗ chốt mà V8 đã lấp kín. File riêng của đầu nhận tái hiện phôi có bốn lỗ mồi để tarô M3 × 0,5 xuyên thay cho biểu diễn lỗ ren trong bản lắp.
- Kết quả V9 sau khi mở lại. Bậc thụt lớn nhất tại 12 vị trí lấy mẫu quanh vai giảm từ 0,342 về 0,000 mm. Diện tích tỳ báng–máng là 2.091,29 mm². Bó dây Ø6 cách vít thứ tư 2,306 mm, hai vách giữa đường dây và hốc vít đạt 1,400 mm. Đường chìa Ø5,2 dài 175 mm thông cả ba khóa hướng kính. Kiểm lắp chốt, mở ốp, rút M7 và trượt VIVE đạt ở các vị trí ghi trong JSON. STEP tổng đọc lại có 96 khối hợp lệ, cả bảy STL kín và mỗi tệp có một thành phần. File phôi bích có bốn lỗ mồi Ø2,50 xuyên, vít M3 × 14 vào bích 4,00 mm ở tư thế lắp. Bằng chứng và ảnh tại `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V9/`.

## Đường rút khi chuyển cụm M7 và mẫu ướm · V10 · 2026-11-30

- V9 kiểm ở độ cao lắp. Tại hành trình rút 7 / 7,5 / 8 mm, khe clip tới máng lần lượt 0,419 / 0,072 / 0 mm, với giao thể tích 0,713 mm³ ở 8 mm. Khe 0,25 mm khi lắp hết đo theo trục X, giữa hai mặt ở X = −13,75 và −13,50 mm. Khe tới thân RS00 là 0,55 mm.
- Lượt mở lòng dài đầu tiên lấy 1.211 mm³. Giảm chiều dài, bo mép cuối và giới hạn theo hình chiếu vùng trước clip, lượng bỏ cuối 849 mm³. Tại X = 12 / 14 mm, tiết diện V10 còn 1.151 / 1.217 mm² so với 1.373 / 1.466 mm² trên V9. Hai mặt tựa và vành tỳ sáu vít được kiểm. Ở 13 mm rút ngang V10 còn giao 17,45 mm³, do đó chọn 7–12 mm để nhấc.
- RS00 nhập từ STEP có cả vỏ hở. Cách chỉ dùng khối đặc bỏ sót các mặt, nên dùng hình trụ bảo thủ R28,57 mm, xác nhận mỗi vỏ có điểm trong trụ và khoảng hở tới mặt bên trụ là 0,070 mm. Mẫu thử được cắt từ máng, giữ 1.403,95 mm² mặt tỳ lên hộp và bốn chỗ bắt vít, thể tích mẫu bằng 51,2% máng đầy đủ. Chưa thử trên chi tiết thật.
- Đã hoàn tất kiểm V10 với 29 chi tiết chuyển giữa hai cụm và 39 chi tiết cố định trên tay cầm. Kiểm 49 vị trí theo trục từ 0 đến 12 mm, cùng 14 cao độ khi nhấc từ 7 / 8 / 9 / 10 / 11 / 12 mm, không ghi nhận giao thể tích tại các vị trí thử. Với bản robot gốc ở tư thế STEP, xét 241 chi tiết còn lại, không phát hiện va chạm trong 18 vị trí đưa thẳng vào từ 35 mm hoặc ba đường chìa Ø5,2. STEP tổng V10 mở lại với 96 khối hợp lệ. Ảnh, STL mẫu và hai biên bản JSON nằm ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V10/Kiem_Lap_M7/`.

## Nhận diện USB-CAN UTC-T01 · 2026-12-02

- `rtk lsusb`, `rtk udevadm info --query=property --path=/sys/class/net/can0` và `rtk ethtool -i can0` xác nhận USB ID `0c72:000c` (PCAN-USB trong cơ sở dữ liệu USB), tên khai báo `XCAN-USB` và driver `peak_usb`. Cổng `/dev/ttyACM0` thuộc Horco CMSIS-DAP theo `/dev/serial/by-id`.
- `rtk ip -details -statistics link show dev can0` báo MTU 16, trạng thái `DOWN/STOPPED`, RX/TX đều 0 khung. CLI `rtk .venv/bin/python -m b601.hw_probe check-iface` chạy thành công và thấy `can0`. `rtk sudo -n -l` báo cần mật khẩu. Chưa bật giao diện, chưa chạy thu khung và không phát lệnh CAN.

## Thu CAN thụ động qua UTC-T01 · 2026-12-02

- `can0` dùng `peak_usb`, CAN cổ điển MTU 16, `UP`, `LISTEN-ONLY`, 1 Mbit/s, điểm lấy mẫu 75%. Chạy `rtk .venv/bin/python -m b601.hw_probe passive-capture --iface can0 --duration 15` với đường dẫn xuất riêng. Bản ghi rỗng và công cụ báo `passed=false` vì thiếu phản hồi từ cả 6 khớp. Chưa xác nhận được ID kẹp.
- RX packet/TX packet trước và sau đều 0, RX dropped 25 → 26, lỗi RX/TX báo 0. Giá trị tải 0 trong summary được tính từ bản ghi rỗng và chưa xác nhận tải bus. Phiên đo không gửi lệnh CAN. [Tóm tắt](../artifacts/hardware/utc_t01_20261202/passive_capture.summary.json), [bộ đếm trước](../artifacts/hardware/utc_t01_20261202/can0-before.txt), [bộ đếm sau](../artifacts/hardware/utc_t01_20261202/can0-after.txt)

## Kiểm tra điều kiện thử riêng J7 · 2026-12-02

- SocketCAN còn `LISTEN-ONLY` ở 1 Mbit/s, RX/TX packet 0. Netlink liệt kê hỗ trợ `ONE-SHOT`. `sudo -n -l` báo cần mật khẩu. Chưa phát CAN. [Ánh xạ motor Seeed](https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/#motor-mapping-in-this-project)
- Đối chiếu codec ngoại tuyến xác nhận Type 0 GET_ID nhắm riêng ID 7. Hai bộ `test_robstride_can.py` và `test_hw_safety.py` đạt 10/10. `test_control_studio.py` dừng ở bước thu thập do `RealTasksTab` được import từ `b601.desktop_panels` nhưng thiếu trong module. Không dùng GUI để thử phần cứng.
- Khi `can0` chuyển sang chế độ phát/nhận, gửi một GET_ID (Type 0) và năm READ_PARAMETER (Type 17) nhắm riêng ID 7. Nhận 6/6 phản hồi, RX/TX packet đều 6, lỗi báo 0. Các giá trị đọc gồm góc 0,000460 rad, tốc độ 0,0370 rad/s tại mẫu đọc, điện áp 48,18 V, `run_mode=0` và `canTimeout=0`. Chưa có phép đo độ mở cơ khí tương ứng với góc này. Chưa gửi lệnh chuyển động, ENABLE hoặc ghi tham số. [Số liệu](../artifacts/hardware/utc_t01_20261202/j7_readback.json), [Định nghĩa tham số RobStride](https://github.com/RobStride/Python_Sample/blob/main/robstride_dynamics/protocol.py)

## Thử mở nhẹ kẹp J7 · 2026-12-02

- Người dùng xác nhận kẹp ban đầu đóng hết, tay máy đã được đỡ, hai má kẹp trống và nút dừng trong tầm tay. Góc đóng đo từ ba lượt đọc, trung vị 0,000345 rad. Chiều đặt dương dựa trên dải góc J7 và ví dụ của B601-RS. [Ví dụ J7 của SDK](https://github.com/LAN-GER/rebot_control/blob/main/examples/single_joint_adjust.py)
- Kiểm thử ngoại tuyến đường phản hồi bình thường và đường dừng khi tiêm lỗi. Khi thử thật, chỉ gửi CAN tới ID 7. Đọc lại watchdog tạm 200 ms theo thang firmware và giới hạn mô-men tạm 0,35 N·m trước ENABLE. Điểm đặt tăng tới 0,09 rad trong 0,65 s với zero tương đối theo góc đo ban đầu.
- Nhận 32 mẫu điều khiển trước khi dừng ở 0,613 rad/s (ngưỡng 0,45 rad/s). Mô-men phản hồi đỉnh trong pha điều khiển 0,255 N·m, không có cờ lỗi motor. Sau STOP, góc ổn định tăng 0,03988 rad (2,29°) theo encoder. Chưa đo độ mở giữa hai má. Motor trả `RESET`, đọc lại mô-men giới hạn gốc 1,0 N·m và `canTimeout=0`. Phép thử chưa hoàn tất bước đặt do giới hạn tốc độ. [Log CAN](../artifacts/hardware/utc_t01_20261202/j7_open_trial.json), [tóm tắt](../artifacts/hardware/utc_t01_20261202/j7_open_summary.json)

## Thử mở J7 với hành trình dễ quan sát · 2026-12-02

- Nhằm tăng hành trình so với lượt MIT, xác minh đường dừng và khôi phục với phản hồi mô phỏng danh định và tiêm lỗi. Đặt tạm riêng J7 ở CSP (chế độ 5), tốc độ đặt tối đa 0,16 rad/s, dòng 0,40 A, mô-men 0,35 N·m và watchdog 200 ms. Lượt đầu dừng trước ENABLE vì sai số đọc lại `loc_ref` vượt dung sai (10^{-5}) rad trong RESET. Đọc lại xác nhận `loc_ref` bằng giá trị encoder ở RESET. [Lượt chuẩn bị](../artifacts/hardware/utc_t01_20261202/j7_open_csp_trial.json)
- Lượt tiếp theo cho phép sai số 0,002 rad riêng khi kiểm điểm đặt ban đầu, rồi xác nhận lại các giới hạn sau ENABLE. Nhận 140 mẫu khi mở, bước góc đạt 0,32022 rad khi RUN, còn 0,31861 rad (18,25°) sau STOP. Đỉnh phản hồi 0,201 rad/s và 0,374 N·m vượt giá trị cài danh nghĩa nhưng dưới ngưỡng dừng ở máy chủ 0,45 rad/s và 0,45 N·m. [Log](../artifacts/hardware/utc_t01_20261202/j7_open_csp_retry.json)
- J7 báo RESET sau STOP. Log tự động báo lỗi khôi phục điểm đặt cũ vì `loc_ref` trong RESET bám vị trí hiện tại. Đọc lại độc lập xác nhận chế độ MIT, giới hạn tốc độ, dòng, mô-men và watchdog đều về giá trị gốc. Mọi khung phát nhắm riêng ID 7. [Tóm tắt và đọc lại](../artifacts/hardware/utc_t01_20261202/j7_open_csp_summary.json)

## Control Studio đọc encoder qua UTC-T01 · 2026-12-02

- Sửa lỗi import do thiếu `RealTasksTab`. Chế độ `--monitor-real` truy vấn riêng thanh ghi góc `0x7019` bằng Type 17, không mở khóa phát lệnh điều khiển. Định vị mô hình bằng góc theo cấu hình và đồng bộ cả hai má kẹp trong MuJoCo.
- Trên Ubuntu, socket độc lập ghi 119 yêu cầu và 119 phản hồi từ ID 1–7 trong cửa sổ thu khi khởi động. Không ghi nhận loại khung khác. Xác nhận cửa sổ X11 đang hiển thị `can0 · 7/7 encoder`, giá trị J1–J7 và khóa điều khiển. [Ảnh cửa sổ](../artifacts/hardware/utc_t01_20261202/control_studio-monitor.png), [gói CAN](../artifacts/hardware/utc_t01_20261202/control_studio-monitor_can.json)
- `tests/test_control_studio.py`, `tests/test_robstride_can.py` và `tests/test_hw_safety.py` đạt 17/17. Ca hồi quy xác nhận loại phản hồi sai địa chỉ, thiếu dữ liệu và thao tác mở khóa lực, đồng thời kiểm tra ánh xạ cả hai má kẹp. Dấu/zero hiện vẫn theo cấu hình mặc định.

## Kiểm tra trước điều khiển J1–J6 · 2026-12-02

- Chỉ gửi Type 17 tới J1–J6 từ host chẩn đoán riêng. 36/36 phản hồi có đủ góc, tốc độ, điện áp, chế độ cấu hình, watchdog và giới hạn mô-men. Điện áp từng motor 47,37–48,40 V, CAN không tăng lỗi. Giá trị watchdog `canTimeout=0` trên cả 6 drive. Giá trị chế độ đọc từ thanh ghi là 0 (MIT).
- Góc đọc gần 0 không xác định chiều và mốc cơ khí. Tất cả J1–J6 hiện `verified=false`. `HardwareSession._send_enable_frames` duyệt toàn bộ J1–J6, kể cả khi chọn profile thử một trục. Chưa mở cấp lực hoặc ghi tham số. [Số liệu](../artifacts/hardware/utc_t01_20261202/arm_j1_j6_readiness.json)

## Kiểm thử chế độ Nhích khớp thật · 2026-12-02

- Chế độ nhích dùng CSP qua RobStride Type 18. Điểm đặt ±1°, giới hạn tốc độ cấu hình tối đa 0,10 rad/s, mô-men thử theo profile 3,0/1,5 N·m hoặc thấp hơn nếu drive cấu hình thấp hơn. Watchdog tối đa 200 ms được đọc lại. Tạm dừng truy vấn encoder nền trong lúc nhích. Khi mất xác nhận STOP, khóa lần thử kế tiếp và không tiếp tục truy vấn. [RobStride Python SDK](https://github.com/RobStride/Python_Sample/blob/main/README.md#api-overview)
- 21/21 đạt trong `tests/test_axis_jog.py`, `tests/test_control_studio.py`, `tests/test_robstride_can.py` và `tests/test_hw_safety.py`. Phản hồi mô phỏng kiểm tra địa chỉ một trục, dấu đảo, chặn khớp chưa hiệu chuẩn, hủy giữa bước, xác nhận STOP, khôi phục tham số và xử lý mất STOP.
- Khi mở GUI trên Ubuntu với UTC-T01, ghi được 112 yêu cầu và 112 phản hồi góc, đủ ID 1–7, không có khung loại khác trong đoạn thu. Các nút bước hiện bị khóa do chưa xác minh dấu/zero J1–J6. Chưa kiểm chứng chuyển động của chế độ này trên robot thật. [Ảnh GUI](../artifacts/hardware/utc_t01_20261202/control_studio-real_jog.png), [gói CAN](../artifacts/hardware/utc_t01_20261202/control_studio-real_jog_can.json)

## Kiểm thử lựa chọn HAC DE trong Control Studio · 2026-12-02

- Trên giá đỡ, mô hình HAC danh nghĩa coi các khớp khác cố định, dùng luật khóa C++17 và không dùng bộ quan sát tải. Sau preflight, máy tính gửi Type 1 với Kp/Kd bằng 0. Dùng chung giao dịch watchdog, giới hạn, STOP và khôi phục tham số với Servo CSP. Kiểm tra độ mới phản hồi trong vòng HAC. [RobStride Python SDK](https://github.com/RobStride/Python_Sample/blob/main/README.md#api-overview)
- Kiểm thử tập trung 22/22 đạt. Ca với lõi HAC/Pinocchio và drive CAN mô phỏng xác nhận mô-men khác 0 có đúng dấu của trục đảo, không vượt trần phát đã cấu hình ngoài sai số lượng tử, chỉ phát tới ID đã chọn, STOP và khôi phục sau khi hủy. Ca GUI xác nhận HAC cần dấu/zero đủ sáu khớp.
- Khởi động GUI với HAC DE trên máy đang nối UTC-T01. Thu 154 yêu cầu đọc góc với 154 phản hồi từ ID 1–7. Không ghi nhận loại khung khác. Cả hai nút nhích khóa và thanh công cụ đồng bộ HAC DE. Chưa có kiểm thử chuyển động HAC DE trên robot thật. [Ảnh GUI](../artifacts/hardware/utc_t01_20261202/control_studio-hac_de.png), [đối chiếu CAN](../artifacts/hardware/utc_t01_20261202/control_studio-hac_de_can.json)

### Lối tắt Desktop của Control Studio · 2026-12-02

- Tệp `B601-RS-Control-Studio.desktop` trên Desktop đạt `desktop-file-validate`, có quyền thực thi và metadata `trusted` khi Desktop Icons NG đang hoạt động. Phép thử mở qua `gio launch` hiển thị cửa sổ Control Studio, nhận 203 phản hồi từ ID 1–7 và chỉ ghi nhận khung đọc encoder. Khóa phiên của lối tắt đang được giữ bởi app đang chạy.

### Mẫu encoder J1 trước đối chiếu zero · 2026-12-02

- Nghe độc lập trên can0 khi Control Studio chạy từ lối tắt. Nhận 12 mẫu J1 trong 1,2 s, trung vị +0,3699°, dải +0,3638° đến +0,3784°. Cả 168 khung quan sát đều là Type 17. Chưa xác minh tư thế cơ khí hoặc chiều quay, chưa sửa cấu hình khớp. [Số liệu J1](../artifacts/hardware/utc_t01_20261202/j1_calibration_baseline.json)

## Kiểm tra thanh điều khiển robot thật · 2026-12-02

Trước khi sửa, cửa sổ từ Desktop hiển thị “Chỉ đọc (Passive)” và khóa cả hai ô chọn dù thẻ nhích đang chọn J6/HAC. Sau khi sửa, kiểm tra sự kiện chọn trên các widget Tk của chính cửa sổ khởi động lại từ lối tắt. Chuyển qua lại Quan sát/Nhích, Servo/HAC, chọn J6, mở đúng trình sửa joint6 và kiểm tra nút Lưu nằm trong khung. Giữ dữ liệu hiệu chuẩn gốc. Trong phép thử ghi nhận 253 khung CAN, tất cả Type 17. GUI nhận 7/7 encoder và báo J6 chưa xác minh dấu/zero. Bộ kiểm thử GUI, jog, CAN codec và khóa phần cứng đạt 23/23. [Kết quả trên cửa sổ đang chạy](../artifacts/hardware/utc_t01_20261202/control_studio_toolbar.json)

## Chẩn đoán và ổn định HAC DE phần cứng (`J2/J3`) · 2026-12-02

- **Bối cảnh:** Khi thử chạy chế độ HAC DE trên tay máy thật, người dùng ghi nhận rung động mạnh và vận tốc tăng cao khiến `J2/J3` tự ngắt. Đồng thời rà soát tiến trình cho thấy `b601.desktop` đang chạy bản `15:59` trước khi vá debounce/banner lỗi và container `b601-real-ros` bị kẹt `HAC DE dừng do invalid_reference`.
- **Thử nghiệm đối chiếu trên MuJoCo tắt ma sát khớp (`dof_damping = 0`, tải `0 kg`) + trễ vòng CAN mô phỏng:**
  - *Cấu hình cũ* (`corr_scale=0.5`, `drive_kd=(3,3,3,0.8,0.6,0.5)`, `ramp_acc=4.0 rad/s²`, không LPF): tại tư thế gập `ZERO` với chu kỳ `12 ms` (`delay=2`), `tail_rms(J2,J3) = (0.057, 0.202) rad/s` (`max_all = 1.15 rad/s`); tại `16 ms` và `20 ms` (`delay=2`), vòng nổ thành `STOP(state_fault)` ở `t = 0.67 s` và `0.38 s` (`max_dq > 2.0 rad/s`). Khi mô phỏng `torque_cap = 2.6 N·m` (trước khi vá `0x7018`), rơi `STOP(state_fault)` sau `0.12 s` ở `J3 = 2.07 rad/s`.
  - *Cấu hình mới trong [axis_jog.py](../b601/axis_jog.py)* (batch CAN TX→RX, `HOLD_HAC_RAMP_ACC_RAD_S2 = 1.2 rad/s²`, `HOLD_HAC_DRIVE_KD = (5.0, 7.0, 6.0, 1.8, 1.2, 0.8)`, `HOLD_HAC_CORR_SCALES = (0.38, 0.38, 0.30, 0.25, 0.35, 0.25)`, LPF vận tốc `τ = 12 ms`, slew `180/90 N·m/s`, và phanh động học mượt trong `freeze_all()`): được kiểm chứng ở chu kỳ `12 ms` trên mô hình MuJoCo tắt ma sát trong [test_axis_jog.py](../tests/test_axis_jog.py) (`max_dq < 0.60 rad/s`, `tail_rms(J2,J3) < 0.04 rad/s`, bám đích trong `0.015 rad`). Trước đó hai điểm quét lân cận `A`/`B` đạt `tail_rms <= (0.0121, 0.0063) rad/s` qua dải `4–20 ms`.
- **Kết quả kiểm thử tự động (MuJoCo + giả lập CAN, chưa chạy lại có tải trên robot thật):** 7 bộ kiểm thử (`test_axis_jog.py`, `test_control_studio.py`, `test_real_trajectory.py`, `test_virtual_can_plant.py`, `test_hw_safety.py`, `test_robstride_can.py`, `test_sim_link.py`) đạt **56/56 ca** (`33.84 s`), gồm 2 ca mới trong [test_axis_jog.py](../tests/test_axis_jog.py) (`test_axis_hold_hac_de_batch_tx_rx_and_freeze_no_invalid_ref` và `test_axis_hold_hac_de_mujoco_delayed_j2_j3_no_oscillation`). Chưa chứng minh trực tiếp trên tay máy thật; không sửa `FROZEN_FILES` hoặc `configs/b601_rs_bringup.json`.

## Thử nghiệm hiện trường & vá chính sách giữ khi lỗi CAN/mềm · 2026-12-02

- **Hiện trường (`16:30:00–16:31:16`, [control_studio.log](../artifacts/hardware/control_studio.log)):** `ENABLED cả 6 khớp J1–J6 (HAC DE)` giữ thành công `52 s`, sau đó `J4 · CAN ID 4 không trả lời` (`16:30:52`) kích `_fault_release_axis` gửi `STOP` nhả trục và kéo theo `J2`/`J5`; ngay sau đó `HAC DE dừng do invalid_reference` (`16:30:53`) do độ võng `2,3° > 0,025 rad` trên `J3` đang gánh `+5,17 N·m`, làm tắt cả nhánh phát giữ lẫn poll `0x7019` (`can0` về `0 TX/RX`, `pcan_usb` ghi `RX dropped: 26`).
- **Sửa lỗi & kiểm chứng giả lập:** bổ sung `HOLD_HAC_TX_GAP_S = 150 µs`, bỏ `_fault_release_axis()` (thay bằng `_latch_fault_hold()` giữ trọng lực + giảm chấn trong `MotorMode.RUN`, tuyệt đối không tự gửi `STOP`), bỏ `raise RuntimeError` khi `ArmLoop` báo `invalid_reference`, và tách poll `0x7019` độc lập khỏi lỗi step. Bộ 7 test suites sau sửa đạt **58/58 ca** (`31.98 s`); chưa thử lại trên tay máy thật.

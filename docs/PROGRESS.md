# Trạng thái dự án B601-RS

**Checkpoint 2026-11-27.** Đã hoàn tất benchmark độc lập HAC thích nghi tải 0–5 kg trong MuJoCo. Kiểm tra CAN và xác minh robot thật thuộc giai đoạn phần cứng sau. Workspace gốc không có Git.

## Mốc 1 · Nguồn và mô hình

- Đã khóa revision Seeed của bản RS, tải URDF/MJCF/mesh cùng BOM và xác nhận ánh xạ J1–J6, trục, quán tính, giới hạn và actuator trong MuJoCo. [Nguồn và mô hình](MODEL.md).
- Đối chiếu MuJoCo–Pinocchio, truyền momen, bão hòa và ba bước tích phân đạt. Lần đầu phát hiện chồng mesh tại mặt lắp đế, đã sửa riêng cặp đế–khớp 1 và chạy lại. [Báo cáo đạt](../artifacts/model_audit.json), [lần đầu](../archive/artifacts/model_audit_initial_contact.json).
- Kẹp cố định tại vị trí gốc. Momen, tốc độ đổi momen và giới hạn tham chiếu theo cấu hình mô phỏng, tải là khối lượng giả định.

## Mốc 2 · Tầng trên và HAC tham chiếu

- Servo vị trí và HAC nhận cùng bản tin thời gian, `q_d, dq_d, ddq_d` và trả trạng thái, sai số, momen yêu cầu/thực dùng. Cả hai đã chạy qua quỹ đạo khớp, đường thẳng Cartesian, mất/cũ/sai lệnh. Có kiểm thử biên chuyển đoạn, IK ngoài tầm và bảo vệ dữ liệu lệnh.
- Bảng luật ngôn ngữ, lượng hóa HA và nội suy được kiểm tra tại mọi nút, đơn điệu, đối xứng, liên tục và trung hòa. Đối chiếu Python–C++ qua 10.000 cặp đầu vào cho mỗi trong hai cấu hình. [Thiết kế HAC](HAC.md).
- Kiểm kê `VLA/` thấy tài liệu nghiên cứu, chưa có pipeline chạy được. Hai backend chạy chung đường TCP qua CLI. [Servo vị trí](../artifacts/demo_position.json), [HAC đã tuning](../artifacts/demo_hac.json).

## Mốc 3 · Tuning offline

- Đã hoàn thành nhánh chỉ luật, chỉ ngữ nghĩa, kết hợp và hai đối chứng với 36 lượt trên cùng bộ ca cho mỗi nhánh tuning. Cấu hình chọn `hac_combined` sửa 8 ô và ba hệ số ngữ nghĩa. Lịch sử lưu seed, miền cố định, mã băm và điểm từng ca. [Kết quả tuning](../artifacts/tuning.json).

## Mốc 4 · Benchmark

- Cả sáu cấu hình đạt 8/8 ca trong miền, dùng tập độc lập seed 60401–60409. HAC kết hợp đạt RMSE trung bình 0,00535 rad và 7,57 mm, so với 0,00830 rad và 12,28 mm của HAC gốc. PD momen đạt 0,00455 rad và 6,30 mm. Ca quá tải 6 kg làm mất bám và tự tiếp xúc. [Báo cáo với kết quả âm và giới hạn](BENCHMARK.md).

## Mốc 5 · HAL mô phỏng và chuẩn bị phần cứng

- Tách lõi khỏi bộ mô phỏng bằng giao diện động lực học. Đã replay kiểm thử mẫu sai thứ tự/cũ/hỏng và kẹp biên momen, tốc độ đổi momen. Lần chạy khép Goal đạt 21 ca trong phạm vi mô phỏng và HAL. [Log kiểm thử](../artifacts/simulation_tests.log).
- Kế hoạch thử phần cứng và ghi chép CAN đã có được lưu để dùng ở giai đoạn sau. Thử nghiệm có cấp lực cần điều kiện an toàn và ủy quyền riêng. [Kế hoạch HAL/phần cứng](HARDWARE.md).

## Mốc 7 · HAC thích nghi tải 0–5 kg và sàng lọc quỹ đạo

- Đã triển khai bảng luật riêng từng khớp, nội suy theo tải ước lượng và bộ quan sát từ trạng thái đo cùng momen actuator đã áp dụng. Giữ chu kỳ 4 ms, giới hạn momen và miền HAC cũ. Có kiểm thử lượng hóa HA cho 7×7, 9×9 và 11×11. [Thiết kế](ADAPTIVE_HAC.md).
- Đã khóa các ca tuning, lựa chọn và kiểm thử độc lập với seed khác nhau. Cả 45 quỹ đạo dương qua sàng lọc. Tỷ số momen tham chiếu cao nhất ở tập độc lập là 83,49% trần mô phỏng. HOME ở 5 kg cần 29,38 N·m tại J3 và 13,10 N·m tại J4, vượt trần 20 và 8 N·m. [Biên bản sàng lọc](../artifacts/adaptive/preflight.json).
- Pilot đầu phát hiện mất bám J4 khi khởi động với 5 kg. Sau khi rút ngắn thời gian nhận dạng tải, cùng ca chạy hết với 14,98 mm RMSE TCP và vào dải ±0,5 kg sau 0,112 s. Đây là kết quả pilot trước tuning. [Kết quả pilot đầu](../archive/artifacts/adaptive/pilot.json).

## Mốc 8 · Tuning nhãn luật và khóa cấu hình

- Hoàn tất 96 ứng viên trong mỗi nhánh một bảng, sáu bảng cố định, sáu bảng có feedforward theo ước lượng và 18 bảng thích nghi. Mỗi nhánh dùng cùng bảy ca tuning và năm ứng viên tốt nhất chạy đủ 16 ca lựa chọn. [Log](../artifacts/adaptive/tuning.log), [cấu hình khóa](../artifacts/adaptive/locked.json).
- Bản thích nghi 7×7 đạt 16/16 ca chọn, đủ bốn chuyển tải, giảm 98,08% RMSE TCP tương đối so với sáu bảng cố định trên tập chọn có tải. Sáu bảng có feedforward theo ước lượng cũng đạt 16/16 và có điểm tổng hợp thấp hơn bản thích nghi. Chọn 7×7 theo tiêu chí đã chốt, chưa cần mô phỏng bổ sung 9×9 và 11×11. Benchmark độc lập đã bắt đầu từ cấu hình khóa.

## Mốc 9 · Benchmark độc lập và bàn giao HAC thích nghi

- HAC thích nghi đạt 22/22 ca độc lập, gồm ba dạng chuyển động ở 5 kg và cả bốn chiều đổi tải khi tay đang chạy. Ước lượng vào dải ±0,5 kg trong 0,128–0,140 s sau đổi tải. TCP RMSE trung bình ca có tải là 2,303 mm, giảm 98,35% so với sáu bảng cố định. Sáu bảng cố định có bù tải cũng đạt 22/22 với 1,734 mm. [Báo cáo và cách tái lập](ADAPTIVE_HAC.md).
- Ca HOME 5 kg bị sàng lọc và khi cố tình chạy có mất bám, tự tiếp xúc. Trong các ca dương, hai ca chạm trần J4 trong chốc lát và một số đoạn vượt momen định mức. Cả 115 vết của năm backend được kiểm tra lại từ NPZ, cùng tính đơn điệu, trung hòa, đối xứng và liên tục của các mặt luật khóa. [Kiểm chứng](../artifacts/adaptive/verification.json), [vết](../archive/artifacts/adaptive/benchmark_traces.npz).
- Có lệnh demo thích nghi qua giao diện dùng chung, kết quả Cartesian 5 kg và các hình mặt luật J1–J6. Bộ kiểm thử mô phỏng đạt 29 ca. [Demo](../artifacts/adaptive/demo_cartesian_5kg.json), [bảng luật](../artifacts/adaptive/rules.md), [đồ thị đổi tải](../artifacts/adaptive/load_changes.png), [log kiểm thử](../artifacts/adaptive/simulation_tests.log).

## Thăm dò mô phỏng VLA · 2026-11-27

- Scene gắp B601-RS từ nguồn đã nạp trong MuJoCo 4.0.1. Hai góc `overhead_rgb` và `wrist_rgb` xuất RGB-D 320 × 240 ở tư thế reset. Kẹp mở rồi khép không tải với hành trình khớp dẫn động từ 24,98 xuống 3,02 mm. Kiểm thử tầng trên hiện có đạt 14 ca. [Kết quả](../artifacts/vla_scene_smoke.json), [điều kiện thử](EXPERIMENTS.md#m07--kiểm-tra-scene-gắp-cho-vla--2026-11-27).
- Đã xuất ảnh MuJoCo tại tư thế reset với góc toàn cảnh, RGB trên cao và RGB-D cổ tay. [Ảnh scene gắp](../artifacts/vla_scene_preview.png).
- Bước tiếp theo đề xuất là một lượt gắp–đặt khối xanh từ scene này, dùng bộ sinh quỹ đạo theo kịch bản và ghi đồng bộ RGB-D, trạng thái, hành động và kết quả. Bản mô hình kiểm chứng HAC khóa kẹp, còn blueprint VLA mô tả B601-DM. Smoke test này sử dụng B601-RS và chưa có rollout gắp–đặt.

## Bảng điều khiển desktop và MoveIt · 2026-11-27

- Đã tạo mục **B601-RS MuJoCo** trong menu ứng dụng. GUI có điều khiển khớp và kẹp, ba góc camera, demo quỹ đạo, nhật ký và nút mở/dừng MoveIt/RViz. Điều khiển cục bộ và phiên MoveIt dùng hai phiên mô phỏng riêng.
- Tích hợp ROS 2 Jazzy trong Docker với cấu hình B601-RS của Seeed. MoveIt lập và thực thi quỹ đạo qua action tại backend MuJoCo; RViz nhận trạng thái sau bước mô phỏng. Kiểm chứng action MoveIt và action kẹp đạt. Bàn và vật chưa được nối vào scene lập kế hoạch. [Kết quả](../artifacts/desktop/ros-e2e.log), [cách mở](../README.md#bảng-điều-khiển-desktop).

## Co giãn GUI, ghi CSV và đồ thị · 2026-11-28

- Camera giữ tỷ lệ khi cửa sổ co giãn. Có đồ thị góc đo, góc tham chiếu, vận tốc và mômen; chọn từng khớp hoặc cả sáu. Ghi CSV phiên MuJoCo cục bộ ở 50 Hz và xuất riêng toàn bộ vết demo ở nhịp gốc. Phiên ROS 2/RViz đang chạy là nguồn riêng.
- Kiểm tra co giãn 780 × 540 và 1380 × 860, ghi/dừng/đặt lại CSV, chuyển giữa dữ liệu trực tiếp và demo. 33 kiểm thử dự án đạt. [CSV trực tiếp](../artifacts/desktop/telemetry-ui-check.csv), [CSV demo](../artifacts/desktop/demo-ui-check.csv), [đồ thị kiểm tra](../artifacts/desktop/telemetry-plots-check.png).

## Đồng bộ app, RViz và MuJoCo · 2026-11-28

- Phiên MoveIt nhận trạng thái MuJoCo đang xem và là nơi duy nhất chạy vật lý trong thời gian kết nối. App nhận trạng thái qua socket Unix để dựng camera, đồ thị và CSV, đồng thời gửi lệnh khớp/kẹp, tạm dừng và đặt lại. RViz nhận khớp đo và marker của bàn, ba vật và ba vùng đích. Khi Dừng, app giữ trạng thái mô phỏng cuối để tiếp tục cục bộ.
- Kiểm chứng hai chiều qua action MoveIt và thao tác app, 16 marker khớp với scene, 179 mẫu CSV cách 20 ms và 34 kiểm thử dự án đạt. Marker bàn/vật trong RViz dùng để hiển thị. [Kết quả](../artifacts/desktop/shared-rviz-check.json), [CSV đồng bộ](../artifacts/desktop/shared-rviz-telemetry.csv).

## So sánh HAC, PID và Mamdani trong MuJoCo · 2026-11-28

- Đã triển khai PID mômen có tích phân và chống windup, cùng fuzzy Mamdani sáu bảng tam giác với giải mờ trọng tâm. Tính trọng tâm được đối chiếu bằng tích phân số. Bộ kiểm thử mô phỏng đạt 32 ca trong phạm vi không chạy CAN. [Log](../artifacts/feedback_compare/tests.log).
- Đã khóa bốn nhánh PID và Mamdani sau 96 ứng viên mỗi nhánh. Lần tiếp tục đọc lại toàn bộ checkpoint để khép lượt chọn còn thiếu của Mamdani có bù tải. [Log tuning](../archive/artifacts/feedback_compare/tuning.log), [cấu hình khóa](../artifacts/feedback_compare/locked.json).
- Đã hoàn tất benchmark cùng 22 ca đánh giá và ca âm HOME 5 kg. PID có bù tải đạt TCP RMSE thấp nhất ở các ca có tải, 1,207 mm. HAC sáu bảng có bù tải đạt 1,734 mm với tốc độ đổi mômen RMS thấp hơn PID có bù tải, 25,61 so với 31,91 N·m/s. Mamdani có bù tải đạt 1,811 mm. PID thuần đạt 22/22 với 4,104 mm. Xác minh RMSE từ đủ 161 vết. [Đồ thị](../artifacts/feedback_compare/comparison.png), [benchmark](../artifacts/feedback_compare/benchmark.json).
- Phép thử chẩn đoán trên ba ca 5 kg và bốn ca chuyển tải cho thấy chênh lệch độ bám phần lớn đi theo độ dốc phản hồi quanh trung hòa của cấu hình đã khóa. Đặt Ki = 0 với PID giữ nguyên P/D đạt 1,855 mm. Dùng độ dốc P/D từ HAC đạt 2,710 mm, gần HAC gốc 2,864 mm. [Kết quả chẩn đoán](../artifacts/feedback_compare/diagnostic.json).

## Tuning lại mặt luật HAC theo từng khớp · 2026-11-28

- Triển khai HAC sáu bảng 7×7 với lượng hóa trục vào riêng cho từng khớp. Giữ nguyên miền vật lý, lượng hóa đầu ra, bù tải và actuator. Đối chiếu bản tái tạo cấu hình cũ, suy luận chính xác tại nút luật, phản đối xứng và độ dốc quanh điểm trung hòa. [Kiểm thử](../artifacts/hac_refine/focused_tests.log).
- Đã sàng lọc tập độc lập mới seed 671450–671471. Cả 22 ca dương đạt qua sàng lọc, tỷ số momen tham chiếu cao nhất 83,63% trần. HOME 5 kg vẫn bị loại. Đang tuning và khóa cấu hình trước khi chạy các ca này. [Sàng lọc](../artifacts/hac_refine/preflight.json).
- Lượt pilot tìm được cấu hình bám sát hơn nhưng đưa phần lớn shortlist vượt ngân sách tốc độ đổi mômen. Dừng sau khi lưu 80 ứng viên và đưa chi phí vượt ngân sách vào ngay khi xếp hạng ứng viên trên tập tuning. Chưa chạy dữ liệu độc lập ở mốc này. [Checkpoint pilot](../archive/artifacts/hac_refine/pilot_checkpoint.json).
- Đã hoàn tất 96 ứng viên và kiểm thử mô phỏng 34 ca. Trên tập lựa chọn, các ứng viên mới giảm TCP RMSE từ 1,746 xuống 1,058–1,153 mm nhưng đều vượt ngưỡng tốc độ đổi mômen trung bình 31,98 N·m/s. Ứng viên gần nhất đạt 32,07 N·m/s. Dừng lần chạy kế tiếp trước khi có kết quả độc lập và tìm thêm quanh các ứng viên sát biên. [Lựa chọn ban đầu](../archive/artifacts/hac_refine/selection_initial.json), [kiểm thử](../artifacts/hac_refine/tests.log).
- Đã thử thêm 22 biến thể cục bộ. Cấu hình khóa đạt 16/16 trên tập chọn, RMSE 1,099 mm, RMS tốc độ đổi mômen 31,81 N·m/s. [Cấu hình khóa](../artifacts/hac_refine/locked.json).
- Benchmark 22 ca độc lập mới đạt 22/22. HAC mới giảm RMSE TCP các ca có tải 32,0% so với HAC cũ (1,192 so với 1,752 mm), đồng thời thấp hơn PID có bù tải trên tập này (1,297 mm). PID bám tốt hơn ở ba ca tải cố định 5 kg. Đã đối chiếu hash và RMSE của 69 vết, chạy demo 5 kg bằng cấu hình khóa. [Benchmark](../artifacts/hac_refine/benchmark.json), [đồ thị](../artifacts/hac_refine/comparison.png), [demo](../artifacts/hac_refine/demo_cartesian_5kg.json).

## Tối ưu nhãn luật và ngữ nghĩa bằng hai thuật toán · 2026-11-28

- So sánh tìm kiếm tọa độ với Differential Evolution trên cùng 64 ứng viên mỗi nhánh, tập riêng cho tuning, lựa chọn và kiểm thử. Cả hai trực tiếp thử nhãn tại bốn cặp ô phản đối xứng quanh trung hòa, đồng thời được tinh chỉnh trọng số gia tử từng trục vào. Giữ các luật vùng ngoài, bù tải và giới hạn actuator. [Mã và checkpoint](../b601/hac_optimize.py).
- Đã sàng lọc 8 ca tuning, 12 ca chọn và 22 ca độc lập. Bốn ca 5 kg thiếu dự phòng tại J2 được sửa tư thế đầu từ kết quả động lực học nghịch. Tất cả ca dương sau sửa đạt, HOME 5 kg vẫn bị loại. [Báo cáo sàng lọc](../artifacts/hac_optimize/preflight.json).
- Đã khóa ứng viên Differential Evolution từ tập lựa chọn. Trên tập độc lập, hai thuật toán và các đối chứng đều đạt 22/22. DE đạt 1,174 mm trung bình ở 19 ca có tải, giảm 7,2% so với HAC trước tối ưu. Ở ba ca cố định 5 kg, giảm 12,2% xuống 1,513 mm. Tìm kiếm tọa độ đạt 1,205 mm và 1,584 mm. Đã kiểm tra 92 vết và chạy demo 5 kg bằng cấu hình DE. [Đồ thị](../artifacts/hac_optimize/comparison.png), [bảng luật và cấu hình](../artifacts/hac_optimize/locked.json), [benchmark](../artifacts/hac_optimize/benchmark.json).

## Báo cáo LaTeX và video MuJoCo · 2026-11-28

- Báo cáo tiếng Việt 13 trang gồm kiểm chứng mô hình, bộ quan sát tải, HAC, các giai đoạn tuning, đối chứng PID/Mamdani, benchmark DE và phụ lục sáu bảng luật. Bảng số liệu được trích tự động từ hiện vật benchmark. Biên dịch sạch bằng LuaLaTeX và kiểm tra hiển thị cả 13 trang. [PDF](../artifacts/hac_report/HAC_B601_RS.pdf), [gói LaTeX có đủ hình](../artifacts/hac_report/HAC_B601_RS_LaTeX.zip).
- Đã chạy lại ba ca cố định 5 kg và ca Cartesian đổi 2,5 lên 5 kg bằng cấu hình DE khóa. Vết khớp, TCP và tải ước lượng tái hiện kết quả lưu. Video có ba góc đồng bộ và một ô tín hiệu. Phát 0,66×, tổng 557 khung ở 24 fps, 23,21 s. Đã giải mã kiểm tra đủ khung của bốn clip và video gộp. [Video gộp](../artifacts/hac_report/video/HAC_B601_RS_multi_view.mp4), [manifest](../artifacts/hac_report/video/manifest.json).

## Quỹ đạo dài ở tầm xa và gần biên · 2026-11-28

- Ba ca mới với cấu hình DE đã khóa. Số 8 không gian đạt tầm ngang TCP 0,699 m. Ca quét 7 đoạn có đường TCP thực 5,584 m và cách cận J1 gần nhất 0,120 rad. Ca đổi tải 2,5 lên 5 kg chạm 88,4% trần tại J4 và ước lượng vào dải ±0,5 kg trong 0,136 s. Ba ca hoàn thành, 0 tick tự tiếp xúc và không vượt trần actuator hoặc slew. Thời gian vượt định mức ghi theo khớp. [Benchmark](../artifacts/hac_extended/benchmark.json), [đồ thị](../artifacts/hac_extended/boundaries.png).
- Video mới gồm 1.346 khung ở 24 fps, tổng 56,083 s, phát đúng tốc độ mô phỏng. Hai ca quét rộng có góc nhìn từ trên xuống. Báo cáo LaTeX bản 14 trang bổ sung quỹ đạo, kết quả, đồ thị và giới hạn. Bộ kiểm thử mô phỏng đạt 36 ca. [Video](../artifacts/hac_extended/video/HAC_B601_RS_extended.mp4), [PDF](../artifacts/hac_extended/HAC_B601_RS_extended.pdf), [nguồn LaTeX](../artifacts/hac_extended/HAC_B601_RS_extended_LaTeX.zip).

## Bản đồ tải–tầm với và số 8 trong ngân sách mômen · 2026-11-28

- Giữ HAC DE đã khóa. Đường số 8 tải 0,75 kg giữ 18 s chuyển động, đạt tầm ngang TCP 0,533 m, RMSE 2,102 mm và đỉnh 98,0% mômen định mức, với 0 tick tự tiếp xúc. [Benchmark](../artifacts/torque_workspace/benchmark.json), [đồ thị](../artifacts/torque_workspace/figure_eight.png), [video](../artifacts/torque_workspace/so_8_trong_ngan_sach_momen.mp4).
- Sàng lọc 49.152 tư thế, giữ 33.194 tư thế. Tầm ngang xa nhất quan sát được khi chỉ xét trọng lực lần lượt là 0,555 / 0,498 / 0,355 / 0,275 m ở tải 0,75 / 1,25 / 2,5 / 5 kg. Bản đồ là kết quả lấy mẫu trong MuJoCo, với hướng dụng cụ thay đổi và J1 cố định khi lấy mẫu. [Bản đồ](../artifacts/torque_workspace/workspace.png), [tư thế kiểm chứng](../artifacts/torque_workspace/workspace.json).
- Kiểm tra lại bằng mô hình tải riêng tại bốn tư thế xa nhất, sai khác mômen giữ tĩnh tối đa dưới 1,1 × 10⁻¹⁴ N·m. Cả ba đường dài cũ có đoạn riêng trọng lực đã vượt ngưỡng. Đường quét 1,25 kg và đường đổi lên 5 kg cần chỉnh hình học nếu áp cùng ngân sách. [Đối chiếu](../artifacts/torque_workspace/verification.json).

## Gắp–đặt MoveIt/MuJoCo với servo góc và HAC DE · 2026-11-28

- MoveIt lập hai đoạn tiếp cận và chuyển khối 50 g khi bàn và ba vật có hình học va chạm. Đoạn chuyển kiểm tra khối gắn vào kẹp trong scene lập kế hoạch. Thử chèn hộp tại TCP làm tư thế ban đầu chuyển từ hợp lệ sang va chạm. MuJoCo thực thi đoạn hạ, kẹp, nâng, chuyển, nhả và rút, vật di chuyển bằng tiếp xúc hai ngón. [Kế hoạch](../artifacts/torque_workspace/moveit_plans.json), [log MoveIt](../artifacts/torque_workspace/moveit_server.log).
- Cả hai lượt cùng tham chiếu hoàn tất trong 14,728 s, khối nằm trọn trong vùng đích. Sai lệch tâm khối servo góc/HAC DE là 1,93/0,51 mm, đỉnh mômen 69,3%/69,0% định mức. Ghi hai góc mỗi nhánh, phát đúng tốc độ mô phỏng. Đối chiếu dữ liệu gốc, giải mã đủ 354 khung video gắp–đặt và 463 khung video số 8, 36 kiểm thử mô phỏng đạt. [Video gắp–đặt](../artifacts/torque_workspace/gap_dat_servo_va_hac.mp4), [đồ thị](../artifacts/torque_workspace/pick_place.png), [kết quả](../artifacts/torque_workspace/pick_place.json), [kiểm thử](../artifacts/torque_workspace/tests.log).
- Kết quả gắp–đặt gồm một kịch bản vật 50 g với tọa độ biết trước trong MuJoCo. Phạm vi 5 kg tại mốc này là lấy mẫu giữ tĩnh. Còn cần kiểm tra độ lặp khi vị trí, ma sát, tải và quỹ đạo thay đổi.

## Dọn dữ liệu thí nghiệm trong repo · 2026-11-28

- Đưa 66 tệp thí nghiệm cũ vào kho lưu trữ, gồm ba vết benchmark, log và bản ghi desktop. `artifacts/` giảm từ 242,51 xuống 111,66 MiB. Mã điều khiển, mô hình, cấu hình khóa, dữ liệu HAC DE và các video chính vẫn ở đường dẫn hiện tại. Các kết quả chính có liên kết trong README. [Kho lưu trữ](../archive/README.md), [kết quả chính](../README.md#kết-quả-chính).
- Đối chiếu SHA-256 toàn bộ tệp đã chuyển. Chạy lại ba lệnh đọc benchmark đã lưu trữ, so khớp toàn bộ tệp xuất. 36 kiểm thử mô phỏng đạt và demo HAC DE tải 5 kg tái hiện sai số TCP RMS 1,258 mm. [Danh sách mã băm](../archive/SHA256SUMS).

## Giai đoạn A chuẩn bị nối robot thật (B601-RS + CANable) · 2026-11-28

- **Lõi C++17 thời gian thực và động lực học Pinocchio:** tách các hạt nhân thời gian thực sang [hac_rt.cpp](../native/hac_rt.cpp) (`artifacts/libb601_hac_rt.so`) để giữ nguyên mã băm mô phỏng đã khóa của `native/hac.cpp`. Bổ sung [native_rt.py](../b601/native_rt.py) (HAC DE 6 khớp, `PayloadObserver` không cấp phát động, bộ kẹp momen/slew) và [pinocchio_dynamics.py](../b601/pinocchio_dynamics.py) (URDF rút gọn 6 DOF + tải đơn vị 1 kg, ma sát phần cứng mặc định bằng 0).
- **Lớp an toàn, codec RobStride CAN 2.0 và SocketCAN:** triển khai [hw_config.py](../b601/hw_config.py) với cấu hình mặc định chỉ đọc [b601_rs_bringup.json](../configs/b601_rs_bringup.json) (`profile="passive_only"`, tất cả khớp `verified=false`, lỗi mềm `damped_hold`), [robstride_can.py](../b601/robstride_can.py) (Type 1/2/3/4/0/17, 6 bit lỗi, kiểm tra biên & khóa phát), [can_transport.py](../b601/can_transport.py) (`SocketCanBus(read_only=True)` chặn TX) và CLI [hw_probe.py](../b601/hw_probe.py) (`check-iface`, `passive-capture`, `sign-check`, `shadow-replay`, `rt-benchmark`).
- **Kiểm chứng ngoại tuyến:** đối chiếu C++17 với Python qua 1.000 mẫu đạt sai lệch tối đa `0,000e+00 N·m`; đối chiếu Pinocchio với MuJoCo qua 200 tư thế đạt `≤ 4,798e-09 kg·m²` và `≤ 2,186e-08 N·m`. Benchmark thời gian thực 2.000 chu kỳ đạt `p50 = 128,9 µs`, `p99 = 202,7 µs`, `max = 338,4 µs` (so với chu kỳ 4.000 µs). Toàn bộ **55 ca kiểm thử** (`pytest -q`, gồm `test_can_audit.py` và 3 bộ kiểm thử mới) đều đạt.
- **Việc tiếp theo (Giai đoạn B):** cắm CANable và cấp nguồn tay máy với E-stop sẵn sàng, bật `can0` ở 1 Mbps, chạy `hw_probe passive-capture` → `sign-check` → `shadow-replay` (chỉ đọc, chưa cấp lực) trước khi xét cổng sang Giai đoạn C. [Báo cáo RT](../artifacts/hardware/rt_benchmark.json), [hướng dẫn phần cứng](HARDWARE.md).

## Lớp camera thật D405 + D435i và hiệu chuẩn tay–mắt · 2026-11-28

- **HAL hai camera RealSense:** bổ sung [realsense_bridge.cpp](../native/realsense_bridge.cpp) (`artifacts/libb601_realsense.so`, liên kết `librealsense2` 2.56.5), [camera_config.py](../b601/camera_config.py), [b601_rs_cameras.json](../configs/b601_rs_cameras.json), [hw_camera.py](../b601/hw_camera.py) và CLI [hw_camera_probe.py](../b601/hw_camera_probe.py) (`discover`, `capture-rgbd`, `calibrate-hand-eye`, `pointcloud-check`).
- **Hiệu chuẩn tay–mắt Pinocchio (`Tsai–Lenz + LM`):** [hand_eye.py](../b601/hand_eye.py) giải cả `eye_in_hand` (D405) và `eye_to_hand` (D435i). Kiểm thử tổng hợp trên 14 tư thế Pinocchio FK cho sai lệch không nhiễu `1,87e-14 mm / 9,47e-15°` (eye-in-hand) và `4,81e-13 mm / 1,40e-14°` (eye-to-hand); khi thêm nhiễu `0,5 mm / 0,2°` đạt `0,202 mm / 0,084°`.
- **Kiểm chứng & phần còn chờ:** khôi phục `native/hac.cpp` nguyên bản, toàn bộ **60/60 ca kiểm thử** (`pytest -q`, gồm [test_hw_cameras.py](../tests/test_hw_cameras.py)) đạt; `hw_camera_probe discover` trả về 0 thiết bị do chưa cắm camera. Chờ cắm D405 + D435i để ghi serial, kiểm tra luồng RGB-D thật và hiệu chuẩn tay–mắt (cũng như truyền USB vào Docker ROS 2 nếu cần stream lên RViz).

## Ứng dụng B601-RS Control Studio (Mô phỏng + Loopback CAN + Robot thật) · 2026-11-28

- **Giao diện phiên thống nhất (`ArmSession`):** bổ sung [app_session.py](../b601/app_session.py) cho phép đổi nóng giữa 3 chế độ ngay trong một ứng dụng duy nhất (`Mô phỏng MuJoCo`, `Giả lập Phần cứng (Loopback CAN)`, `Robot Thật (CANable + D405/D435i)`), kèm đổi trực tiếp bộ điều khiển (`Servo vị trí` ↔ `HAC DE C++17`), nút `DỪNG GIẢM CHẤN` (`damped_hold`), đồng bộ thanh trượt với góc đo và ánh xạ kẹp ID 7 ([gripper_hw.py](../b601/gripper_hw.py)).
- **Giao diện mô-đun & không cần Terminal:** tách các panel trong [desktop_panels.py](../b601/desktop_panels.py) và nâng cấp [desktop.py](../b601/desktop.py) (shortcut menu Ubuntu **B601-RS Control Studio**). Có chế độ xem ghép 2×2 (`3D Digital Twin` + `D405 RGB` + `D435i RGB` + `Depth`), bảng sức khỏe 7 khớp/CAN/nhiệt độ/cờ lỗi, chỉnh nhanh `sign`/`zero`/`verified`, nút bấm 1 chạm cho toàn bộ lệnh chẩn đoán CAN/Camera/Hand-Eye, đủ 5 backend demo và ngăn kéo nhật ký bật/tắt.
- **Kiểm chứng:** bổ sung [test_control_studio.py](../tests/test_control_studio.py) (gồm dựng widget Tk thực chuyển 3 chế độ, 2×2/single camera, đổi `HAC DE C++17` và khóa an toàn `passive_only`). Toàn bộ **66/66 ca kiểm thử** (`pytest -q`) đạt trong 14,91 s. Phần thử trên robot/camera thật vẫn chờ cắm CANable và hai camera vật lý.

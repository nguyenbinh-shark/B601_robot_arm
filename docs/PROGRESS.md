# Trạng thái dự án B601-RS

**Checkpoint 2026-11-27.** Đã hoàn tất benchmark độc lập HAC thích nghi tải 0–5 kg trong MuJoCo. Kiểm tra CAN và xác minh robot thật thuộc giai đoạn phần cứng sau. Workspace gốc không có Git.

## Mốc 1 · Nguồn và mô hình

- Đã khóa revision Seeed của bản RS, tải URDF/MJCF/mesh cùng BOM và xác nhận ánh xạ J1–J6, trục, quán tính, giới hạn và actuator trong MuJoCo. [Nguồn và mô hình](simulation/MODEL.md).
- Đối chiếu MuJoCo–Pinocchio, truyền momen, bão hòa và ba bước tích phân đạt. Lần đầu phát hiện chồng mesh tại mặt lắp đế, đã sửa riêng cặp đế–khớp 1 và chạy lại. [Báo cáo đạt](../artifacts/model_audit.json), [lần đầu](../archive/artifacts/model_audit_initial_contact.json).
- Kẹp cố định tại vị trí gốc. Momen, tốc độ đổi momen và giới hạn tham chiếu theo cấu hình mô phỏng, tải là khối lượng giả định.

## Mốc 2 · Tầng trên và HAC tham chiếu

- Servo vị trí và HAC nhận cùng bản tin thời gian, `q_d, dq_d, ddq_d` và trả trạng thái, sai số, momen yêu cầu/thực dùng. Cả hai đã chạy qua quỹ đạo khớp, đường thẳng Cartesian, mất/cũ/sai lệnh. Có kiểm thử biên chuyển đoạn, IK ngoài tầm và bảo vệ dữ liệu lệnh.
- Bảng luật ngôn ngữ, lượng hóa HA và nội suy được kiểm tra tại mọi nút, đơn điệu, đối xứng, liên tục và trung hòa. Đối chiếu Python–C++ qua 10.000 cặp đầu vào cho mỗi trong hai cấu hình. [Thiết kế HAC](simulation/HAC.md).
- Kiểm kê `VLA/` thấy tài liệu nghiên cứu, chưa có pipeline chạy được. Hai backend chạy chung đường TCP qua CLI. [Servo vị trí](../artifacts/baseline_demo/demo_position.json), [HAC đã tuning](../artifacts/baseline_demo/demo_hac.json).

## Mốc 3 · Tuning offline

- Đã hoàn thành nhánh chỉ luật, chỉ ngữ nghĩa, kết hợp và hai đối chứng với 36 lượt trên cùng bộ ca cho mỗi nhánh tuning. Cấu hình chọn `hac_combined` sửa 8 ô và ba hệ số ngữ nghĩa. Lịch sử lưu seed, miền cố định, mã băm và điểm từng ca. [Kết quả tuning](../artifacts/tuning.json).

## Mốc 4 · Benchmark

- Cả sáu cấu hình đạt 8/8 ca trong miền, dùng tập độc lập seed 60401–60409. HAC kết hợp đạt RMSE trung bình 0,00535 rad và 7,57 mm, so với 0,00830 rad và 12,28 mm của HAC gốc. PD momen đạt 0,00455 rad và 6,30 mm. Ca quá tải 6 kg làm mất bám và tự tiếp xúc. [Báo cáo với kết quả âm và giới hạn](simulation/BENCHMARK.md).

## Mốc 5 · HAL mô phỏng và chuẩn bị phần cứng

- Tách lõi khỏi bộ mô phỏng bằng giao diện động lực học. Đã replay kiểm thử mẫu sai thứ tự/cũ/hỏng và kẹp biên momen, tốc độ đổi momen. Lần chạy khép Goal đạt 21 ca trong phạm vi mô phỏng và HAL. [Log kiểm thử](../artifacts/simulation_tests.log).
- Kế hoạch thử phần cứng và ghi chép CAN đã có được lưu để dùng ở giai đoạn sau. Thử nghiệm có cấp lực cần điều kiện an toàn và ủy quyền riêng. [Kế hoạch HAL/phần cứng](HARDWARE.md).

## Mốc 7 · HAC thích nghi tải 0–5 kg và sàng lọc quỹ đạo

- Đã triển khai bảng luật riêng từng khớp, nội suy theo tải ước lượng và bộ quan sát từ trạng thái đo cùng momen actuator đã áp dụng. Giữ chu kỳ 4 ms, giới hạn momen và miền HAC cũ. Có kiểm thử lượng hóa HA cho 7×7, 9×9 và 11×11. [Thiết kế](simulation/ADAPTIVE_HAC.md).
- Đã khóa các ca tuning, lựa chọn và kiểm thử độc lập với seed khác nhau. Cả 45 quỹ đạo dương qua sàng lọc. Tỷ số momen tham chiếu cao nhất ở tập độc lập là 83,49% trần mô phỏng. HOME ở 5 kg cần 29,38 N·m tại J3 và 13,10 N·m tại J4, vượt trần 20 và 8 N·m. [Biên bản sàng lọc](../artifacts/adaptive/preflight.json).
- Pilot đầu phát hiện mất bám J4 khi khởi động với 5 kg. Sau khi rút ngắn thời gian nhận dạng tải, cùng ca chạy hết với 14,98 mm RMSE TCP và vào dải ±0,5 kg sau 0,112 s. Đây là kết quả pilot trước tuning. [Kết quả pilot đầu](../archive/artifacts/adaptive/pilot.json).

## Mốc 8 · Tuning nhãn luật và khóa cấu hình

- Hoàn tất 96 ứng viên trong mỗi nhánh một bảng, sáu bảng cố định, sáu bảng có feedforward theo ước lượng và 18 bảng thích nghi. Mỗi nhánh dùng cùng bảy ca tuning và năm ứng viên tốt nhất chạy đủ 16 ca lựa chọn. [Log](../artifacts/adaptive/tuning.log), [cấu hình khóa](../artifacts/adaptive/locked.json).
- Bản thích nghi 7×7 đạt 16/16 ca chọn, đủ bốn chuyển tải, giảm 98,08% RMSE TCP tương đối so với sáu bảng cố định trên tập chọn có tải. Sáu bảng có feedforward theo ước lượng cũng đạt 16/16 và có điểm tổng hợp thấp hơn bản thích nghi. Chọn 7×7 theo tiêu chí đã chốt, chưa cần mô phỏng bổ sung 9×9 và 11×11. Benchmark độc lập đã bắt đầu từ cấu hình khóa.

## Mốc 9 · Benchmark độc lập và bàn giao HAC thích nghi

- HAC thích nghi đạt 22/22 ca độc lập, gồm ba dạng chuyển động ở 5 kg và cả bốn chiều đổi tải khi tay đang chạy. Ước lượng vào dải ±0,5 kg trong 0,128–0,140 s sau đổi tải. TCP RMSE trung bình ca có tải là 2,303 mm, giảm 98,35% so với sáu bảng cố định. Sáu bảng cố định có bù tải cũng đạt 22/22 với 1,734 mm. [Báo cáo và cách tái lập](simulation/ADAPTIVE_HAC.md).
- Ca HOME 5 kg bị sàng lọc và khi cố tình chạy có mất bám, tự tiếp xúc. Trong các ca dương, hai ca chạm trần J4 trong chốc lát và một số đoạn vượt momen định mức. Cả 115 vết của năm backend được kiểm tra lại từ NPZ, cùng tính đơn điệu, trung hòa, đối xứng và liên tục của các mặt luật khóa. [Kiểm chứng](../artifacts/adaptive/verification.json), [vết](../archive/artifacts/adaptive/benchmark_traces.npz).
- Có lệnh demo thích nghi qua giao diện dùng chung, kết quả Cartesian 5 kg và các hình mặt luật J1–J6. Bộ kiểm thử mô phỏng đạt 29 ca. [Demo](../artifacts/adaptive/demo_cartesian_5kg.json), [bảng luật](../artifacts/adaptive/rules.md), [đồ thị đổi tải](../artifacts/adaptive/load_changes.png), [log kiểm thử](../artifacts/adaptive/simulation_tests.log).

## Thăm dò mô phỏng VLA · 2026-11-27

- Scene gắp B601-RS từ nguồn đã nạp trong MuJoCo 4.0.1. Hai góc `overhead_rgb` và `wrist_rgb` xuất RGB-D 320 × 240 ở tư thế reset. Kẹp mở rồi khép không tải với hành trình khớp dẫn động từ 24,98 xuống 3,02 mm. Kiểm thử tầng trên hiện có đạt 14 ca. [Kết quả](../artifacts/scene_preview/vla_scene_smoke.json), [điều kiện thử](EXPERIMENTS.md#m07--kiểm-tra-scene-gắp-cho-vla--2026-11-27).
- Đã xuất ảnh MuJoCo tại tư thế reset với góc toàn cảnh, RGB trên cao và RGB-D cổ tay. [Ảnh scene gắp](../artifacts/scene_preview/vla_scene_preview.png).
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

## Mốc 10 · Kiểm toán lỗ hổng gốc (Red-Team Baseline) · 2026-11-29

- **Xác nhận hiện trạng nền:** Chạy lại toàn bộ `pytest -q` đạt **66/66 ca** trong 13,96 s; tách bộ tái hiện lỗ hổng [fault_audit.py](../b601/fault_audit.py) trước khi sửa mã nguồn.
- **Bằng chứng 7 lỗ hổng P0/P1 đo được trên bản gốc:**
  - **P0-1 (Vô hiệu watchdog CAN):** Cắt khung J3 suốt 60 ms, `HardwareSession` vẫn giữ `_online[2]=true`, không kích `damped_hold` và tiếp tục phát 150 khung TX.
  - **P0-2 (Thiếu lệnh kẹp ID 7):** `0` khung MIT cho ID 7 trong 3 chu kỳ mở khóa, cấu hình kẹp chưa lưu trong `configs/b601_rs_bringup.json`.
  - **P0-3 (Luồng 250 Hz & ENABLE/STOP):** Không phát khung `ENABLE`/`STOP`, `_tau_prev_cmd` khởi tạo `0,0` (so với trọng lực `7,685 N·m`), và luồng `_control_thread` chết khi gặp ngoại lệ.
  - **P0-4 (Rơi tay khi `damped_hold` ở `LOW_ENERGY_HAC`):** Tại tư thế vươn `[0, 0,25, 0,25, 0, 0, 0]`, trọng lực J3 là `6,981 N·m` nhưng bị cắt về `5,500 N·m` (hụt `1,481 N·m`).
  - **P0-5 (`HW_LOOPBACK` bỏ qua CAN & `sign`/`zero_offset`):** Đặt `sign=-1` và `zero_offset != 0` gây sai lệch góc `1,950 rad`, `0` khung TX trên `MockCanBus`.
  - **P1-1 (Lệch hành trình kẹp):** `pick_place_study` dùng 33 mm/ngón nhưng `gripper_hw` cắt về `25,00 mm/ngón` (mất 8,00 mm/ngón).
  - **P1-2 (Nhiễu tiếp xúc trên `PayloadObserver`):** Ngoại lực tiếp xúc 8 N tại TCP trên tay rỗng 0 kg làm bộ quan sát ước lượng tải giả lên `0,819 kg`.
- **Bằng chứng:** [Báo cáo lỗ hổng gốc](../artifacts/real_tasks/baseline_vulnerabilities.json). Tiếp theo: Mốc 11 vá toàn bộ P0/P1 và dựng `VirtualCanPlant` HIL.

## Mốc 11 · Vá lớp an toàn CAN, kẹp ID 7 & Virtual CAN HIL · 2026-11-29

- **Vá P0-1..P0-4, P1-1, P1-3:**
  - [hw_config.py](../b601/hw_config.py) và [b601_rs_bringup.json](../configs/b601_rs_bringup.json): thêm `damped_hold_torque_limit_nm` (= `RATED`) tách khỏi trần chủ động `LOW_ENERGY_HAC`, lưu `gripper` (mặc định `profile="passive_only"`, tất cả khớp và kẹp `verified=false`).
  - [gripper_hw.py](../b601/gripper_hw.py) & [robstride_can.py](../b601/robstride_can.py): cho phép cấu hình `max_opening_per_finger_m`, bổ sung phân loại `GraspState` (phát hiện giữ vật / đóng rỗng / trượt) và tham số `is_damped_hold` khi kiểm tra biên lệnh.
  - [app_session.py](../b601/app_session.py): sửa watchdog CAN dùng timestamp thực từng khớp (`state_timeout_s = 12 ms`, phát hiện đứt J3 sau `16,0 ms`), phát lệnh MIT cho kẹp ID 7, phát `ENABLE`/`STOP` khi đổi profile, khởi tạo `_tau_prev_cmd` tại trọng lực, thêm exception barrier cho luồng 250 Hz và tạo ramp tham chiếu giới hạn gia tốc (`8,0 rad/s²`) tương thích `CommandGuard`.
  - [grasp_sim.py](../b601/grasp_sim.py) & [ros_sim.py](../b601/ros_sim.py): hỗ trợ `use_arm_loop=True`, `ddq_d`, `gripper_force_limit` cấu hình được, chọn `B601_ROS_CONTROLLER=hac_de` và nội suy spline `CubicHermiteSpline`.
- **Virtual CAN HIL (`P0-5`):** Xây dựng [virtual_can_plant.py](../b601/virtual_can_plant.py) mô phỏng đủ 7 motor RobStride (`RESET`/`RUN`, `ENABLE`/`STOP`, `sign`/`zero_offset` 2 chiều, lượng tử hóa 16-bit TX/RX, trễ/rơi gói/tiêm lỗi/nhiệt) và nối vào `SessionMode.HW_LOOPBACK`.
- **Kiểm chứng:** `rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q` đạt **74/74 ca** (gồm [test_fault_hardening.py](../tests/test_fault_hardening.py) và [test_virtual_can_plant.py](../tests/test_virtual_can_plant.py)). Chạy lại `fault_audit.py` xác nhận **0/5 lỗ hổng P0** còn tồn tại ([báo cáo sau vá](../artifacts/real_tasks/post_fix_vulnerabilities.json)). Tiếp theo: Mốc 12 nâng cấp C++17 `PayloadObserver` và tạo nhiễu vật lý Sim-to-Real.

## Mốc 12 · Bộ quan sát tải chống tiếp xúc/jitter & lớp nhiễu Sim-to-Real · 2026-11-29

- **Nâng cấp lõi C++17 (`hac_rt.cpp` + `native_rt.py`):** bổ sung `b601_observer_update_dt` (giữ nguyên C ABI cũ) hỗ trợ bước thời gian `dt` biến thiên (`0,5–20 ms`) và cổng `freeze_update` để khóa cập nhật khi tiếp xúc môi trường hoặc bão hòa. Biên dịch lại `artifacts/libb601_hac_rt.so` với `-Wall -Wextra -Werror` (0 cảnh báo).
- **Lớp tiêm nhiễu Sim-to-Real:** tạo [plant_perturbations.py](../b601/plant_perturbations.py) với `PerturbationProfile` (ma sát Coulomb khớp, sai lệch damping/mass, armature rotor, lệch tâm COM tải, ma sát vật thực tế `μ = 0,30–0,90`, nhiễu đo, trễ & jitter).
- **Kiểm chứng:** `test_native_rt.py` xác nhận parity `< 1e-12` với `dt = 4 ms`; dưới ngoại lực tiếp xúc 8 N + jitter `3,2–5,2 ms`, đỉnh tải giả giảm từ `0,818 kg` (không khóa) xuống `0,023 kg` (có `contact_freeze`, và `0,089 kg` khi thêm ma sát Coulomb `0,35 N·m`). Toàn bộ **75/75 ca kiểm thử** (`pytest -q`) đạt. [Kết quả](../artifacts/real_tasks/observer_contact_jitter.json), [đồ thị](../artifacts/real_tasks/contact_observer.png). Tiếp theo: Mốc 13 khép vòng thị giác RGB-D (D435i + D405) và hiệu chuẩn tay–mắt.

## Mốc 13 · Khép vòng thị giác RGB-D (D435i + D405) & Hand-Eye · 2026-11-29

- **Cầu nối camera mô phỏng chuẩn quang học:** xây dựng [sim_cameras.py](../b601/sim_cameras.py) chuyển đổi trục OpenGL → ROS/RealSense Optical (`+X/-Y/+Z`), xuất `RgbdFrame` kèm mô hình nhiễu RealSense (sai số độ sâu tỉ lệ $z^2$, mất điểm ảnh 2%, sai số ngoại tham số, trễ timestamp).
- **Nhận thức 3D không đọc ground-truth MuJoCo:** xây dựng [perception.py](../b601/perception.py) dùng `depth_to_pointcloud` + FK Pinocchio 6 DOF (`forward_kinematics_gripper`), ước lượng mặt bàn bằng histogram + RANSAC (`0,100004 m`), phân đoạn HSV + phân cụm không gian 3D + PCA 2D và tinh chỉnh hai tầng `D435i → D405`. Phát hiện thực tế: tại tư thế `HOME`, cánh tay tự che `blue_block` trước D435i (cần tư thế park lệch sang sau), và `red_cube` tại `y = −0,30 m` nằm sát mép VFOV 48° của D435i (bị cắt nửa → lệch `20,4 mm` nếu không dùng D405).
- **Kiểm chứng:** [test_perception_hand_eye.py](../tests/test_perception_hand_eye.py) và toàn bộ **77/77 ca** (`pytest -q`) đạt. Sai số 3D D435i không nhiễu: `0,145 mm` (`blue`) và `1,108 mm` (`yellow`); có nhiễu + tinh chỉnh D405: `1,204 mm` (`overhead`) và `1,606 mm` (`wrist`). Hiệu chuẩn Hand-Eye 14 tư thế trong MuJoCo đạt `< 0,0001 mm` (không nhiễu) và `0,929 mm / 0,224°` (`eye_in_hand`), `0,793 mm / 0,065°` (`eye_to_hand`) khi có nhiễu. [Báo cáo nhận thức](../artifacts/real_tasks/perception_audit.json), [Hand-Eye](../artifacts/real_tasks/hand_eye_sim_check.json). Tiếp theo: Mốc 14 xây dựng và benchmark 7 kịch bản tác vụ thực tế T1–T7.

## Mốc 14 · Bộ 7 kịch bản tác vụ thực tế (T1–T7) · 2026-11-29

- **Hạ tầng kịch bản & lập kế hoạch:** xây dựng [real_scenes.py](../b601/real_scenes.py), [real_scenarios.py](../b601/real_scenarios.py) (IK đa mồi theo hướng tâm, kiểm tra va chạm + `RRT-Connect`, tinh chỉnh D405, `contact_freeze` khi tiếp xúc) và CLI [task_runner.py](../b601/task_runner.py).
- **Kiểm thử tự động T1–T7 danh nghĩa:** [test_real_scenarios.py](../tests/test_real_scenarios.py) đạt **7/7 ca**, toàn bộ **84/84 ca** (`pytest -q`) đạt.
- **Benchmark đối chứng có nhiễu Sim-to-Real (`realistic_default_profile`, 19 lượt):**
  - **T1 (Phân loại 3 vật thuần thị giác RGB-D):** cả `HAC DE` và `Servo vị trí` đều đạt (sai số đặt `1,60–2,46 mm` vs `0,69–1,19 mm`; RMSE khớp `HAC DE` tốt hơn 5,3×: `0,000976` vs `0,005175 rad`).
  - **T2 (Xếp chồng chính xác + giữ 1,5 s):** cả hai đạt; `HAC DE` lệch tâm `0,171 mm` so với `2,886 mm` của `Servo vị trí`.
  - **T3 (Tải nặng lệch COM):** ở `0,5 kg` cả hai đạt (`2,05` vs `14,54 mm`). Ở `1,5 kg` (`cap 60 N`), `HAC DE` đạt (`0,91 mm`, observer `0,0 -> 1,815 -> 0,032 kg`, vượt định mức 3,81 s) trong khi `Servo vị trí` trượt rơi ở `5,5 mm`. Ở `2,5 kg`, cả hai thất bại do chạm trần actuator `20 N·m` (`181,8%` định mức) và trượt. Ca đối chứng âm `1,5 kg` với giới hạn kẹp gốc `8 N` trượt rơi tại chỗ (`-0,001 mm`), xác nhận lỗ hổng P1-1.
  - **T4 (Lắp chốt khe hở 3 mm + `contact_freeze`):** cả hai đạt (`1,514 mm` vs `1,736 mm`, trôi observer `0,000 kg`).
  - **T5 (Lau bề mặt số 8):** khi có ma sát Coulomb `0,12–0,15 N·m` và sai lệch damping không bù, độ phủ tiếp xúc đạt `83,54%` (`HAC DE`, lực trung bình `5,71 N`, trôi observer `0,000 kg`) và `61,34%` (`Servo vị trí`), chưa đạt ngưỡng `85%` (kết quả âm có ý nghĩa cho điều khiển lực tiếp xúc).
  - **T6 (Vượt tường cản 18 cm):** cả hai đạt với `0` va chạm tường (`1,363 mm` vs `3,164 mm`).
  - **T7 (Diễn tập sự cố Virtual CAN HIL với `sign=[-1,1,-1,1,-1,1]` & kẹp ID 7):** cả hai đạt T7a–T7d (`HAC DE`: phát hiện đứt J3 sau `12,54 ms`, quá nhiệt J4 sau `4,28 ms`, dừng giảm chấn êm và khép chu trình `RESET->ENABLE->RUN->STOP->RESET`).
- **Bằng chứng:** [scenarios_t1_t7.json](../artifacts/real_tasks/scenarios_t1_t7.json), [fault_recovery.png](../artifacts/real_tasks/fault_recovery.png). Tiếp theo: Mốc 15 chạy ma trận Domain Randomization T8.

## Mốc 15 · Ma trận Sim-to-Real Domain Randomization (T8) · 2026-11-29

- **Ma trận 20 tổ hợp hạt giống (`task_runner --scenarios t8 --t8-cases 20`)** trên `HAC DE C++17` (gồm 10 ca quét biên từng trục + 10 ca Monte Carlo tổng hợp):
  - **T1 (Phân loại đa vật thuần RGB-D):** đạt **20/20 (100%)** qua mọi mức nhiễu (`coulomb_friction ≤ 0,45 N·m`, `object_friction μ ≥ 0,35`, sai số camera tới `4 mm / 1,0°`, jitter chu kỳ `1,5 ms`, sai lệch khối lượng link `+10%`, damping `0,65×`), sai số đặt tối đa `0,83–11,65 mm`.
  - **T3 (Tải nặng 1,0 kg):** đạt **16/20 (80%)**, toàn bộ 10 ca quét biên đơn trục đạt với sai số đặt `0,11–1,93 mm` và observer ước lượng `1,03–1,24 kg` (đỉnh mômen `1,27–1,38×` định mức). Bốn ca âm (`mc_03`, `mc_04`, `mc_05`, `mc_09` ở mức stress `0,9–1,1`) thất bại khi độ lệch trọng tâm ngẫu nhiên `payload_com_offset_m` (`±22–27,5 mm`) vượt nửa bề rộng ngón kẹp song song gây lật/trượt xoay khi nhấc hoặc đặt (`46–207 mm`).
- **Bằng chứng:** [domain_randomization.json](../artifacts/real_tasks/domain_randomization.json), [đồ thị T8](../artifacts/real_tasks/domain_randomization.png). Tiếp theo: Mốc 16 tích hợp giao diện Control Studio, video minh họa đa góc nhìn và hoàn tất hồ sơ.

## Mốc 16 · Control Studio, Video & Khép Hồ sơ · 2026-11-29

- **Giao diện Control Studio ([desktop_panels.py](../b601/desktop_panels.py), [desktop.py](../b601/desktop.py), [test_control_studio.py](../tests/test_control_studio.py)):** thêm tab **"Kịch bản Thực tế"** (`RealTasksTab`) cho phép chọn T1–T8 và bộ điều khiển (`position` / `hac_de`), chạy benchmark bằng tiến trình con không chặn GUI và tự làm mới tóm tắt JSON sau khi hoàn tất.
- **Video minh họa đa góc nhìn ([render_real_tasks.py](../b601/render_real_tasks.py)):** xuất [real_tasks_showcase.mp4](../artifacts/real_tasks/real_tasks_showcase.mp4) (`1280×560`, 24 fps, `432/432` khung hình giải mã hợp lệ, `1.739.317` byte, `sha256: cfdb37d147edc54211f3e0915c363232b5d5246b63cf505a9f770bfba2d01f76`) kèm biên bản kiểm tra [video_verification.json](../artifacts/real_tasks/video_verification.json).
- **Kiểm thử & toàn vẹn cuối:** toàn bộ bộ kiểm thử tự động `pytest -q` đạt **84/84 xanh** (`44.23 s`); xác nhận `profile="passive_only"` và `verified=false` giữ nguyên trong [b601_rs_bringup.json](../configs/b601_rs_bringup.json) và [b601_rs_cameras.json](../configs/b601_rs_cameras.json); `VLA/`, `models/upstream/`, [locked.json](../artifacts/hac_optimize/locked.json) và 10 tệp `FROZEN_FILES` trong [tune.py](../b601/tune.py) nguyên vẹn; cập nhật [HARDWARE.md](HARDWARE.md). Kết quả mô phỏng/Virtual CAN HIL không thay thế kiểm chứng phần cứng thật.

## Bố cục repo cho GitHub · 2026-11-29

Trang chính có ảnh mô phỏng, lệnh demo và liên kết trực tiếp tới báo cáo, video và T1–T8. Hướng dẫn thao tác ở `docs/guides/`, tài liệu mô hình và HAC ở `docs/simulation/`. Hai demo cơ sở và ảnh kiểm tra scene có thư mục riêng. [Trang chính](../README.md), [mục lục kết quả](../artifacts/README.md).

## Hồ sơ báo cáo B601-RS · 2026-11-29

- Đã gom các kết quả mô phỏng và Virtual CAN vào `~/Desktop/B601_Ket_qua_bao_cao_2026-11-29`. Mở `MO_DAU.html` để xem bảng T1–T8, báo cáo HAC 14 trang, năm video, đồ thị và số liệu đối chiếu. Các bản sao có bảng tệp nguồn và SHA-256.
- Khi đóng gói từ commit `dc3f884`, kiểm thử toàn bộ dừng ở bước nạp Control Studio vì thiếu `RealTasksTab` trong `b601/desktop_panels.py`. Kiểm thử ngoài Control Studio đạt 78/78 ca. Hai log đi cùng hồ sơ. Năm video đã giải mã đủ khung hình để trình chiếu.

## Hồ sơ trình chiếu HAC DE với quỹ đạo mở rộng · 2026-11-29

- Chạy lại bảy lượt bố trí gốc và bảy lượt mở rộng, cùng cấu hình HAC DE, nhiễu mô phỏng seed 601. Sáu lượt mở rộng đạt tiêu chí tác vụ. T1 phân loại ba vật với khoảng cách gắp–đích 0,384–0,448 m, T2 xếp chồng ở 0,376 m, T4 đưa chốt đi 0,340 m và T6 chuyển vật 0,500 m sang phía đối diện vách 18 cm, không ghi nhận va chạm vách. T3 tải 1,5 kg vượt định mức tới 3,81 s. T5 với vùng lau TCP 100 × 196 mm có tỷ lệ tiếp xúc 76,24%, dưới ngưỡng 85%.
- Cập nhật `~/Desktop/B601_Ket_qua_bao_cao_2026-11-29/MO_DAU.html` với video 106,24 s, bảy clip riêng và bảy đồ thị PDF/PNG. Giữ video toàn cảnh T1–T6 đã lưu, loại video và bảng đối chiếu servo khỏi hồ sơ trình chiếu. Tổng kiểm tra video mới đạt 2.656/2.656 khung giải mã, 9 kiểm thử liên quan đạt.

## Tư thế quan sát cho video báo cáo · 2026-11-29

- Tư thế cũ `Q_OBSERVE` xoay J1 2,5 rad để đưa tay ra khỏi vùng quan sát D435i. Bản trình chiếu dùng tư thế thu tay với J1 0,461 rad cho T1, T2 và T4. Sáu lượt chạy lại ở bố trí gốc và mở rộng đều đạt, không ghi nhận tiếp xúc ngoài dự kiến.
- Cập nhật bảng và vết TCP trong hồ sơ Desktop. Video tổng hợp dài 97,72 s, giải mã đủ 2.443 khung. Chín kiểm thử kịch bản và HAC đạt.

## RMSE bám quỹ đạo và quét tải T3 · 2026-11-29

- Rerun bảy lượt mở rộng, ghi vị trí đầu kẹp đo và đặt lệnh đồng thời theo chu kỳ 4 ms. Trạng thái dùng dựng video khớp từng mẫu với hồ sơ trước. T6 đạt RMSE 0,877 mm, đỉnh 3,048 mm. Clip 10,96 s ghép cảnh toàn cảnh và vạch sai số theo timestamp của từng khung, giải mã đủ 274 khung.
- Quét cùng quỹ đạo gắp–đặt 0,296 m, cùng trần kẹp 60 N, tại 0,5/1/2/3/4/5 kg. Hai mức 0,5 và 1 kg đạt tác vụ, đều có lúc vượt mômen định mức. Mức 2 kg nhấc được vật nhưng sai lệch cuối 239,80 mm. Mức 3–5 kg không đạt độ nâng 50 mm. Đã cập nhật hồ sơ Desktop, ba đồ thị chính dễ đọc hơn và 9/9 kiểm thử liên quan đạt.

## RMSE khi nâng và chuyển tải T3 · 2026-11-29

- Tính RMSE riêng đoạn từ bắt đầu nâng sau đóng kẹp đến trước khi nhả, dài 4,10 s. Vẽ RMSE tích lũy theo thời gian cho cả sáu tải, kèm ô phóng to 0,5–2 kg. Đồng thời tính sai số riêng ở những mẫu có hai ngón tiếp xúc và tâm vật nâng ít nhất 20 mm. Các ca 3–5 kg không có mẫu thỏa điều kiện giữ vật trên không.
- Hồ sơ Desktop có clip tổng hợp 52,08 s với đồ thị chạy đồng bộ và sáu clip riêng. Giải mã đủ 1.302 khung video tổng hợp, kiểm tra 45 liên kết và toàn bộ SHA-256. Chín kiểm thử liên quan đạt.

## Quét lực kẹp và ma sát ngón kẹp T3 · 2026-11-29

- Chạy 16 lượt tải 2/3/4/5 kg với hai trần lệnh kẹp 60/120 N và hai hệ số ma sát trượt 0,60/0,90. Giữ tham chiếu và trần mômen khớp. Ở 2 kg, tăng riêng mức kẹp, tăng riêng ma sát, hoặc tăng cả hai đều đạt trong lượt thử. Trường hợp 120 N, μ = 0,60, đặt lệch 0,91 mm và giữ vật trên không 3,16 s. 3–5 kg chưa hoàn thành tác vụ ở mọi cấu hình thử.
- Hồ sơ Desktop có video đối chiếu hai lượt 2 kg, đồ thị độ cao/RMSE và dữ liệu 16 lượt. Video giải mã đủ 217 khung, 50 liên kết và toàn bộ SHA-256 hợp lệ, 9 kiểm thử liên quan đạt.

## Tay cầm thu dữ liệu B601-RS trên FreeCAD · 2026-11-29

- Dựng cụm riêng từ `models/upstream/hardware/Assem1arm.STEP` với motor RS00, ray, thanh răng và cặp ngón mềm mới. Bổ sung báng tay, cò Hall hồi lò xo, vành bảo vệ, giá VIVE Tracker 3.0 và giá D405 nghiêng 25°. Tịnh tiến cụm ngón dương −1,686 mm theo Y và +0,986 mm theo Z để khớp tâm lỗ gá trên con trượt.
- Đã đăng ký `freecad` trong Codex, xác minh MCP kết nối với FreeCAD Flatpak 1.1.4 và dùng MCP để mở, chỉnh trạng thái cò, lưu bộ lắp 39 chi tiết. Bộ CAD trong `~/Downloads/B601_Data_Gripper`. Khe nhỏ nhất giữa hai ngón giảm từ 27,865 xuống 3,865 mm theo hành trình cò trong CAD. Bo Hall và lò xo mới ở mức bao hình bố trí. Chưa thử mạch điều khiển và tải thật.

## Tay thu dữ liệu với gá camera gốc và D435 · 2026-11-29

- Thay cụm D405 của bản đầu bằng RealSense D435 cùng chi tiết `D435_Gemini2_Mount.step` trích trực tiếp từ `Assem1arm.STEP`. Giữ hình học và vị trí tương đối của gá trên đầu kẹp. File nguồn còn nguyên. Thư mục `~/Downloads/B601_Data_Gripper` hiện có bản FreeCAD, STEP và ảnh của phương án D435.
- Đã mở bản D435 qua MCP trong FreeCAD 1.1.4. Thân camera CAD là bao hình dựng từ dữ liệu hãng, căn theo cặp lỗ cách 44,915 mm trên gá và hướng xuống 30°. Các điểm mẫu của mô hình hãng còn ghi nhận cấn ở mép trên, cần kiểm tra mẫu lắp thật.

## Tay thu dữ liệu với cò trượt và AS5048A · 2026-11-29

- Đổi sang thân tích hợp mặt gá RS00 với bốn lỗ trên vòng chia Ø38 mm lấy theo CAD mặt sau motor. Bỏ hai chi tiết gá tĩnh phía sau và tấm chuyển của bản trước. Giữ bố trí D435 và gá gốc. Cò trượt trên hai ty dẫn, hồi bằng lò xo nén, chạy 12 mm giữa hai cữ và quay bánh răng 18 răng module 0,8 qua 95,493°.
- Dùng hình học AS5048A từ STEP người dùng, hai tâm lỗ trên PCB cách 12 mm. Nam châm từ hóa theo đường kính Ø6 × 3 mm nằm trên ổ có lỗ D và vít hãm. Khe danh nghĩa từ mặt nam châm đến mặt IC là 1,50 mm. Mở và thử chuyển động bản CAD qua MCP trong FreeCAD.
- Bộ CAD và sketch ở `~/Downloads/B601_Data_Gripper/AS5048A`. Sketch ESP32 đọc SPI và phát góc đặt RS00 qua Serial sau hiệu chuẩn. Đã thử logic và luồng sketch trên máy tính với SPI giả lập. Còn kiểm tra độ cứng của lò xo, từ trường khi motor chạy, lắp ghép thực và tích hợp bộ điều khiển RS00.

## Tối ưu hóa in 3D và lắp ghép M3/M2 cụm sau AS5048A · 2026-11-29

- Dùng MCP `freecad` thiết kế lại toàn bộ cụm chi tiết từ phía sau động cơ `RS00` trong `~/Downloads/B601_Data_Gripper/AS5048A/B601_Tay_Thu_Du_Lieu_AS5048A.FCStd`. Gộp khung dẫn hướng, hai má đỡ trục và đế cảm biến thành khung nguyên khối `TriggerFrame`; bổ sung mộng âm dương và thanh định vị dọc chống xoay. Chuyển toàn bộ các mối ghép tĩnh/nắp đậy/vỏ nhẹ sang lỗ trụ hẹp tự taro chuẩn in 3D có miệng vát dẫn hướng (`Ø2,75 mm` cho `M3`, `Ø1,75 mm` cho `M2`, bỏ toàn bộ khe gài đai ốc hông và bỏ hoàn toàn đai ốc `M2`), chỉ giữ đúng `3` đai ốc `M3` âm hốc lục giác tại cổ mộng báng tay cầm chính chịu lực nặng.
- Cắt rãnh thoát cho hai giắc `XT30` mặt sau `RS00`, tạo 4 ống dẫn hướng chìa lục giác 2,5 mm xuyên thẳng từ sau thân để bắt `4 × M3×14` vào vòng chia `Ø38 mm` của motor, mở rộng vòm `TriggerGuard` vươn dưới bụng motor (tăng khe hở ngang trước cò nhả từ `5,0 mm` lên `26,2 mm`, cao `32,5 mm` để luồn ngón trỏ thoải mái), khóa chặn hai ty trượt `Ø3` và bổ sung mô hình ốc chuẩn ISO (`Fasteners`).
- Đã kiểm chứng toàn bộ cặp chi tiết/ốc vít tĩnh và 13 tư thế cò (`0–12 mm`, góc quay `0–95,493°`) đạt `0,0 mm³` va chạm ngoài ý muốn, xác nhận thể tích ăn ren dương trên cả 8 nhóm ốc tự taro, khe từ `1,50 mm`, kèm 11 file STL xoay sẵn mặt phẳng chuẩn bàn in trong `~/Downloads/B601_Data_Gripper/AS5048A/STL_In_3D` và hướng dẫn BOM tinh gọn. Vẫn cần in mẫu thử thực tế để kiểm tra độ chặt lỗ tự taro theo máy in, lực lò xo và nhiễu từ khi cấp nguồn motor.

## Thay bao hình camera bằng CAD hãng Intel RealSense D435 Multibody · 2026-11-29

- Thay toàn bộ bao hình camera giản lược trong cụm `Vision` của `~/Downloads/B601_Data_Gripper/AS5048A/B601_Tay_Thu_Du_Lieu_AS5048A.FCStd` bằng đủ `8` khối đặc từ `models/upstream/hardware/IntelRealsense_D435_Multibody.STEP` (thân nhôm tản nhiệt, mặt kính trước, nắp che cổng USB-C bên hông và các cụm thấu kính/đèn chiếu IR bên trong), kèm mô hình `2 × M3×6` bắt từ mặt lưng `D435OriginalMount`. Bảo toàn nguyên vẹn file nguồn `models/upstream/`.
- Căn chuẩn mặt lưng `Z = -25 mm` của file STEP hãng áp phẳng lên mặt gá nghiêng `30°` (`Faces[82]`) theo tâm cặp lỗ `44,915 mm`, đưa lỗ tripod `1/4"-20` hướng xuống đáy và cụm nắp cổng `USB-C` nằm đúng cửa sổ khoét hông của `D435OriginalMount`. Toàn bộ 52 cặp khe hở tĩnh với `Tracker`, `TrackerMount`, `IntegratedHandle`, `Motor` và 13 tư thế cò đạt `0,0 mm³` va chạm; riêng mép bo trên của thân hãng (`Y = +12,55 mm`) và gờ trong gá gốc chưa sửa có vùng giao dung sai `34,70 mm³` (khớp hiện tượng đã ghi ở `d435.dae`), cần kiểm lắp thực tế trên gá in. Đã xuất lại STEP tổng thể (`124` khối đặc hợp lệ), xuất thêm `65` file STEP rời từng chi tiết (16 chi tiết in 3D ở tọa độ lắp ghép, 11 chi tiết in 3D xoay sẵn mặt đáy `Z = 0` trên bàn in và 38 cụm linh kiện cơ khí/điện tử/ốc vít) và đóng gói đầy đủ bộ tệp cuối vào [B601_Data_Gripper_AS5048A](../models/upstream/hardware/B601_Data_Gripper_AS5048A).

## Cài Graphify cho Codex

- Cài `graphifyy 0.9.123` bằng `uv tool` và skill Graphify ở phạm vi người dùng. Xác minh Codex liệt kê skill đang bật trong workspace B601. Kiểm tra trích xuất AST và truy vấn ngay trên hai tệp Python mẫu, thu được 4 nút và 5 cạnh.

## Đồ thị Graphify của workspace B601

- Lập đồ thị mã nguồn, tài liệu, bài báo và bằng chứng trực quan bằng Graphify 0.9.123. Kết quả gồm 2.217 nút, 5.873 cạnh và 147 cụm. Xem `graphify-out/graph.html`, `graphify-out/graph.json` và `graphify-out/GRAPH_REPORT.md`.
- Đã kiểm tra đầu mút của toàn bộ cạnh và truy vấn kiểm chứng liên kết một bước từ báo cáo HAC DE đến `b601_hac_de_infer()`. Ghi rõ trong báo cáo giới hạn của các tệp JSON không sinh nút, trang PDF thiếu chữ và video được xem theo khung đại diện.

## Tay thu dữ liệu B601 với báng dưới RS00 và hai nút · 2026-11-29

- Dựng bản FreeCAD mới từ cụm AS5048A ở `~/Downloads/B601_Data_Gripper/Hai_Nut/B601_Tay_Cam_Hai_Nut.FCStd`. Tâm vùng nắm tiến khoảng 122 mm về phía ngón kẹp, tới X = +23 mm. Tiết diện giữa báng 38 × 34 mm. Nút Mở phía sau và Đóng phía trước, ở vai bên trái cho ngón cái tay phải, hai tâm cách 23 mm, lỗ Ø12,2 mm và vành chống chạm nhầm.
- Xuất STEP tổng, hai cặp STL/STEP in rời, ảnh lắp ghép và cận cảnh nút. Kiểm tra CAD vị trí lắp hai giắc XT30, đường rút 16 mm cho giắc dưới, bốn trục đưa chìa lục giác vào vít motor và toàn hành trình hai ngón. Kết quả ở `~/Downloads/B601_Data_Gripper/Hai_Nut/Kiem_Tra_CAD.json`. Chưa thử độ vừa tay và độ bền trên mẫu in, chưa tích hợp điều khiển điện hai nút.

## Khảo sát VLA cho B601 · 2026-11-30

Đã đối chiếu datasheet B601-DM với cấu hình B601-RS và kiểm tra đường điều khiển khởi đầu bằng `rtk .venv/bin/python -m b601.demo --backend position --trajectory cartesian`. Servo vị trí trong MuJoCo hoàn thành quỹ đạo mẫu, TCP RMSE 0,4214 mm. [Ghi chú khảo sát thiết bị và phần mềm](<../research_notes/Hướng nghiên cứu VLA cho B601/local.md>) · [Báo cáo hướng nghiên cứu VLA](<../reports/Hướng nghiên cứu VLA cho B601.md>)

## Tay cầm hai nút dùng đầu cắm XT30 phía trên RS00 · 2026-11-30

- Bỏ đầu cắm dây rời `MotorPlugA` phía dưới khỏi bản lắp Hai_Nut. Phần nhô xuống dưới bao động cơ 12,452 mm được giải phóng. Cụm CAD dùng đầu cắm phía trên `MotorPlugB`, ổ dưới thuộc thân động cơ.
- Đã mở lại bản FreeCAD cập nhật, kiểm tra chuyển động hai ngón ở ba vị trí và đọc lại STEP tổng với 67 khối đặc hợp lệ. Ảnh và số liệu ở `~/Downloads/B601_Data_Gripper/Hai_Nut/`. Sơ đồ chân và cách kết thúc bus CAN phải theo cấu hình bộ dây thực tế.

## Báng ghép dọc B601 với hai nút kim loại M16 × 1 · 2026-11-30

- Dùng nút nguồn `models/upstream/hardware/bouton_metal_18_16_v0.step`. Cả hai nút bỏ `lim_hex_nut` và xoáy vào ổ ren nhựa. Mặt nút trước dành cho ngón trỏ để Đóng. Mặt nút bên trái dành cho ngón cái để Mở.
- Nửa phải là ốp tháo ngang với ba vít M3 × 14 và hai vai định vị. Khoang sau nút thông với khoang trên qua đường Ø9 mm trong cổ báng. Đã xuất FreeCAD, STEP, STL hai nửa và mẫu thử ren ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton/`. Chưa kiểm dung sai ren và độ vừa tay trên mẫu in.

## Chỉnh tầm bấm hai nút B601 · V2 · 2026-11-30

- Dời tâm mặt nhấn nút Mở bên trái vào 7,26 mm theo bề ngang, hạ 15 mm và xoay mặt nút 24° về phía sau. Nút Đóng trước báng lùi 3,90 mm và hạ 11 mm. Các vị trí hướng đến tay phải đang ôm báng.
- Mở lại cụm, xuất STEP và bộ STL tại `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V2/`. Đã kiểm tra khe hở của hai nút và ốp, vành nhựa quanh ren M16 × 1 và đường dây lên khoang trên. Tầm với ngón tay cần ướm trên mẫu in.

## Hai nút mặt trước và máng ôm RS00 · V3 · 2026-11-30

- Hai nút đều hướng ra trước và xếp dọc, cách tâm 24 mm. Nút trên Đóng, nút dưới Mở. Cổ báng liền máng ôm 122° phần dưới motor và liền bích bắt bốn vít M3. Vách máng 5,3 mm, khe tới thân RS00 ở CAD là 1 mm.
- Xuất và mở lại bộ FreeCAD, STEP, ảnh và STL ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V3/`. Đã kiểm các đường đưa chìa vào vít, đường dây lên khoang trên và hành trình kẹp. Còn đo độ cứng và độ khít trên mẫu in.

## Báng thẳng bo góc · V4 · 2026-11-30

- Đơn giản hóa dáng ngoài bằng thân thuôn thẳng 44 × 36 mm ở vai và 39 × 33 mm ở đáy trước bo, góc dọc R6 và mép đáy R3,2. Cổ nối dùng hai đoạn mặt chuyển tiếp, đáy hộp trên đã bỏ các gờ gá cũ. Hai nút cùng tựa trên một mặt trước nghiêng.
- Đã xuất và mở lại FreeCAD, đọc lại STEP và kiểm tra bộ STL cùng ảnh ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V4/`. Kiểm lại khe máng, tháo ốp, ổ ren, đường dây và chuyển động kẹp. Độ vừa tay và độ cứng bản in chưa đo.

## Tay cầm B601 in rời và rà soát lắp ghép · V5 · 2026-11-30

- Tách khối chính V4 thành hộp trên, máng RS00 liền vai và thân báng có hai ổ ren phía trước. Ốp bên, nắp sau và gá tracker xuất riêng. Đã chọn mặt đặt bàn cho từng chi tiết, riêng thân báng đặt hai trục ren thẳng đứng.
- Bo hai mép máng, làm cong đoạn chuyển ở vai và bịt bốn lỗ gá cũ dưới hộp. Khe máng tới mặt trụ RS00 trong CAD là 0,55 mm. Bổ sung hai chốt định vị ở vai và ba mặt tỳ tại vít ốp. Đã mở lại bản lắp, STEP và sáu STL. Chưa in thử để đo độ rơ hoặc thử tải.
- Bộ CAD, ảnh tháo rời, hướng dẫn lắp và số liệu nằm ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V5/`.

- Bổ sung hướng dẫn lắp VIVE trên V5. Luồn sẵn bốn M3 × 12, cố định tracker vào đế rời từ phía dưới bằng vít 1/4″–20, rồi gắn cả cụm lên hộp bằng chìa đầu ngắn đưa từ hai bên. Đã kiểm hình bao chìa trong CAD, chưa thử dụng cụ thật.

## Gá trượt VIVE và chuyển nguyên cụm M7 · V6 · 2026-11-30

- Gá VIVE có ray đuôi én 06A gắn với hộp và đế trượt 06B mang tracker. Một vít M4 × 16 từ bên hông khóa đế. Đã kiểm đường dụng cụ thẳng tới M4 và bốn vít M3 của ray.
- Giữ 1-O-CLIP và 2-M7-STATOR theo RS00. Đầu nhận kim loại riêng tái sử dụng mặt ghép 2-M6-ROTOR ở CAD gốc. Đã kiểm khoảng hở quanh clip, đường đưa chìa vào khóa hướng kính, hành trình rút và đường dây đi vòng qua lỗ chìa dưới. Cụm vỏ và báng lùi 18 mm dọc trục để chứa đầu nhận.
- Bản lắp, bộ STL, STEP đầu nhận và ảnh ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V6/`. Kiểm chứng hình học đã đạt. Chưa gia công đầu nhận, in thử gá hoặc đo độ rơ và khả năng chịu tải.

## Gia cường mối gá RS00 · V7 · 2026-11-30

- Mở rộng cổ kim loại của đầu nhận M7 lên Ø30,4 mm quanh lỗ xuyên Ø13,6 mm. Gia cường máng in bằng tiết diện bo tròn liên tục hai bên clip, bán kính ngoài danh nghĩa lớn nhất 42,5 mm.
- Đã kiểm đường chìa, dây và hành trình rút 7 mm rồi nhấc cụm đầu kẹp. FreeCAD, STEP đầu nhận, STL máng và bộ in ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V7/`. Chưa thử tải trên chi tiết chế tạo.

## Dựng lại đường bao máng RS00 · V8 · 2026-11-30

- Dựng máng theo thân vát bo góc với mặt hông đi xuống sát vai báng, mép trên thẳng và đoạn hạ vào phía hộp. In lại riêng chi tiết 02 để thay trên cụm V7.
- Đã kiểm đường tháo M7, chìa, dây, các mặt tỳ và đọc lại STL. Bản FreeCAD, ảnh và kết quả ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V8/`. Chưa thử tải.

## Rà soát chốt, dụng cụ và đường dây tay cầm · V9 · 2026-11-30

- Đã tìm ra lỗi khiến hai chốt cổ báng Ø3 × 10 không thể ngồi hết vào máng V8. Bổ sung lỗ tròn và lỗ dài, sửa bậc nhỏ ở vai, mở đường đưa chìa từ gót và tách dây khỏi hốc vít hộp. Mã in thay đổi là 02 và 03.
- Tệp CAD, phôi đầu nhận có lỗ mồi, ảnh và phép đo ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V9/`. Độ khít theo sai số máy in, độ bền và thao tác khi đi dây thật chưa thử.

## Dung sai thao tác tháo nguyên đầu kẹp · V10 · 2026-11-30

- V9 chỉ còn 0,072 mm giữa clip và máng khi rút 7,5 mm, đã cạ ở 8 mm. V10 sửa lòng máng 02 để có thể đưa đầu kẹp ra khoảng 9–10 mm trước khi nhấc. Mã in thay cho V9 là 02.
- Có mẫu in thử bắt bằng bốn M3 × 14 để ướm clip, stator và thân motor đúng vị trí trên hộp. Khe nhỏ nhất 0,25 mm ở mặt sau clip theo trục. Tệp máy, mẫu thử và số liệu ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V10/`.
- Đã kiểm đường tháo cả cụm trên tay cầm và đường đưa vào cổ tay robot theo tư thế CAD nguồn. Ảnh tháo lắp và mặt cắt khe hở ở `Kiem_Lap_M7/`. Phần cần thử thật còn lại là độ khít ở mặt sau clip và độ cứng của vùng đã mở rộng trong lòng máng.

## Gá VIVE cố định bằng vít bên và sửa lối dây vai báng · V11 · 2026-11-30

- Macro V11 do Codex viết dở chưa từng chạy. Đã chạy bằng FreeCADCmd (flatpak) và sửa ba lỗi kiểm: dung sai diện tích mặt tựa 1,5 → 8 mm² (lệch thực 3,95 mm² do lối dây xuyên mặt ghép), và bốn lỗ rỗng kín Ø2,75 trong hộp trên làm STL có 5 thành phần (đã loại).
- Kết quả: lối dây sau vai còn 1,616 mm vách, diện tích hở ngoài ý muốn 115,12 → 0 mm², đế VIVE bắt 2 vít M3×14 ngang + vít 1/4″–20, STL 01/03/06 đều kín 1 thành phần, STEP 94 khối. Tệp ở `~/Downloads/B601_Data_Gripper/Hai_Nut_Bouton_V11/` (Kiem_Tra_V11.json). Chưa in thử, chưa đo độ khít/độ cứng.

## Nhận diện USB-CAN UTC-T01 trên Ubuntu · 2026-12-02

- Ubuntu tạo `can0` qua driver `peak_usb` cho bộ USB-CAN người dùng báo là UTC-T01. Thiết bị khai báo `XCAN-USB` với USB ID `0c72:000c`. Giao diện ở trạng thái `DOWN/STOPPED`. [Kết quả kiểm tra tại máy](EXPERIMENTS.md#nhận-diện-usb-can-utc-t01--2026-12-02)
- Bước tiếp theo cần quyền quản trị Ubuntu để bật `can0` ở chế độ `listen-only`, 1 Mbit/s, rồi thu khung thụ động. Kết nối bus tới các motor chưa được xác minh.
- Sau khi người dùng bật `can0`, xác nhận `UP`, `LISTEN-ONLY` ở 1 Mbit/s. Thu thụ động 15 giây được 0 khung và chưa thấy ID motor nào. Bộ đếm RX dropped tăng 25 → 26 giữa hai lần đọc trước và sau phép thu, RX/TX packet vẫn bằng 0. Chưa xác định nguyên nhân hoặc tải bus. [Kết quả và log](EXPERIMENTS.md#thu-can-thụ-động-qua-utc-t01--2026-12-02)

## Chuẩn bị thử riêng kẹp J7 · 2026-12-02

- Người dùng xác nhận đã cấp nguồn và yêu cầu thử riêng kẹp. Seeed xác định J7 là RS00, CAN ID 7. `HardwareSession` phát ENABLE đến J1–J6 khi mở profile điều khiển. Cấu hình J7 vẫn chưa xác minh dấu, zero và hành trình thật. Bước tiếp theo là đọc định danh riêng ID 7 sau khi chuyển SocketCAN khỏi `LISTEN-ONLY`. [Kiểm tra điều kiện](EXPERIMENTS.md#kiểm-tra-điều-kiện-thử-riêng-j7--2026-12-02)
- Khi `can0` chuyển sang chế độ phát/nhận, J7 phản hồi GET_ID và 5 lượt đọc tham số. Đọc được 48,18 V, 0,000460 rad, `run_mode=0` (MIT), `canTimeout=0` (watchdog CAN của motor tắt theo tài liệu). Chưa cấp lực hoặc ghi tham số. Cần xác nhận khoảng hở cơ khí và phương án dừng tại chỗ trước phép thử chuyển động. [Đọc J7](../artifacts/hardware/utc_t01_20261202/j7_readback.json)
- Sau xác nhận điều kiện tại chỗ, thử mở riêng J7 từ mốc đóng với bước đặt 0,09 rad. Góc motor sau khi dừng tăng 0,03988 rad (2,29°). Thử dừng ở mẫu phản hồi tốc độ 0,613 rad/s, vượt ngưỡng 0,45 rad/s. J7 xác nhận STOP ở `RESET`, đọc lại giới hạn mô-men và watchdog gốc. Tất cả khung phát nhắm ID 7. [Kết quả thử](EXPERIMENTS.md#thử-mở-nhẹ-kẹp-j7--2026-12-02)
- Sau khi người dùng báo bước đầu khó quan sát, thử lại riêng J7 ở chế độ CSP với điểm đặt +0,32 rad. Encoder sau STOP tăng 0,31861 rad (18,25°), đỉnh tốc độ báo 0,201 rad/s. J7 xác nhận RUN và RESET, đọc lại chế độ và các giới hạn gốc. Chưa đo khe má kẹp. [Kết quả thử CSP](EXPERIMENTS.md#thử-mở-j7-với-hành-trình-dễ-quan-sát--2026-12-02)

## Control Studio đọc encoder robot thật · 2026-12-02

- Khôi phục tab Kịch bản Thực tế bị thiếu để mở GUI. Chạy `b601.desktop --monitor-real` trên Ubuntu, mô hình MuJoCo hiển thị số đo từ cả 7 encoder trên `can0` qua UTC-T01. Chế độ này khóa điều khiển motor. Dấu/zero chưa hiệu chuẩn trên robot thật. [Ảnh cửa sổ](../artifacts/hardware/utc_t01_20261202/control_studio-monitor.png), [đối chiếu CAN](../artifacts/hardware/utc_t01_20261202/control_studio-monitor_can.json), [hướng dẫn](guides/control-studio.md)

## Chuẩn bị điều khiển J1–J6 từ Control Studio · 2026-12-02

- Mở lại Control Studio và xác nhận người dùng muốn điều khiển tay máy thật, đã bắt cứng đế, có giá đỡ và E-stop. Đọc J1–J6 thành công 36/36 yêu cầu. Watchdog firmware đều tắt, dấu/zero chưa xác minh. Giữ chế độ quan sát trong khi lấy mốc hiệu chuẩn. Profile thử một trục hiện chưa có cơ chế chọn ID riêng và cần sửa trước khi thử từng trục. [Số liệu đọc](../artifacts/hardware/utc_t01_20261202/arm_j1_j6_readiness.json)

## Chế độ Nhích khớp thật trong Control Studio · 2026-12-02

- Mở GUI với `b601.desktop --real-jog`. Thẻ **Nhích khớp thật** chọn J1–J6, bước đặt ±1°, Dừng/Esc. Chỉ drive được chọn nhận lệnh. Giữ bước bị khóa khi chưa xác minh dấu/zero, thiếu encoder mới hoặc drive đang trong trạng thái khóa sau lỗi. [Hướng dẫn](guides/control-studio.md#nhích-từng-khớp-thật), [ảnh GUI](../artifacts/hardware/utc_t01_20261202/control_studio-real_jog.png)
- Kiểm thử tập trung 21/21 đạt. GUI đang chạy thật ở trạng thái khóa phù hợp với cấu hình, nhận 7/7 encoder. Chưa chạy bước có cấp lực cho J1–J6. [Kiểm chứng](EXPERIMENTS.md#kiểm-thử-chế-độ-nhích-khớp-thật--2026-12-02)

## HAC DE trong chế độ Nhích khớp thật · 2026-12-02

- Thẻ **Nhích khớp thật** có **Servo vị trí (CSP)** và **HAC DE (mô-men)**. HAC DE dùng lõi C++17 và mô hình danh nghĩa Pinocchio cho bước ±1°, chỉ phát mô-men đến drive đã chọn. Dấu/zero và góc mới của cả sáu khớp là đầu vào của mô hình. Servo CSP vẫn kiểm khớp đang thử.
- Đã mở GUI với HAC DE được chọn. 22 kiểm thử tập trung đạt. Ubuntu nhận 7/7 encoder, phần điều khiển vẫn khóa do chưa xác minh dấu/zero. Chưa cấp lực J1–J6 bằng HAC DE trên máy thật. [Ảnh GUI](../artifacts/hardware/utc_t01_20261202/control_studio-hac_de.png), [log CAN](../artifacts/hardware/utc_t01_20261202/control_studio-hac_de_can.json)

- Đã thêm lối tắt **B601-RS Control Studio** trên Desktop Ubuntu. Lối tắt mở thẻ **Nhích khớp thật** và dùng khóa phiên để tránh mở trùng từ cùng biểu tượng.
- Khi người dùng báo GUI chỉ đọc, xác nhận lối tắt mở đúng `--real-jog` và các trục vẫn chưa xác minh dấu/zero. Bắt đầu đối chiếu J1 bằng 12 mẫu encoder, trung vị +0,370°. Chờ đối chiếu vị trí cơ khí tại chỗ. [Số liệu J1](../artifacts/hardware/utc_t01_20261202/j1_calibration_baseline.json)

## Kiểm tra thanh điều khiển robot thật · 2026-12-02

Đã sửa ô **Robot thật** và ô **Điều khiển** trên thanh công cụ. Lối tắt Desktop mở bản đã sửa. Đã thử chuyển qua lại Quan sát/Nhích, Servo/HAC và mở cấu hình J6 ngay trong cửa sổ trên Ubuntu. CAN nhận 7/7 encoder. Bước ±1° còn khóa theo hiệu chuẩn thực tế. [Kết quả trên cửa sổ đang chạy](../artifacts/hardware/utc_t01_20261202/control_studio_toolbar.json)

## Giữ vị trí liên tục & thanh trượt toàn dải trong Control Studio · 2026-12-02

- **Nguyên nhân đã xác định:** (1) `AxisJog.run()` trước đây ngắt lực (`STOP` → `MotorMode.RESET`) ngay sau mỗi bước, làm tay máy mất mômen giữ; (2) kéo thanh trượt bị kẹp cứng `MAX_STEP_DEG = 15°` mỗi lượt và bật lại `.configure()` mỗi 25 ms làm đứt kéo; (3) giới hạn `3,0 N·m` ở J1–J3 và `1,5 N·m` ở J4–J6 nhỏ hơn mômen trọng lực tĩnh khi tay vươn (`~7,3 N·m` tại J3 theo Pinocchio), khiến lượt kéo thứ 2–3 bị chặn.
- **Triển khai:** bổ sung [AxisHoldController](../b601/axis_jog.py) (`GRAVITY_HOLD` 11/11/11/5/5/5 N·m, ramp vận tốc `0,25 rad/s` theo CSP 50 Hz hoặc HAC DE 250 Hz, giữ liên tục sau khi tới đích), nối vào [HardwareSession](../b601/app_session.py) với truy vấn encoder thụ động cho các khớp chưa bật và ghi mẫu đồ thị 50 Hz, cùng nút `Dừng giữ`, `Thả khớp`, `Thả tất cả (STOP)` và kéo thanh trượt toàn dải trong [desktop.py](../b601/desktop.py) & [desktop_panels.py](../b601/desktop_panels.py).
- **Kiểm chứng (giả lập bus CAN / GUI ngoại tuyến, chưa chạy trên tay máy thật):** bộ kiểm thử [test_axis_jog.py](../tests/test_axis_jog.py), [test_control_studio.py](../tests/test_control_studio.py), `test_sim_link.py`, `test_hw_safety.py`, `test_robstride_can.py` đạt **34/34 ca**. Việc thử trực tiếp trên robot thật cần người vận hành xác nhận giá đỡ và E-stop tại chỗ.

## Chuyển bộ điều khiển MoveIt 2 sang HAC DE & kiểm chứng trong Docker · 2026-12-02

- **Đổi mặc định MoveIt sang HAC DE:** đặt mặc định `B601_ROS_CONTROLLER="hac_de"` trong [ros_sim.py](../b601/ros_sim.py) và hàm `ros_command()` / `Desktop.open_ros()` của [desktop.py](../b601/desktop.py) (mount thêm `artifacts/` vào `/work/artifacts:ro` để nạp `libb601_hac_rt.so` và `hac_optimize/locked.json`).
- **Tách phụ thuộc `scipy` / `pinocchio` cho container `b601-ros-sim:jazzy`:** thêm nội suy Hermite thuần NumPy tại [hermite.py](../b601/hermite.py), inlined `_joint_knots` trong [native_rt.py](../b601/native_rt.py) và thêm fallback `_MuJoCoNominalDynamics` trong [grasp_sim.py](../b601/grasp_sim.py) khi container ROS 2 không cài sẵn Pinocchio.
- **Nghiệm thu E2E MoveIt 2 + HAC DE trong Docker:** chạy `ros2/start_sim.sh false` + `ros2/smoke.py` trong `b601-ros-sim:jazzy`. Kết quả đạt `MoveItErrorCodes.SUCCESS`, `final_err = 0.0000 rad`, `peak_track_err = 0.0006 rad`, `peak_tau = 6.99 N·m`, kẹp đạt `0.0241 m` (đích `0.025 m`). Xem [ros-hac-e2e.log](../artifacts/desktop/ros-hac-e2e.log).

## Cầu nối MoveIt 2 -> CAN robot thật (`ros_real`) · 2026-12-02

- **Thực thi quỹ đạo CAN cho tay máy thật:** thêm [real_trajectory.py](../b601/real_trajectory.py) (`RealTrajectoryExecutor` bọc `AxisHoldController`: kiểm tra 6 khớp đã xác minh, giới hạn `0,6 rad/s`, sai số bám `0,15 rad`, tự giữ 6 khớp sau khi chạy và `STOP`/khôi phục tham số khi kết thúc), node ROS 2 [ros_real.py](../b601/ros_real.py) (`CONTROL_PERIOD = 4 ms` cho HAC DE hoặc `20 ms` cho CSP, khóa an toàn `B601_REAL_CONFIRM=1`), và script [start_real.sh](../ros2/start_real.sh).
- **Tương thích Docker `b601-ros-sim:jazzy`:** chuyển `pinocchio` và `scipy` trong [axis_jog.py](../b601/axis_jog.py) sang nạp lười với fallback `MuJoCoDynamics` không ma sát khi chạy HAC DE trong container không có Pinocchio.
- **Kiểm chứng (giả lập CAN `FakeMultiBus` & nạp Docker ngoại tuyến, chưa cấp lực robot thật):** [test_real_trajectory.py](../tests/test_real_trajectory.py), [test_axis_jog.py](../tests/test_axis_jog.py), [test_sim_link.py](../tests/test_sim_link.py), [test_control_studio.py](../tests/test_control_studio.py) đạt **30/30 ca**; kiểm tra nạp `b601.ros_real` và khởi tạo vòng lặp HAC DE thành công trong `b601-ros-sim:jazzy`. Việc chạy trên tay máy thật cần `B601_REAL_CONFIRM=1`, giá đỡ và nút E-stop tại chỗ.

## Đại tu quy trình điều khiển & trạng thái động cơ Enable/Disable trên Control Studio · 2026-12-02

- **Khắc phục lỗi nền & hợp nhất luồng:**
  - Gỡ bỏ sự phân nhánh giữa mở app mặc định và `--real-jog` (khi chọn `Robot thật (SocketCAN)` luôn poll encoder `0x7019` và cho phép điều khiển an toàn; giữ `--monitor-real` là chế độ chỉ đọc cứng).
  - Sửa lỗi `_AxisCanChannel._exchange_for()` nuốt khung CAN của các khớp thụ động thông qua callback `on_unmatched` và poll xoay vòng toàn bộ slot chưa Enable mỗi 15 ms.
  - Sửa `AxisHoldController.enable_axis()` chế độ `HAC DE` khởi tạo `previous_torque` theo trọng lực tĩnh `bias[axis]` thay vì `0,0 N·m`, đồng thời thêm `HOLD_REST_MARGIN_RAD` vào `_build_hold_hac_loop()`.
  - Hỗ trợ `Enable` / `Disable` và điều khiển CSP cho **Kẹp J7 (ID 7)** trong [axis_jog.py](../b601/axis_jog.py) & [app_session.py](../b601/app_session.py), kèm `clear_lockout_and_reconnect()` và chặn `reload_hw_config()` khi đang có động cơ bật.
- **Giao diện trạng thái động cơ tường minh ([desktop_panels.py](../b601/desktop_panels.py), [desktop.py](../b601/desktop.py)):**
  - Gộp hai tab điều khiển khớp trùng lặp thành một thẻ **Động cơ & Khớp**, ẩn dropdown `An toàn HW` ở chế độ robot thật và giữ một bộ chọn `Bộ điều khiển` duy nhất (khóa đổi khi `J1–J6` đang `ENABLED`).
  - Bổ sung trạng thái tường minh **`DISABLED` / `ENABLED`** cho từng khớp `J1–J6`, `Kẹp J7`, **`Enable tất cả (J1–J6)`**, **`Disable tất cả (STOP)`**, **`Dừng chuyển động (Esc)`**, **`Xóa khóa / Kết nối lại`**, xác nhận an toàn 1 lần khi `Enable` và cảnh báo đóng cửa sổ khi còn động cơ `ENABLED`. Thanh trượt và nút `±` chỉ mở sau khi `Enable` tường minh.
- **Kiểm chứng (giả lập bus CAN / GUI Tk ngoại tuyến, chưa cấp lực trên robot thật):** [test_axis_jog.py](../tests/test_axis_jog.py), [test_control_studio.py](../tests/test_control_studio.py), [test_real_trajectory.py](../tests/test_real_trajectory.py), [test_virtual_can_plant.py](../tests/test_virtual_can_plant.py), [test_hw_safety.py](../tests/test_hw_safety.py), [test_robstride_can.py](../tests/test_robstride_can.py), [test_sim_link.py](../tests/test_sim_link.py) đạt **48/48 ca**. Việc vận hành trên tay máy thật vẫn yêu cầu người vận hành xác nhận giá đỡ và E-stop tại chỗ.

## Chuẩn hóa giới hạn mô-men xoắn phần cứng (Peak 36/14 N·m & Nominal 11/5 N·m) · 2026-12-02

- **Thông số & kiểm tra biên ([hw_config.py](../b601/hw_config.py)):** khai báo chuẩn `NOMINAL_TORQUE_NM = (11, 11, 11, 5, 5, 5)`, `PEAK_TORQUE_NM = (36, 36, 36, 14, 14, 14)`, `GRIPPER_NOMINAL_TORQUE_NM = 5,0`, `GRIPPER_PEAK_TORQUE_NM = 14,0`, enum `TorqueBudget` (`NOMINAL` / `PEAK`) và kiểm tra trần phần cứng trong `validate_hw_config()`. Giữ nguyên các tệp mô phỏng đã khóa trong `FROZEN_FILES`.
- **Điều khiển & giao diện ([axis_jog.py](../b601/axis_jog.py), [app_session.py](../b601/app_session.py), [desktop_panels.py](../b601/desktop_panels.py), [desktop.py](../b601/desktop.py)):**
  - `AxisHoldController` và `HardwareSession` hỗ trợ chuyển `TorqueBudget` khi động cơ đang `DISABLED`, áp dụng trần `11/5 N·m` hoặc `36/14 N·m` cho `J1–J6` và `min(max_torque_nm, 5/14 N·m)` cho `Kẹp J7`.
  - Tách riêng mô-men motor `J7` (N·m) trên `JointHealth` khỏi lực kẹp (N) trên đồ thị. Bảng chẩn đoán thêm cột `Nom / Peak` (`11 / 36` cho `J1–J3`, `5 / 14` cho `J4–J7`), cảnh báo màu khi vượt `Nominal` hoặc gần `Peak`, ô chỉnh `Max J7 (N·m)` trong cấu hình, và thanh chọn giới hạn mô-men trong khung `Trạng thái động cơ (CAN)`.
- **Kiểm chứng (giả lập CAN / Tk GUI ngoại tuyến):** chạy lại toàn bộ 7 bộ kiểm thử (`test_axis_jog.py`, `test_control_studio.py`, `test_real_trajectory.py`, `test_virtual_can_plant.py`, `test_hw_safety.py`, `test_robstride_can.py`, `test_sim_link.py`) đạt **51/51 ca** (`27.93 s`). Chưa cấp lực chạy trên robot thật.

## Sửa giới hạn dòng `0x7018` (`limit_cur`) và trần `0x700B` theo `TorqueBudget` · 2026-12-02

- **Chẩn đoán trực tiếp từ `can0` (chỉ đọc `PARAM_READ`):** đọc 7 drive thật cho thấy `J1–J3` có `0x700B = 36,0 N·m` nhưng **`0x7018 (limit_cur) = 3,6 A`** (~`2,6 N·m`), còn `J4–J7` có `0x700B = 4,0 / 2,0 / 1,0 / 1,0 N·m` và `0x7018 = 2,4 / 1,2 / 0,67 / 0,67 A`.
- **Khắc phục ([axis_jog.py](../b601/axis_jog.py)):** thêm `CURRENT_LIMIT = 0x7018` và `torque_to_current_limit_a()` (`RS06`: `11 N·m → 14,3 A`, `36 N·m → 50,0 A`; `RS00`: `5 N·m → 4,7 A`, `14 N·m → 15,5 A`), bỏ kẹp theo `old_torque` thấp hơn trên drive trong `AxisHoldController._arm_drive()`, và tự động khôi phục cả `0x700B` lẫn `0x7018` về giá trị gốc khi `Disable`/`STOP`.
- **Kiểm chứng (giả lập CAN `FakeJoint` & GUI ngoại tuyến, chưa cấp lực trên robot thật):** 7 bộ kiểm thử (`test_axis_jog.py`, `test_control_studio.py`, `test_real_trajectory.py`, `test_virtual_can_plant.py`, `test_hw_safety.py`, `test_robstride_can.py`, `test_sim_link.py`) đạt **52/52 ca** (`29.12 s`).

## Chống rung ramp CSP, debounce tốc độ & hiển thị lỗi tự ngắt khớp · 2026-12-02

- **Làm mượt ramp CSP & lọc xung tốc độ ([axis_jog.py](../b601/axis_jog.py)):** chuyển `_step_csp()` sang chu kỳ `100 Hz` (`HOLD_CSP_INTERVAL_S = 0,010 s`) với hồ sơ vận tốc hình thang giới hạn gia tốc (`HOLD_CSP_RAMP_ACC_RAD_S2 = 1,2 rad/s²`) thay cho bước nhảy tốc độ tức thời ở `50 Hz`; nâng ngưỡng cắt tốc độ lên `1,50 rad/s` kèm bộ lọc `3` mẫu liên tiếp (`HOLD_FAULT_DEBOUNCE_SAMPLES = 3`) cho tốc độ/mô-men (vẫn ngắt ngay khi góc ngoài giới hạn hoặc mất `RUN`).
- **Lưu và hiển thị nguyên nhân tự ngắt ([app_session.py](../b601/app_session.py), [desktop.py](../b601/desktop.py)):** bổ sung `axis_fault_reasons` trên `SessionTelemetry`, bỏ bộ lọc từ khóa bỏ sót thông báo worker, hiển thị cảnh báo đỏ **`TỰ NGẮT: <lý do>`** ngay dưới dòng khớp bị tắt cho tới khi bấm `Enable` lại, và ghi log sự kiện phần cứng ra `artifacts/hardware/control_studio.log`.
- **Kiểm chứng (giả lập CAN & GUI Tk ngoại tuyến, chưa cấp lực trên robot thật):** 7 bộ kiểm thử (`test_axis_jog.py`, `test_control_studio.py`, `test_real_trajectory.py`, `test_virtual_can_plant.py`, `test_hw_safety.py`, `test_robstride_can.py`, `test_sim_link.py`) đạt **54/54 ca** (`30.17 s`).

## Ổn định vòng HAC DE trên phần cứng & pipeline CAN TX→RX · 2026-12-02

- **Nguyên nhân rung mạnh / tự ngắt tốc độ khi chạy HAC DE trên `J2/J3` ([axis_jog.py](../b601/axis_jog.py)):**
  - `_step_hac()` trước đó gọi `_feedback_for()` tuần tự từng trục, khiến 6 trục bị trễ vòng (`9–15 ms` + `1–2` tick), làm sụt dự trữ pha của khâu vi phân phía host (`Kp_J3 ≈ 175 N·m/rad`, `Kp_J4 ≈ 179 N·m/rad` quanh 0, `ζ_hac ≈ 0,20` ở `scale=0,5`) và kích thích dao động tự kích trên `J2/J3/J4` khi `drive_kd = (3, 3, 3, 0.8, 0.6, 0.5)`.
  - `_step_hac()` vẫn dùng `HOLD_RAMP_ACC_RAD_S2 = 4,0 rad/s²` gây giật `M @ ddq_ref` qua khớp ghép `J2/J3`, chưa lọc thông thấp vận tốc `dq_full` đưa vào HAC DE, và `freeze_all()` cắt ngay `dq_ref_urdf = 0` nên làm `CommandGuard` trong `b601-real-ros` mắc kẹt lỗi `invalid_reference`. Ngoài ra tiến trình `b601.desktop` chạy từ `15:59` vẫn mang ngưỡng cắt tốc độ cũ (`0,775 rad/s` 1 mẫu, chưa có `axis_fault_reasons` và log).
- **Khắc phục ([axis_jog.py](../b601/axis_jog.py)):**
  - Chuyển `_step_hac()` sang **gửi–nhận CAN theo lô (batch TX→RX)** để giữ chu kỳ vòng 6 trục sát 250 Hz và forward khung không khớp cho passive encoder listener.
  - Dùng hồ sơ gia tốc mượt `HOLD_HAC_RAMP_ACC_RAD_S2 = 1,2 rad/s²`, tăng giảm chấn nội bộ không độ trễ tại drive `HOLD_HAC_DRIVE_KD = (5.0, 7.0, 6.0, 1.8, 1.2, 0.8)`, điều chỉnh hệ số sửa host theo khớp `HOLD_HAC_CORR_SCALES = (0.38, 0.38, 0.30, 0.25, 0.35, 0.25)`, thêm bộ lọc thông thấp bậc 1 (`τ = 12 ms`) trên `filtered_dq_urdf` đưa vào HAC DE (giữ nguyên đọc `dq_motor_rad_s` thô để kiểm tra an toàn), nâng slew `HOLD_HAC_TORQUE_RATE_NM_S = (180, 180, 180, 90, 90, 90)`, và cập nhật `freeze_all()` cho HAC DE giảm tốc động học mượt kèm đặt lại `guard` khi fault.
- **Kiểm chứng (MuJoCo + giả lập CAN ngoại tuyến, chưa cấp lực lại trên robot thật):** [test_axis_jog.py](../tests/test_axis_jog.py) thêm ca kiểm batch 6 trục + `freeze_all()` không `invalid_reference` và ca vòng kín MuJoCo tắt ma sát với chu kỳ `12 ms` (`J2/J3` đỉnh tốc `< 0,60 rad/s`, tail RMS `< 0,04 rad/s`). Tổng 7 bộ kiểm thử (`test_axis_jog.py`, `test_control_studio.py`, `test_real_trajectory.py`, `test_virtual_can_plant.py`, `test_hw_safety.py`, `test_robstride_can.py`, `test_sim_link.py`) đạt **56/56 ca** (`33,84 s`). Chưa kiểm chứng lại trên robot thật; không thay đổi các tệp trong `FROZEN_FILES` hay `configs/b601_rs_bringup.json`.

## Chính sách giữ vị trí an toàn khi lỗi — không tự gửi lệnh `STOP` & sửa tắc CAN · 2026-12-02

- **Chẩn đoán sự cố thực tế tại `16:30:52–53` ([control_studio.log](../artifacts/hardware/control_studio.log) & `ip -s link show can0`):**
  - `pcan_usb` (`qlen = 10`) rớt gói RX của `J4` khi 6 drive phản hồi đồng thời (`RX dropped: 26`), khiến nhánh `_fault_release_axis()` cũ tự gửi `STOP` nhả `J4` và chặn khôi phục tham số làm đói nhịp `J2`/`J5`.
  - Ngay sau đó độ võng trọng lực `+5,17 N·m` (`~2,3° > RESUME_POSITION_RAD 0,025 rad`) kích `HAC DE dừng do invalid_reference` bên trong `_step_hac()`, ngắt cả phần phát lệnh giữ lẫn vòng đọc encoder thụ động `0x7019` khiến `can0` mất hoàn toàn lưu lượng `TX/RX`.
- **Khắc phục ([axis_jog.py](../b601/axis_jog.py), [app_session.py](../b601/app_session.py), [desktop.py](../b601/desktop.py)):**
  - **Không bao giờ tự gửi `STOP` khi có lỗi:** thay toàn bộ `_fault_release_axis()` bằng `_latch_fault_hold()` (dừng chuyển động và chuyển sang giữ trọng lực + giảm chấn `dq = 0` trong khi giữ nguyên `MotorMode.RUN`); chỉ gửi `STOP` khi người vận hành bấm `Disable` / `Disable tất cả (STOP)` hoặc đóng app. Nếu drive tự rơi về `RESET` (ví dụ ngắt nguồn/E-stop), `_handle_external_reset()` ghi nhận lỗi mà không gửi `STOP` và hoãn khôi phục tham số cho tới khi không còn trục nào đang giữ.
  - **Chống tắc & rớt gói CAN:** giãn nhịp phát lô `HOLD_HAC_TX_GAP_S = 150 µs` trên SocketCAN thật, pre-drain RX trước mỗi chu kỳ, dung thứ tới `4` nhịp rớt phản hồi (`HOLD_CAN_MISS_WARN_SAMPLES = 5`) mà vẫn phát lệnh giữ liên tục, xử lý `result.status != Status.TRACKING` bằng tính trực tiếp hoặc bù trọng lực thay vì ném ngoại lệ chặn CAN, và luôn giữ vòng poll thụ động `0x7019` chạy kể cả khi step gặp lỗi.
  - **Hiển thị UI:** khớp đang giữ khi có cảnh báo hiển thị **`ENABLED (GIỮ AN TOÀN) · ... · ⚠ <lý do>`** màu đỏ và vẫn giữ nút `Disable`.
- **Kiểm chứng (giả lập CAN & GUI Tk ngoại tuyến, chưa cấp lực lại trên robot thật):** [test_axis_jog.py](../tests/test_axis_jog.py) thêm 2 ca (`test_axis_hold_never_sends_stop_on_can_timeout_or_soft_fault`, `test_axis_hold_hac_de_recovers_from_gravity_sag_without_invalid_ref_lockout`) và [test_control_studio.py](../tests/test_control_studio.py) kiểm nhãn `ENABLED (GIỮ AN TOÀN)`. Cả 7 bộ kiểm thử đạt **58/58 ca** (`31,98 s`).

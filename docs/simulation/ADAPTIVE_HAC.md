# HAC thích nghi tải cho B601-RS

## Điều khiển và nhận dạng tại 250 Hz

Tầng trên gửi `Reference(timestamp, q_d, dq_d, ddq_d)` qua `ArmLoop`. Dùng `e = q_d - q` và `de = dq_d - dq`. Giá trị nửa miền vị trí `[.16,.16,.16,.16,.16,.16]` rad, nửa miền tốc độ `[1.35,1.6,2.9,4.9,3.2,4.5]` rad/s và momen phản hồi cực đại `[12,17,12,6.5,4.5,3.5]` N·m lấy từ HAC trước. Bộ giới hạn giữ trần `[20,20,20,8,8,8]` N·m và tốc độ đổi `[500,500,500,200,200,200]` N·m/s. Trần mô phỏng và momen định mức của motor được ghi riêng. [Lõi HAC](../../b601/adaptive.py), [giao diện](../../b601/runtime.py).

Mô hình đơn vị đặt 1 kg tại COM cách TCP 60 mm theo trục X cục bộ âm, bán kính quán tính hình cầu 35 mm như mô hình tải trước. Tại cùng trạng thái đo, lấy chênh lệch ma trận khối lượng `ΔM = M₁ − M₀` và chênh lệch bias động lực học `Δb = b₁ − b₀` với mô hình rỗng. Bộ điều khiển gửi momen yêu cầu

```text
τ = b₀(q,dq) + D*dq_d + M₀(q)*ddq_d
    + m_hat*(Δb(q,dq) + ΔM(q)*ddq_d)
    + τ_HAC(e,de,m_hat).
```

Bộ quan sát dùng momen actuator thực áp dụng ở **khoảng 4 ms vừa kết thúc**. Với thay đổi vận tốc đo `Δdq`, tính xung lượng danh nghĩa `M₀_mid*Δdq + dt*(b₀ + D*dq)_mid` và xung lượng tăng cho 1 kg `ΔM_mid*Δdq + dt*Δb_mid`; chỉ số `mid` biểu thị trung bình hai đầu khoảng đo. Cộng theo cửa sổ 32 tick (128 ms) rồi chia từng khớp theo trần momen để hồi quy vô hướng giữa phần xung lượng còn dư và xung lượng tăng trên mỗi kg. Việc cộng xung lượng giảm ảnh hưởng nhiễu so với vi phân vận tốc từng mẫu. Bắt đầu ở 0 kg, yêu cầu ít nhất bốn khoảng đo, giữ ước lượng khi chuẩn độ nhạy nhỏ hơn 0,025 kg⁻¹, bão hòa 0–5 kg, lọc bậc nhất 32 ms và giới hạn tốc độ 80 kg/s. MuJoCo áp dụng cùng một lệnh trong cả bốn bước tích phân 1 ms. Bộ quan sát đưa momen đã áp dụng vào lần tính tiếp theo.

Mô hình tải khi chuyển là hai hệ quán tính có cùng hình học tay. Tại tick đổi tải, copy góc, vận tốc và thời gian mô phỏng, với giả định ghép hoặc nhả tải không gây xung cơ học. Giá trị tải thật, tiếp xúc và gia tốc chính xác của plant chỉ thuộc bộ tạo ca và chấm kết quả. Cấu hình kiểm chứng giả thiết hình học và vị trí COM của tải. [Ca tải và harness](../../b601/adaptive_trials.py).

## Mặt luật ngôn ngữ

Với `α = μ(L)`, `β = 1 − α = μ(V)`, bảy nút chuẩn hóa là `[−1, −α(1+β), −α, 0, α, α(1+β), 1]` cho `MIN,VN,N,W,P,VP,MAX`. Trung tâm là `W`, hai phía đối xứng. Độ phân giải 9 thêm `LN,LP` tại `±α²`; độ phân giải 11 thêm `VVN,VVP` tại `±(α(1+β)+αβ²)`. Công thức dùng toán tử `L` hướng vào trung hòa và lặp toán tử `V` hướng về biên. Bộ tuning giữ ba `α` từ bản HAC trước và chỉ chỉnh nhãn đầu ra của các ô.

Mỗi bảng tăng theo cả hai trục, phản đối xứng quanh trung tâm, trung hòa tại `(W,W)`, giữ dấu trên các trục và giữ cực trị tại hai góc đối nhau. Bước nhãn tối đa là hai bậc ở lưới 7 và ba bậc ở hai lưới tinh. Nội suy song tuyến tính thực hiện trên giá trị lượng hóa. Sáu khớp mỗi mốc tải có bảng riêng. Lấy hai mốc kề `m_hat` trong 0, 2,5, 5 kg và nội suy tuyến tính **sau** khi đánh giá hai mặt luật. Vì vậy chuyển qua mốc tải liên tục và giữ đơn điệu, phản đối xứng và điểm trung hòa.

## Tuning và chấm

- Seed tuning nhãn 671511. Tất cả nhánh có cùng 7 ca tuning và 16 ca lựa chọn, cùng 96 ứng viên ban đầu và shortlist 5. Mỗi đợt tám ứng viên lưu cấu hình đầy đủ cùng điểm từng ca và seed tái lập. Có thể tăng đến 192 rồi 384 ứng viên khi điểm tuning còn cải thiện theo mức đã chốt 0,5%. Thử lưới tinh hơn nếu tập chọn chưa đạt và dùng cùng ngân sách ở tất cả nhánh trong mỗi vòng.
- Nhánh đối chứng trước đây, một bảng mới, sáu bảng cố định, sáu bảng có feedforward ước lượng, và 18 bảng thích nghi dùng chung quỹ đạo và giới hạn. Hàm điểm gồm RMSE, tốc độ đổi momen, bão hòa, thời gian vượt định mức và phạt lỗi. Báo cáo hiệu năng ở 22 ca chỉ sau khi khóa cấu hình đã chọn bằng SHA-256.
- Đường tham chiếu phải có ít nhất 15% dự phòng momen ở từng khớp và nhịp độ đổi momen khả thi với từng mức tải của ca. Bước đổi tải báo riêng độ nhảy momen lý tưởng. Một ca dương hoàn thành khi không có lỗi trạng thái, tiếp xúc, vi phạm giới hạn, và đạt TCP RMSE ≤30 mm, đỉnh TCP ≤120 mm, đỉnh sai số khớp ≤0,3 rad. Đánh giá ước lượng trong ±0,5 kg, vào dải trong 2 s và giữ đến hết bản ghi, tối thiểu 0,25 s. Ca đổi tải phải có vận tốc thực khác không đã định ngưỡng 0,03 rad/s tại thời điểm đổi.

```bash
rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.adaptive_run preflight
rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.adaptive_run tune --workers 8
rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.adaptive_run benchmark
rtk env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m b601.adaptive_report
```

## Kết quả độc lập

Tập độc lập gồm 18 ca tải cố định (sáu mức tải × ba dạng chuyển động) và bốn ca đổi tải giữa lúc chuyển động. Trong các ca có nhiễu, độ lệch chuẩn là 0,8 mrad và 0,014 rad/s, trễ lệnh 16 ms. Mỗi ca có 0,48 s tham chiếu giữ ban đầu. RMSE chính tính cả đoạn giữ và khởi động để phản ánh thời gian tự nhận dạng từ 0 kg. [Benchmark chi tiết](../../artifacts/adaptive/benchmark.json).

| Bộ điều khiển | Ca đạt | TCP RMSE tất cả (mm) | TCP RMSE ca có tải (mm) |
|---|---:|---:|---:|
| HAC hiện tại | 15/22 | 147,329 | 170,575 |
| HAC một bảng tuning lại | 15/22 | 130,257 | 150,807 |
| HAC sáu bảng cố định | 16/22 | 120,298 | 139,276 |
| HAC sáu bảng cố định có bù tải ước lượng | 22/22 | 1,513 | 1,734 |
| HAC 18 bảng nội suy theo tải ước lượng | 22/22 | 2,004 | 2,303 |

Bản 18 bảng giảm 98,35% so với sáu bảng cố định trên 19 ca có tải, bao gồm các ca sáu bảng cố định mất bám. Trong 13 ca có tải cả hai cùng đạt, RMSE trung bình là 1,447 mm và 13,626 mm, giảm 89,38%. Sáu bảng có bù tải đạt RMSE thấp nhất trong ngân sách đã dùng. Kết quả xác nhận lợi ích của bù tải trong mô hình này, còn tác dụng cải thiện RMSE của việc nội suy bảng chưa được chứng minh. [Vết theo từng bộ điều khiển](../../archive/artifacts/adaptive/benchmark_traces.npz).

| Ca 5 kg | TCP RMSE (mm) | Vào dải ±0,5 kg từ khởi động (s) | Thời gian J2/J4 vượt định mức (s) |
|---|---:|---:|---:|
| Quỹ đạo khớp nhiều đoạn | 3,140 | 0,096 | 3,148 / 3,232 |
| Đường thẳng TCP | 4,579 | 0,104 | 0,732 / 3,972 |
| Bước qua dốc mượt | 4,164 | 0,096 | 2,180 / 0,308 |

| Đổi tải (kg) | Chuẩn tốc độ thực tại điểm đổi (rad/s) | TCP RMSE (mm) | Vào dải ±0,5 kg (s) |
|---|---:|---:|---:|
| 0 → 2,5 | 0,238 | 2,613 | 0,136 |
| 2,5 → 0 | 0,368 | 2,728 | 0,132 |
| 2,5 → 5 | 0,196 | 5,733 | 0,140 |
| 5 → 2,5 | 0,329 | 4,796 | 0,128 |

Bản 18 bảng giữ giới hạn momen và slew trong cả 22 ca. Hai ca bão hòa yêu cầu momen J4, gồm đường Cartesian cố định 5 kg và chuyển 5→2,5 kg. Momen thực áp dụng chạm 8 N·m. HOME ở 5 kg bị sàng lọc loại. Khi cố tình chạy ca âm trong MuJoCo, RMSE TCP là 431,52 mm và có 71 tick tự tiếp xúc. Các ca 5 kg chỉ xác minh quỹ đạo trong miền tư thế đã sàng lọc của mô hình, với COM tải giả định. Số giây vượt momen định mức cần được xét riêng trước bất kỳ kiểm chứng phần cứng nào. [Sàng lọc](../../artifacts/adaptive/preflight.json), [đồ thị đổi tải](../../artifacts/adaptive/load_changes.png).

## Tệp bàn giao

- [18 bảng luật ngôn ngữ](../../artifacts/adaptive/rules.md), [cấu hình khóa](../../artifacts/adaptive/locked.json), [log tuning](../../artifacts/adaptive/tuning.log), [kiểm chứng 115 vết](../../artifacts/adaptive/verification.json).
- Mặt luật ở ba mốc tải của [J1](../../artifacts/adaptive/rule_surface_J1.png), [J2](../../artifacts/adaptive/rule_surface_J2.png), [J3](../../artifacts/adaptive/rule_surface_J3.png), [J4](../../artifacts/adaptive/rule_surface_J4.png), [J5](../../artifacts/adaptive/rule_surface_J5.png) và [J6](../../artifacts/adaptive/rule_surface_J6.png).

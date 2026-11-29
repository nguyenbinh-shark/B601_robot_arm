# Bộ điều khiển HAC B601-RS

Các đầu vào là sai lệch vị trí `e=q_d−q` và tốc độ `ė=dq_d−dq`. Chuẩn hóa theo nửa miền đối xứng trước khi kẹp vào [−1, 1]. Momen phản hồi được tính bằng nội suy song tuyến tính trên hai trục ngữ nghĩa rồi nhân với nửa miền momen từng khớp. Tổng lệnh gửi mô phỏng là `τ = C(q,dq)dq + g(q) + D·dq_d + M(q)·ddq_d + τ_HAC`. Cùng mô hình danh nghĩa và feedforward được dùng trong đối chứng PD momen. Servo vị trí dùng các điểm đặt vị trí và tốc độ, bù thiên lệch và không dùng hạng gia tốc tham chiếu. Cả ba đi qua cùng bộ giới hạn momen và tốc độ đổi momen.

Các nửa miền cố định trước tuning:

| Đại lượng | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| Sai lệch góc (rad) | .16 | .16 | .16 | .16 | .16 | .16 |
| Sai lệch tốc độ (rad/s) | 1.35 | 1.60 | 2.90 | 4.90 | 3.20 | 4.50 |
| Momen phản hồi HAC (N·m) | 12 | 17 | 12 | 6.5 | 4.5 | 3.5 |

## Lượng hóa và bảng luật gốc

Dùng hai phần tử sinh âm/dương `c−,c+` với độ mờ `fm(c−)=fm(c+)=1/2`, gia tử giảm nhẹ `L` và tăng cường `V`, `μ(L)=α` và `μ(V)=β=1−α`. Độ mờ kế thừa `fm(hx)=μ(h)fm(x)`. Với `V` tăng cường chính nó, SQM cho `ν(W)=1/2`, `ν(c±)=1/2 ± α/2` và `ν(Vc±)=ν(c±) ± (1−β)β/2`. Sau phép đổi `2ν−1`, bảy nút từ nhỏ đến lớn là `[−1, −α(2−α), −α, 0, α, α(2−α), 1]`. Bảng dùng các nhãn biên MIN/MAX, hai phần tử sinh N/P, hai từ tăng cường VN/VP và trung hòa W. Gia tử L tham gia độ đo mờ. [Nguyen Cat Ho và Nguyen Van Long, Fuzzy Sets and Systems](https://www.sciencedirect.com/science/article/pii/S016501140600443X), [công thức SQM và ví dụ Very/Little](https://vjs.ac.vn/vjmech/article/download/293/pdf).

| e \ ė | MIN | VN | N | W | P | VP | MAX |
|---|---|---|---|---|---|---|---|
| MIN | MIN | MIN | MIN | MIN | VN | N | W |
| VN | MIN | MIN | MIN | VN | N | W | P |
| N | MIN | MIN | VN | N | W | P | VP |
| W | MIN | VN | N | W | P | VP | MAX |
| P | VN | N | W | P | VP | MAX | MAX |
| VP | N | W | P | VP | MAX | MAX | MAX |
| MAX | W | P | VP | MAX | MAX | MAX | MAX |

Tuning rời rạc đổi nhãn từng cặp ô đối xứng tâm. Mỗi hàng và cột không giảm, chênh tối đa hai bậc giữa hai ô kề, giữ trung hòa W, dấu trên hai trục và hai góc cực trị. Tuning ngữ nghĩa thay ba α độc lập trong [0,35, 0,65]. Bản gốc dùng α = 0,5 cho cả ba. Mã Python và C++17 được đối chiếu tại các nút và 10.000 cặp đầu vào ngoài/trong miền cho mỗi trong hai cấu hình bảng luật.

## Tuning offline

Seed 6711027. Có ba ca tuning, ba ca chọn và chín ca đánh giá độc lập, bao gồm một ca quá tải chủ đích. Mỗi nhánh có tuning được cấp 36 ứng viên trên cùng ba ca tuning, tính ứng viên gốc. Nhánh kết hợp dùng 24 lượt cho giai đoạn rời rạc, tính cả bản gốc, rồi 12 lượt ngữ nghĩa. Chọn trong năm ứng viên hợp lệ tốt nhất của từng nhánh dựa trên ba ca chọn. Hai đối chứng dùng cùng số lượt cho hai hệ số gain. Hàm điểm cộng sai số khớp, sai số TCP, tốc độ đổi momen, bão hòa, phần vượt định mức và phạt lỗi theo `b601/evaluate.py`.

| Phương án | Điểm chọn (thấp hơn tốt hơn) |
|---|---:|
| HAC gốc | .656067 |
| HAC điều chỉnh luật | .491818 |
| HAC điều chỉnh ngữ nghĩa | .452682 |
| HAC kết hợp | .432460 |
| PD momen | .378778 |
| Servo vị trí | .580432 |

Chọn HAC kết hợp để tích hợp theo ưu tiên điều chỉnh trực tiếp luật. So với bảng gốc, tám ô đổi nhãn và α lần lượt là [0,3784, 0,5625, 0,4184] cho e, ė, đầu ra. [tuning.json](../../artifacts/tuning.json) lưu bảng chữ, ô đổi, tất cả ứng viên, điểm từng ca, seed, miền cố định và mã băm. Cả PD và servo chọn hệ số vị trí ở biên trên tìm kiếm 2,15. Kết quả so sánh áp dụng trong ngân sách và hộp tìm kiếm đã công bố.

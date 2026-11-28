# 03. Ba Đề xuất Bài báo Khoa học & Phản biện Kiểu Reviewer (ICRA / IEEE RA-L / CoRL)

> **Nguyên tắc thiết kế:** Cả 3 đề xuất đều được thiết kế **khác biệt rõ rệt về đóng góp khoa học**, tận dụng tối đa lợi thế độc bản của bộ phần cứng **reBot-DevArm B601-DM + D435i + D405**, và đảm bảo **train/ablate hoàn toàn vừa khít trong 16 GB VRAM của RTX 4080** trong lộ trình 3–6 tháng.

---

## Ý tưởng #1 (Đề xuất Mũi nhọn): Visuo-Geometric & Sensorless Compliance VLA

### 1. Tên đề tài dự kiến & Câu hỏi nghiên cứu
* **Tên tiếng Anh dự kiến:** *Bridging Pre-Contact Geometry and Post-Contact Compliance: A Sub-Millimeter 3D and Sensorless Force-Aware VLA on Quasi-Direct-Drive Manipulators* (Tên hệ thống ngắn: **GeoComp-VLA**).
* **Venue mục tiêu lý tưởng:** **ICRA / IEEE RA-L (Q1)** hoặc **CoRL**.
* **Câu hỏi nghiên cứu (Research Question):**
  > *Làm thế nào để một mô hình VLA gọn nhẹ (< 600M tham số, chạy trên GPU 16 GB) thực hiện thành thạo các tác vụ tiếp xúc chính xác cỡ dưới milimet (sub-mm insertion, screwing, socket mating) mà KHÔNG cần cảm biến lực F/T 6 trục đắt tiền và không cần huấn luyện trên cluster đa GPU?*

### 2. Đóng góp cốt lõi (Novelty — Chuẩn phong cách Reviewer)
1. **Kiến trúc Cross-Phase Dual-Scale 3D + Torque VLA gọn nhẹ:** Đề xuất cơ chế hợp nhất không đối xứng giữa **3D toàn cảnh (D435i)**, **Point-Cloud/Depth cận cảnh dưới milimet ở cổ tay (D405)** và **mô-men dư không cảm biến (sensorless residual torque)** trên nền tảng Flow-Matching VLA (~500M tham số, dựa trên SmolVLM2), giải quyết đồng thời bài toán *pre-contact spatial alignment* và *post-contact compliance*.
2. **Bộ ước lượng ngoại lực không cảm biến kết hợp Học phần bù ma sát (PINN/Residual Friction Observer + Pinocchio) cho QDD:** Thay vì dùng cảm biến F/T \$3,000–\$5,000, mô hình dùng động lực học ngược Pinocchio kết hợp mạng hiệu chỉnh ma sát nhẹ theo trạng thái khớp trên động cơ Damiao (DM4340P/DM4310) để trích xuất **Estimated End-Effector Wrench ($\hat{F}_{\text{ext}}$)** sạch nhiễu làm điều kiện đầu vào cho Action Expert.
3. **Đồng dự đoán Quỹ đạo & Trở kháng biến thiên (Joint Action–Impedance Flow Matching):** Thay vì chỉ xuất vị trí khớp $q_{\text{des}}$ dễ gây kẹt (jamming), Action Expert sinh đồng thời chuỗi vị trí/pose mục tiêu và **vector độ cứng theo trục ($\mathbf{K}_p, \mathbf{K}_d$)** gửi thẳng xuống chế độ **MIT Impedance Mode** ở 100–200 Hz, giúp cánh tay tự "mềm" khi gặp lệch tâm lúc cắm và "cứng" khi cần siết/ấn.

### 3. Tại sao bộ phần cứng `reBot-DevArm B601-DM + D435i + D405` là THIẾT YẾU?
* Không thể thực hiện trên các cánh tay giá rẻ dùng servo hobby (SO-100/SO-101) vì chúng không có động cơ QDD backdrivable và không hỗ trợ lệnh MIT impedance $(q, \dot{q}, K_p, K_d, \tau_{\text{ff}})$ qua CAN 1 Mbps.
* Không thể thay D405 bằng webcam 2D hay D435 thông thường vì ở khoảng cách 7–15 cm trước khi cắm USB/peg-in-hole, D435 bị mất điểm ảnh depth (min range ~30 cm), chỉ D405 mới cho độ sâu chuẩn < 1 mm để định tâm trước khi chạm.
* Không cần mua F/T sensor 6 trục đắt đỏ — đây chính là luận điểm "democratizing contact-rich VLA" cực mạnh với reviewer.

### 4. Rủi ro kỹ thuật & Cách khắc phục
* **Rủi ro 1:** Nhiễu dòng điện/mô-men ở tốc độ thấp do ma sát tĩnh (stiction) của hộp giảm tốc hành tinh nhỏ trên DM4340P/DM4310 làm sai lệch $\hat{F}_{\text{ext}}$.
  * *Khắc phục:* Hiệu chỉnh (system identification) ma sát Coulomb + Viscous cho từng khớp ở bước chuẩn bị bằng dữ liệu quay tự do không tải, kết hợp bộ lọc Kalman/low-pass và cho phép mạng học phần dư (residual torque adapter) từ lịch sử 10–20 bước gần nhất.
* **Rủi ro 2:** Quá tải VRAM 16 GB khi xử lý thêm D405 point cloud + D435i + SmolVLM2.
  * *Khắc phục:* Đóng băng SmolVLM2 (4-bit/bf16 inference), dùng bộ mã hóa Point Cloud siêu nhẹ (DP3-style MLP/PointNet ~2M–5M tham số trên 512–1024 điểm lọc ROI) và train Flow Matching Action Expert (~90M–120M tham số) bằng `bf16` + gradient checkpointing (tổng VRAM train ước tính ~9–12 GB).

---

## Ý tưởng #2: Coarse-to-Fine 3D Spatial VLA với Few-Shot Geometry Augmentation

### 1. Tên đề tài dự kiến & Câu hỏi nghiên cứu
* **Tên tiếng Anh dự kiến:** *Wrist-Centric Canonical 3D VLA: Achieving Viewpoint-Invariant Sub-Millimeter Manipulation with Minimal Real Demonstrations* (Tên ngắn: **Wrist3D-VLA**).
* **Venue mục tiêu lý tưởng:** **IEEE RA-L / IROS / ICRA**.
* **Câu hỏi nghiên cứu (Research Question):**
  > *Làm thế nào để xóa bỏ sự sụp đổ hiệu năng của VLA khi thay đổi góc đặt camera ngoài hoặc vị trí bàn (viewpoint/layout shift), chỉ với 15–20 quỹ đạo mẫu thật trên một GPU 16 GB?*

### 2. Đóng góp cốt lõi (Novelty — Chuẩn phong cách Reviewer)
1. **Biểu diễn 3D Quy chuẩn lấy Cổ tay làm tâm (Dual-Scale Canonical 3D Fusion):** Hợp nhất Point Cloud toàn cảnh từ D435i và Point Cloud siêu mịn từ D405 qua ma trận Hand-Eye Calibration về chung hệ quy chiếu chuẩn hóa tại End-Effector/Vật thể đích, giúp chính sách hành động bất biến với vị trí đặt camera D435i.
2. **Tiêm đặc trưng 3D vào Lightweight Flow-VLA qua Adapter Tương đối (Relative 3D Cross-Attention Injection):** Kế thừa triết lý modular của *PointVLA* nhưng rút gọn và thiết kế lại cho VLM nhỏ (~450M) kết hợp cơ chế mã hóa vị trí tương đối giữa các điểm 3D và trạng thái kẹp (gripper-relative 3D tokens), giữ nguyên năng lực hiểu ngôn ngữ của VLM mà không cần pre-train lại 3D-VLM từ đầu.
3. **Tăng cường dữ liệu bảo toàn hình học bằng Real-to-Sim / 3D Synthesis (Isaac Lab + D435i/D405 Scan):** Sử dụng chính cặp camera D435i+D405 để dựng nhanh vật thể/cảnh bàn làm việc (Mesh / 3DGS) đưa vào Isaac Lab của reBot-DevArm, sinh các góc nhìn camera ảo mới (novel viewpoint synthesis) và nhiễu vị trí vật thể để co-train giúp giảm 3–4× công sức teleoperation thật.

### 3. Tại sao bộ phần cứng `reBot-DevArm B601-DM + D435i + D405` là THIẾT YẾU?
* Yêu cầu bắt buộc một cặp camera RGB-D bất đối xứng tầm nhìn (1 global D435i + 1 sub-mm close-up D405 trên cổ tay) gắn với chuỗi động học chính xác (±0.2 mm) để thực hiện phép chiếu Hand-Eye và hợp nhất point cloud chính xác ở mức milimet.
* reBot-DevArm có sẵn **Isaac Lab** và **URDF/CAD mở hoàn toàn**, giúp dựng Digital Twin chính xác hình học mà không bị lệch kích thước khớp.

### 4. Rủi ro kỹ thuật & Cách khắc phục
* **Rủi ro 1:** Rủi ro trùng lặp ý tưởng với *PointVLA*, *BridgeVLA*, *Any3D-VLA* (2025–2026).
  * *Khắc phục:* Phải nhấn mạnh sự khác biệt ở **bài toán cận cảnh dưới milimet (sub-mm close-up)** — nơi point cloud đơn góc nhìn truyền thống thất bại — và tính **bất biến góc đặt camera ngoài** nhờ quy chuẩn về hệ tọa độ cổ tay D405.
* **Rủi ro 2:** Vật thể kim loại/bóng/trong suốt làm depth D405 bị lỗ (holes) hoặc nhiễu.
  * *Khắc phục:* Thiết kế nhánh fusion có thể dùng **RGB-D hybrid** (ảnh RGB nét từ D405 bù vào chỗ thiếu depth) và depth completion nhẹ / temporal filtering.

---

## Ý tưởng #3: Safe & Self-Recovering Constraint-Aware VLA cho Cộng tác Người–Robot (HRI)

### 1. Tên đề tài dự kiến & Câu hỏi nghiên cứu
* **Tên tiếng Anh dự kiến:** *Physically-Grounded Failure Detection, Self-Recovery, and Explicit Reference Governance for Safe Collaborative VLA* (Tên ngắn: **SafeRecover-VLA**).
* **Venue mục tiêu lý tưởng:** **RCIM (Q1)**, **IEEE T-ASE / RA-L**, hoặc **IROS (Track HRI / Safety)** — kết nối trực tiếp 3 bài báo gốc bạn đang có!
* **Câu hỏi nghiên cứu (Research Question):**
  > *Làm thế nào để biến một mô hình VLA phổ thông thành một cộng tác viên an toàn trong không gian chung với người: vừa tự phát hiện lỗi tiếp xúc (trượt, kẹt, vật bị người di chuyển) để tự sửa sai, vừa có bảo chứng toán học tránh va chạm và quá tải mô-men?*

### 2. Đóng góp cốt lõi (Novelty — Chuẩn phong cách Reviewer)
1. **Bộ phát hiện lỗi đa phương thức dựa trên Vật lý (Visuo-Tactile-Semantic Anomaly Monitor):** Kết hợp 3 tín hiệu trực tiếp — (a) độ lệch tiến trình ngữ nghĩa từ VLM, (b) khoảng cách/trạng thái vật trong ngàm kẹp từ **D405**, và (c) đột biến **mô-men khớp/ngàm kẹp QDD** — để phân loại tức thì 4 trạng thái lỗi (*Missed Grasp, Object Slip, Jamming/Collision, Human Interference*) thay vì chỉ dò latent 2D như *SAFE* hay *VLA-Tug*.
2. **Cơ chế Phục hồi Phân cấp (Failure-Conditioned Recovery Policy + Online Residual Correction):** Khi phát hiện lỗi, hệ thống không bị đứng hình (OOD deadlock) mà kích hoạt nhánh **Recovery Action Expert** (được huấn luyện từ dữ liệu các tình huống lỗi chủ động sinh trong Isaac Lab + ít mẫu thật) để nhả, căn chỉnh lại qua D405 và thử lại.
3. **Lớp Khiên An toàn Ràng buộc Thời gian thực (VLA + Explicit Reference Governor / CBF):** Kế thừa trực tiếp tư tưởng *Merckaert et al. (RCIM 2024)*, đặt một bộ **ERG / CBF Safety Filter** chạy ở 200 Hz giữa đầu ra VLA và động cơ Damiao: tự động giới hạn vận tốc/mô-men, né tay người (theo dõi qua D435i) và ép quỹ đạo giữ tính an toàn/dễ đoán mà không cần huấn luyện lại VLA.

### 3. Tại sao bộ phần cứng `reBot-DevArm B601-DM + D435i + D405` là THIẾT YẾU?
* Cần **D435i** để theo dõi vị trí tay/thân người cộng tác trong không gian 3D cho bộ lọc an toàn ERG/CBF.
* Cần **D405** gắn cổ tay để nhìn rõ vật có còn nằm trong ngàm kẹp hay đang trượt.
* Cần **động cơ QDD có phản hồi torque & MIT mode** của B601-DM để vừa phát hiện va chạm/kẹt tức thời, vừa thực thi an toàn (compliant backdrivability) khi chạm tay người.

### 4. Rủi ro kỹ thuật & Cách khắc phục
* **Rủi ro 1:** Reviewer mảng Machine Learning (CoRL) có thể chê đây là "hệ thống ghép nhiều module (VLA + Anomaly Detector + ERG)" hơn là một mô hình thống nhất đột phá.
  * *Khắc phục:* Định vị chuẩn bài cho **RA-L / ICRA / RCIM** (nơi tính an toàn, bảo chứng toán học và hệ thống thực nghiệm HRI được đánh giá rất cao), đồng thời chứng minh cơ chế **Counterfactual Recovery Distillation** (từ các lần sửa lỗi thành công có thể fine-tune ngược lại vào policy).
* **Rủi ro 2:** Tần số cập nhật skeleton/point cloud tay người từ D435i bị trễ làm ERG phản ứng chậm.
  * *Khắc phục:* Dùng mô hình hộp bao dự đoán (capsule bounding + velocity margin) trên CPU Xeon 2×6138 đa luồng ở ~30 Hz cho D435i, kết hợp tầng cắt lực khẩn cấp dựa trên torque QDD ở 200 Hz.

---

## Phần Phản biện Đóng vai Reviewer Khó tính (ICRA / CoRL / RA-L)

### Đánh giá Ý tưởng #1 (GeoComp-VLA)
* **Strengths:** Đánh trúng "điểm nóng" số 1 của robot learning năm 2025–2026 là **contact-rich manipulation không cần F/T sensor đắt tiền**. Chỉ ra đúng lỗ hổng học thuật thực sự của cả 2 nhánh (*3D-VLA mù lực* và *ForceVLA/CompVLA mù 3D cận cảnh*). Tính tái lập (reproducibility) cực cao vì toàn bộ phần cứng và GPU đều phổ thông.
* **Weaknesses / Câu hỏi hóc búa của Reviewer:**
  1. *"Ước lượng ngoại lực từ dòng động cơ Damiao có hộp số hành tinh nhỏ chắc chắn bị méo bởi ma sát và quán tính. Làm sao chứng minh tín hiệu này đủ sạch cho các tác vụ nhẹ như cắm giắc?"* → **Phải có biểu đồ đối chiếu (calibration curve)** giữa lực ước lượng không cảm biến và cân điện tử/lực chuẩn, cùng Ablation chứng minh *Sensorless Torque + D405* thắng xa *2D-RGB-only* và *D405-only (no torque)*.
  2. *"Tại sao không so sánh với hệ thống có F/T sensor thật hoặc giả lập F/T trong Isaac Lab?"* → Có thể thêm thí nghiệm đối chứng trong **Isaac Lab** (nơi bạn có ground-truth 6-axis F/T miễn phí!) để đo xem Sensorless Observer đạt bao nhiêu % hiệu năng so với Oracle F/T sensor! Đây là chiêu "giết chết nghi ngờ của reviewer" cực kỳ thông minh.

### Đánh giá Ý tưởng #2 (Wrist3D-VLA)
* **Strengths:** Trực quan, dễ làm thí nghiệm đẹp (đổi góc camera D435i liên tục mà robot vẫn làm đúng, ít demo nhờ Isaac Lab/3DGS).
* **Weaknesses / Câu hỏi hóc búa của Reviewer:**
  * *"Ý tưởng tiêm 3D point cloud vào VLA và chuyển về hệ tọa độ cổ tay đã được khai thác khá dày đặc trong PointVLA (2025), SpatialVLA (2025), BridgeVLA (2025), DP3 (2024). Điểm mới về mặt thuật toán so với DP3 + Wrist Camera là gì?"* → Mức độ cạnh tranh rất khốc liệt, khó tạo cú "wow" lớn nếu chỉ làm pure kinematic 3D.

### Đánh giá Ý tưởng #3 (SafeRecover-VLA)
* **Strengths:** Rất thực tế, kết nối đẹp mắt với 3 bài báo gốc của tác giả (ERG + NVP-HRI + Legibility), cực hợp nộp tạp chí **RCIM (Q1)** hoặc **IEEE RA-L**.
* **Weaknesses / Câu hỏi hóc búa của Reviewer:**
  * *"Cấu trúc hơi mang tính system integration (lắp ghép Safety Filter + Anomaly Detector + VLA). Phần học máy (learning) của tự phục hồi có đủ sâu và tổng quát cho các tình huống lỗi chưa từng thấy không?"* → Đòi hỏi phải thu thập hoặc sinh rất nhiều kịch bản lỗi đa dạng (user study hoặc perturbation protocol chuẩn mực), khối lượng engineering về an toàn + người dùng khá lớn.

---

## Bảng Chấm điểm Tổng hợp & Lựa chọn Chiến lược

| Tiêu chí (Thang 10) | Ý tưởng #1: **GeoComp-VLA** *(Sub-mm 3D + Sensorless Force/Impedance)* | Ý tưởng #2: **Wrist3D-VLA** *(Canonical 3D + Real2Sim)* | Ý tưởng #3: **SafeRecover-VLA** *(Failure Recovery + ERG Safety)* |
| :--- | :---: | :---: | :---: |
| **Tính mới (Novelty)** | **9.2 / 10** | 7.2 / 10 | 8.3 / 10 |
| **Tính khả thi trên RTX 4080 (16 GB)** | **9.0 / 10** | **9.2 / 10** | 8.5 / 10 |
| **Tận dụng tối đa `B601-DM + D435i + D405`** | **9.8 / 10** *(dùng sạch 100% điểm mạnh)* | 8.5 / 10 *(bỏ phí QDD torque/MIT)* | 9.0 / 10 |
| **Khối lượng Engineering (3–6 tháng)** | Vừa–Khá (8.0 / 10) | Vừa (8.5 / 10) | Khá nặng do ERG + test lỗi (7.2 / 10) |
| **Xác suất Accept ở ICRA / RA-L / CoRL** | **Rất cao (8.8 / 10)** | Trung bình–Khá (7.0 / 10) | Khá–Cao ở RA-L/RCIM (8.0 / 10) |
| **XẾP HẠNG CHUNG** | **#1 — CHỌN LÀM ĐỀ TÀI CHÍNH** | #3 | #2 *(dùng làm bài báo nối tiếp hoặc module mở rộng)* |

> [!TIP]
> **Chiến lược "Một công đôi việc" (2 bài báo từ 1 nền tảng):**
> * **Bài báo 1 (Mũi nhọn — thiết kế chi tiết ở File 04):** Làm trọn vẹn **Ý tưởng #1 (`GeoComp-VLA`)** nộp **ICRA / CoRL / IEEE RA-L**. Tận dụng Isaac Lab làm nơi kiểm chứng "Sensorless vs. Oracle F/T" để chặn đứng mọi phản biện về độ chính xác ước lượng lực.
> * **Bài báo 2 (Mở rộng sau 3 tháng tiếp theo):** Gắn thêm lớp **ERG Safety Shield + Failure Recovery** (Ý tưởng #3, kế thừa 3 bài báo gốc của bạn) lên chính nền tảng `GeoComp-VLA` để nộp **RCIM (Q1)** hoặc **IROS** cho kịch bản cộng tác người–robot.

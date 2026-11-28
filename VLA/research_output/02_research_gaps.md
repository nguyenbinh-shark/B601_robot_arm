# 02. Phân tích Khoảng trống Nghiên cứu (Research Gaps 2025–2026)

> **Cơ sở phân tích:** Đối chiếu trực tiếp giữa bộ tài liệu cục bộ (bài giảng VLA [19. Vision-Language-Action (VLA) Models.pdf](file:///p:/prj_2026.1/VLA/Shared/19.%20Vision-Language-Action%20%28VLA%29%20Models.pdf), 3 bài báo RCIM/ESWA/THRI, slide 3D Vision/3DGS) với SOTA VLA 2025–2026 dưới điều kiện phần cứng **reBot-DevArm B601-DM + D435i + D405 + RTX 4080 (16 GB VRAM)**.

---

## 1. Năm Khoảng trống Nghiên cứu Lớn (Research Gaps) Hiện nay

### Gap 1: Đứt gãy "Pre-Contact vs. Post-Contact" trong Thao tác Tiếp xúc Lực (Contact-Rich Manipulation)
* **Bằng chứng SOTA:**
  * Nhóm **3D-Aware VLA** (*DP3* `arXiv:2403.03954`, *SpatialVLA* `arXiv:2501.15830`, *PointVLA* `arXiv:2503.07511`) cải thiện tốt việc tiếp cận vật thể trong không gian 3D, nhưng **hoàn toàn mù lực (kinematic-only)**. Khi cắm giắc, lắp chốt hoặc vặn nắp có khe hở nhỏ (< 1 mm), sai số ±1–2 mm của điểm ảnh/kinematics tạo ra lực kẹt (jamming force) rất lớn làm thất bại hoặc hư hại phần cứng.
  * Ngược lại, nhóm **Force/Compliance VLA** (*ForceVLA* `arXiv:2505.22159`, *TA-VLA* `arXiv:2509.07962`, *CompVLA* `arXiv:2609.23614`) xử lý tốt pha **post-contact** bằng lực/trở kháng, nhưng lại dùng ảnh **2D RGB** ở pha **pre-contact**. Khi chưa chạm vật, tín hiệu lực bằng 0; nếu 2D RGB bị lệch góc nhìn hoặc mất chiều sâu, đầu kẹp sẽ trượt khỏi miệng lỗ hoặc hụt vật trước khi kịp dùng lực để căn chỉnh.
* **Cơ hội cho bạn:** Chưa có công trình nhẹ nào nối liền **Pre-contact Sub-mm 3D (D405)** với **Post-contact Variable Impedance / Torque (Damiao QDD)** trong một kiến trúc VLA thống nhất.

### Gap 2: Thiếu Biểu diễn 3D Đa tỷ lệ (Global-to-Sub-mm Multi-Scale 3D) ở các Lightweight VLA
* **Bằng chứng SOTA:**
  * Các VLA chạy mượt trên GPU phổ thông như **SmolVLA** (`arXiv:2506.01844`, 450M) hiện chỉ nhận đầu vào **2D RGB** + trạng thái khớp, nên rất nhạy cảm với việc đổi vị trí camera (viewpoint shift) và kém ở tác vụ cần chính xác cỡ milimet.
  * Các mô hình 3D như **DP3** thường chỉ dùng **1 camera 3D đặt ngoài (third-person)** ở khoảng cách ~0.8–1.2 m (tương tự D435i), dẫn đến 2 vấn đề: (1) mật độ điểm trên vật nhỏ quá thưa (chỉ vài chục điểm), (2) bị thân tay robot hoặc bàn tay che khuất (**self-occlusion**) ngay ở khoảnh khắc chuẩn bị chạm.
* **Cơ hội cho bạn:** Kết hợp **D435i (global workspace 3D)** cho pha tiếp cận thô + **D405 (cận cảnh 7–50 cm, độ chính xác < 1 mm gắn cổ tay)** để tạo biểu diễn 3D đa tỷ lệ (coarse-to-fine) đưa vào VLA nhỏ (~500M).

### Gap 3: Phụ thuộc Cảm biến Lực F/T Đắt tiền & Backbone Khổng lồ (> 3B–7B)
* **Bằng chứng SOTA:**
  * *ForceVLA*, *ForceVLA2* (`arXiv:2603.15169`), *CompliantVLA-adaptor* (`arXiv:2601.15541`), *CompVLA* đều dựa trên cảm biến F/T 6 trục gắn cổ tay (giá \$3,000–\$5,000) và thường đặt trên backbone cỡ lớn ($\pi_0$ ~3B, OpenVLA-7B), vượt quá ngưỡng **16 GB VRAM** của đa số phòng lab nhỏ và không triển khai được lên robot mã nguồn mở giá rẻ (~$1,599 như B601-DM).
  * Các phương pháp dùng torque khớp (*TA-VLA*) lại chỉ mới khảo sát cơ chế decoder trên hệ thống nặng, chưa khai thác đúng đặc thù của **động cơ QDD không hộp giảm tốc tỷ số cao** (như Damiao DM4340P/DM4310) vốn có độ nhạy dòng/mô-men đủ tốt để ước lượng ngoại lực không cần cảm biến F/T (**sensorless external wrench estimation** qua mô hình động lực học Pinocchio) và thực thi trực tiếp **MIT Impedance Mode** ($\tau_{\text{ff}}, K_p, K_d$) ở tầng phần cứng.

### Gap 4: Phát hiện Lỗi, Tự phục hồi & Ràng buộc An toàn Dựa trên Vật lý (Physics-Grounded Recovery & Safety)
* **Bằng chứng từ Slide & 3 Paper gốc:**
  * Slide 23–27 của [Lecture 19](file:///p:/prj_2026.1/VLA/Shared/19.%20Vision-Language-Action%20%28VLA%29%20Models.pdf) chỉ rõ: training loss thấp không đồng nghĩa tỷ lệ thành công ngoài đời thực cao; VLM thiếu hiểu biết vật lý và cần khả năng tự cải thiện/sửa lỗi.
  * Các paper mới như *SAFE* (NeurIPS 2025), *VLA-Tug* (Nov 2026), *FailSafe* (2025/2026) cố gắng phát hiện lỗi bằng cách dò trạng thái ẩn (latent probing) của VLM 2D — tức phát hiện *gián tiếp* khi lỗi có thể đã xảy ra.
  * Trong khi đó, bài báo [Merckaert et al. (RCIM 2024)](file:///p:/prj_2026.1/VLA/1-s2.0-S0736584523001862-main.pdf) chứng minh vai trò của bộ điều chỉnh tham chiếu an toàn (**ERG**) dưới ràng buộc động học/vật cản động, còn [Lai et al. (ESWA 2025)](file:///p:/prj_2026.1/VLA/1-s2.0-S0957417424032275-main.pdf) và [Gaebert et al. (ACM THRI 2025)](file:///p:/prj_2026.1/VLA/3714475.pdf) nhấn mạnh tính an toàn, giảm ảo giác LLM và tính dễ đoán (legibility) khi cộng tác với người. Chưa có sự kết hợp tự nhiên giữa **VLA + tín hiệu vật lý trực tiếp (D405 in-hand depth + QDD torque anomaly)** để tự sửa sai và đảm bảo an toàn cộng tác.

### Gap 5: Thiếu Quy trình Số hóa Cảnh Thực (3DGS / Isaac Lab) Cho Thao tác Chính xác Cao Với Ít Dữ liệu
* **Bằng chứng:** Đa số VLA cần 50–200+ demo thực tế cho mỗi task. Với nền tảng **Isaac Lab** hỗ trợ sẵn cho B601-DM và bộ kiến thức **Camera Calibration, SfM, MVS, 3DGS** có sẵn trong thư mục `Shared/` (`Lectures 4, 8, 9, 13`), hoàn toàn có thể quét vật thể/khe cắm bằng chính D405/D435i để tạo môi trường mô phỏng chính xác hình học hoặc tăng cường dữ liệu góc nhìn (novel-view / geometry-preserving augmentation) nhằm giảm số demo thực tế xuống chỉ còn **15–25 demos/task**.

---

## 2. Ma trận Đối chiếu: Gap ↔ Vũ khí Phần cứng & Kiến thức của Bạn

| Research Gap (2025–2026) | Vũ khí của bạn để giải quyết | Tại sao các Lab khác (dùng SO-100 / webcam 2D) KHÔNG làm được? |
| :--- | :--- | :--- |
| **Gap 1 (Pre-contact vs Post-contact)** | **D405 (cận cảnh <1mm)** + **Damiao QDD (torque + MIT mode)** | Tay hobby (SO-100/ALOHA cũ) dùng servo RC/Feetech không có MIT impedance chuẩn và hay rơ bánh răng; webcam 2D không có depth < 1mm. |
| **Gap 2 (Multi-scale 3D cho Lightweight VLA)** | **D435i (0.3–3m)** + **D405 (7–50cm)** + **Hand-Eye Calibration** (`Shared/4,5,17`) | Đa số setup chỉ có 2 camera RGB hoặc 1 camera depth đặt xa nên bị mất chi tiết khe hở nhỏ và self-occlusion. |
| **Gap 3 (Chạy mượt trên 16 GB VRAM, không cần F/T \$5k)** | **RTX 4080 16GB** + **SmolVLA 450M / Compact Flow Expert** + **Pinocchio gravity/friction model** | Ép thiết kế kiến trúc gọn, modular, chứng minh "affordable & sensorless" nhưng hiệu năng tiệm cận hệ thống dùng F/T sensor. |
| **Gap 4 (Failure Recovery & Safe HRI)** | **3 bài báo gốc (ERG, NVP-HRI, Legibility)** + **D405 in-hand + Gripper/Joint Torque** | Kết nối lý thuyết điều khiển có bảo chứng (ERG/CBF) với VLA để xử lý an toàn & phục hồi vòng kín. |

---

## 3. Các Hướng Nghiên cứu BẮT BUỘC LOẠI BỎ THẲNG

Để tránh lãng phí 3–6 tháng làm việc và bị reviewer từ chối ngay vòng đầu (*desk reject* hoặc *weak reject*), loại bỏ tuyệt đối 5 hướng sau:

1. **Pre-training một Generalist VLA từ đầu hoặc thu thập dataset đa tác vụ quy mô lớn:** Bất khả thi với **1× RTX 4080 (16 GB)**; không thể cạnh tranh với Physical Intelligence ($\pi_0 / \pi_{0.5}$), Google DeepMind hay NVIDIA (GR00T).
2. **Full fine-tuning hoặc chạy thí nghiệm nặng trên OpenVLA-7B / $\pi_0$ / GR00T N1:** Sẽ liên tục gặp lỗi Out-of-Memory (OOM) ở 16 GB VRAM, chậm tiến độ thử nghiệm ablation và không đủ tốc độ vòng kín cho thao tác tiếp xúc lực.
3. **Chỉ gắn LeRobot + SmolVLA/ACT lên reBot-DevArm để làm các bài toán gắp-đặt đơn giản (pick-and-place khối màu, gấp khăn cơ bản):** Thiếu hoàn toàn **đóng góp thuật toán (algorithmic novelty)**. Reviewer sẽ nhận xét: *"Pure engineering/system integration of existing open-source tools (reBot + LeRobot + SmolVLA) without scientific novelty."*
4. **Dùng NVP-HRI (LLM + SAM) ghép thêm tay robot để làm lại chatbot điều khiển gắp đồ:** Đã bão hòa từ 2023–2024; ở năm 2026 không còn tính mới cho các hội nghị top như ICRA/CoRL/RA-L.
5. **Làm thuần túy Sim-to-Real bằng RL không có đóng góp liên kết hình học/lực/ngôn ngữ:** Dễ bị so sánh bất lợi với hàng trăm bài RL truyền thống và gặp bài toán sim-to-real gap nặng nề ở ma sát tiếp xúc.

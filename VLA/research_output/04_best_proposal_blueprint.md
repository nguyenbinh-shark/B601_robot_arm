# 04. Bản Thiết kế Chi tiết Đề tài Số 1: `GeoComp-VLA`

> **Tên đề tài dự kiến:** *GeoComp-VLA: Bridging Pre-Contact Sub-Millimeter 3D Geometry and Post-Contact Sensorless Variable Compliance for Contact-Rich Manipulation*  
> **Cấu hình mục tiêu:** `reBot Arm B601-DM` (6+1 DOF, Damiao QDD) + `Intel RealSense D435i` + `Intel RealSense D405` + `1× NVIDIA RTX 4080 (16 GB VRAM)`  
> **Mục tiêu nộp bài:** **ICRA / IEEE RA-L (Q1) / CoRL** trong lộ trình **16 tuần (~4 tháng)**.

---

## 1. Kiến trúc Hệ thống Hoàn chỉnh

### 1.1. Sơ đồ Luồng Dữ liệu & Tần số Thực thi

```mermaid
flowchart TD
    subgraph SENSORS["1. Cam bien & Dong co (Thuc te / Isaac Lab)"]
        D435["D435i Global RGB-D (30 Hz)"]
        D405["D405 Wrist Sub-mm RGB-D (30 Hz)"]
        QDD["Damiao QDD Motors: q, dq, tau_meas (200 Hz)"]
        TXT["Language Instruction (e.g. 'Insert USB plug')"]
    end

    subgraph OBSERVER["2. Xu ly Hinh hoc & Ngoai luc (CPU Xeon 200 Hz)"]
        CALIB["Hand-Eye & ROI Filter (Base Frame / TCP Frame)"]
        PINO["Pinocchio RNEA + Friction Model"]
        WRENCH["Sensorless 6D Wrench Estimator w_ext (16-step history)"]
    end

    subgraph ENCODERS["3. Ma hoa Da phuong thuc (RTX 4080 GPU)"]
        VLM["Frozen/LoRA SmolVLM2 Backbone (~400M, Async ~10-15 Hz)"]
        PC3D["Dual-Scale PointNet Encoder (~5M, 512+512 pts)"]
        FENC["Wrench & Proprio History Encoder (~2M, 1D-CNN/MLP)"]
        FUSE["Cross-Modal Conditioning Fusion"]
    end

    subgraph POLICY["4. Action-Impedance Expert & Dieukhien"]
        FLOW["Flow-Matching Action-Impedance Head (~100M, Chunk H=16 @ 25 Hz)"]
        INTERP["Cubic/Linear Interpolator + Safety Clamp (200 Hz)"]
        MIT["MIT Impedance Controller: tau = Kp*(q_d-q) + Kd*(dq_d-dq) + tau_g"]
    end

    D435 --> CALIB
    D405 --> CALIB
    D435 --> VLM
    D405 --> VLM
    TXT --> VLM
    CALIB --> PC3D

    QDD --> PINO
    PINO --> WRENCH
    WRENCH --> FENC
    QDD --> FENC

    VLM --> FUSE
    PC3D --> FUSE
    FENC --> FUSE
    FUSE --> FLOW
    FLOW -->|"Chunk: delta_pose / q_des + Kp_des"| INTERP
    INTERP --> MIT
    MIT -->|"CAN 1 Mbps (200 Hz)"| QDD
```

### 1.2. Đặc tả Từng Module, Kích thước Tensor & Tần số

| Module | Vai trò & Thiết kế chi tiết | Input Tensor | Output Tensor | Tham số | Tần số |
| :--- | :--- | :--- | :--- | :---: | :---: |
| **VLM Semantic Backbone** | Dùng phần VLM của **SmolVLA / SmolVLM2** (đóng băng hoặc LoRA $r=8$). Hiểu câu lệnh & ngữ nghĩa thô hai góc nhìn RGB. | $I_{\text{global}}, I_{\text{wrist}} \in \mathbb{R}^{3\times 384\times 384}$ + Text tokens | Semantic Context Tokens $Z_{\text{vlm}} \in \mathbb{R}^{L_v \times d}$ ($d=512$) | ~400M (đóng băng / LoRA ~4M) | Async 10–15 Hz *(cache khi static)* |
| **Dual-Scale 3D Encoder** | 2 nhánh PointNet/DP3-style chia sẻ trọng số một phần:<br>• Nhánh D435i (lọc bàn làm việc, Base Frame)<br>• Nhánh D405 (cận cảnh 7–35 cm, **TCP Frame** để bất biến góc cam ngoài) | $P_{\text{global}} \in \mathbb{R}^{512\times 6}$<br>$P_{\text{wrist}} \in \mathbb{R}^{512\times 6}$ | $Z_{3D} \in \mathbb{R}^{32 \times d}$ (16 global + 16 wrist tokens) | ~5M (train) | 25–30 Hz |
| **Sensorless Wrench Observer** *(Không học sâu nặng)* | CPU chạy **Pinocchio** tính $\hat{\tau}_{\text{dyn}}(q,\dot{q},\ddot{q})$ + hiệu chỉnh ma sát $\hat{\tau}_{\text{fric}}(\dot{q})$ cho 6 khớp Damiao; suy ra $\hat{\mathbf{w}}_{\text{ext}} = (J^T)^{\dagger}\tau_{\text{ext}}$. Kèm MLP nhỏ hiệu chỉnh phần dư phi tuyến. | $q, \dot{q}, \tau_{\text{meas}} \in \mathbb{R}^6$ (lịch sử 16 bước @ 100 Hz) | $\hat{\mathbf{w}}_{\text{ext}} \in \mathbb{R}^{16\times 6}$ → $Z_{\text{force}} \in \mathbb{R}^{8 \times d}$ | ~2M (train) | Observer: **200 Hz**; Encoder: 25–30 Hz |
| **Action–Impedance Flow-Matching Expert** | DiT / Conditional Flow-Matching Transformer nhận $[Z_{\text{vlm}}, Z_{3D}, Z_{\text{force}}, s_{\text{proprio}}]$ qua Cross-Attention, sinh chunk $H=16$ bước. | Noise $\mathbf{a}_0 \sim \mathcal{N}(0, I)$, timestep $t \in [0,1]$, Condition $C$ | Action Chunk $\mathbf{A} \in \mathbb{R}^{16 \times 14}$:<br>• $\Delta \mathbf{p} \in \mathbb{R}^3, \mathbf{r}_{6D} \in \mathbb{R}^6$ (pose/hoặc $q_{\text{des}} \in \mathbb{R}^6$)<br>• Gripper $g \in \mathbb{R}^1$<br>• **Log-Stiffness** $\log \mathbf{K}_p \in \mathbb{R}^6$ (tổng 13–14 chiều) | ~100M (train) | **25 Hz** (5–10 bước Euler/ODE) |
| **MIT Impedance Low-Level Loop** | Tầng thực thi cứng trên CAN 1 Mbps, chuyển đổi $\mathbf{K}_p = \exp(\log \mathbf{K}_p)$ được kẹp an toàn $[K_{\min}, K_{\max}]$ (ví dụ $K_p \in [5, 120]$ Nm/rad) và $\mathbf{K}_d = 2\zeta\sqrt{\mathbf{K}_p}$. | $(q_{\text{des}}, \mathbf{K}_p)$ nội suy từ chunk | $\tau_{\text{cmd}} \in \mathbb{R}^7$ gửi motor Damiao | 0 (Toán giải tích) | **200 Hz** |

---

## 2. Công thức Toán học Cốt lõi

### 2.1. Ước lượng Ngoại lực Không cảm biến (Sensorless Wrench Estimation)
Tại mỗi chu kỳ 5 ms (200 Hz), mô-men dư tại 6 khớp của reBot-DevArm B601-DM được tính qua Pinocchio (với vận tốc $\dot{q}$ lọc thông thấp Butterworth bậc 2 và gia tốc $\ddot{q}$ tính bằng sai phân hữu hạn đã làm mượt):

$$\tau_{\text{ext}} = \tau_{\text{meas}} - \Big( M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) + \tau_c \operatorname{sign}(\dot{q}) + \tau_v \dot{q} \Big)$$

Từ đó, vector lực–mô-men ngoại tác 6 chiều tại đầu kẹp (TCP) được ước lượng bằng giả nghịch đảo Jacobian suy giảm (Damped Least-Squares):

$$\hat{\mathbf{w}}_{\text{ext}} = \big(J(q) J(q)^T + \lambda^2 I_6\big)^{-1} J(q) \, \tau_{\text{ext}}$$

*(Trong đó $\lambda = 0.05$ tránh kỳ dị gần biên không gian làm việc).*

### 2.2. Hàm Mục tiêu Huấn luyện (Conditional Flow Matching + Auxiliary Force Loss)
Đặt vector hành động đích tại chunk gồm cả quỹ đạo và độ cứng mục tiêu $\mathbf{A}_1 = [\mathbf{a}_{\text{motion}}, \, \log \mathbf{K}_p^*]$ (trong đó $\mathbf{K}_p^*$ thu được tự động từ dữ liệu teleoperation hoặc từ bộ biến đổi độ cứng dựa trên $\hat{\mathbf{w}}_{\text{ext}}$ khi có tiếp xúc!). Với nội suy tuyến tính $\mathbf{A}_t = (1 - t)\mathbf{A}_0 + t\mathbf{A}_1$ và $\mathbf{A}_0 \sim \mathcal{N}(0, I)$:

$$\mathcal{L}_{\text{CFM}}(\theta) = \mathbb{E}_{t, \mathbf{A}_0, \mathbf{A}_1} \Big[ \big\| v_\theta(\mathbf{A}_t, t, C) - (\mathbf{A}_1 - \mathbf{A}_0) \big\|_2^2 \Big]$$

Kết hợp với hàm mất mát phụ dự đoán lực tiếp xúc tương lai ($\mathcal{L}_{\text{aux}}$, giúp mạng không phớt lờ nhánh torque):

$$\mathcal{L}_{\text{total}} = \mathcal{L}_{\text{CFM}} + \alpha \big\| \hat{\mathbf{w}}_{\text{pred}}(C) - \hat{\mathbf{w}}_{t+1:t+k} \big\|_1, \quad (\alpha = 0.1)$$

> [!TIP]
> **Làm sao có nhãn độ cứng $\mathbf{K}_p^*$ khi teleoperation không có thiết bị đo độ cứng tay người?**  
> Dùng quy tắc gán nhãn dựa trên vật lý (**Physics-Informed Stiffness Labeling**): trong pha *free-space* (khi $\|\hat{\mathbf{w}}_{\text{ext}}\| < \epsilon_f$) hoặc giai đoạn căn chỉnh chuẩn bị tiếp xúc (dựa vào khoảng cách tối thiểu từ point cloud D405 tới vật đích $d_{\text{D405}} < 2\text{ cm}$), gán độ cứng thấp–trung bình để an toàn/dễ trượt vào khe; khi xảy ra tiếp xúc mạnh hoặc thao tác siết/nhấn theo trục chính, điều chỉnh $\mathbf{K}_p^*$ tỷ lệ nghịch với biên độ ngoại lực ngang (giảm $K_p$ ở trục ngang $x, y$ để tránh kẹt, giữ $K_p$ cao ở trục đẩy $z$). Cách tự động sinh nhãn này cực kỳ chặt chẽ về mặt toán học và dễ giải thích với reviewer!

---

## 3. Chứng minh Khả thi trên NVIDIA RTX 4080 (16 GB VRAM)

| Thành phần bộ nhớ khi Train (`bf16` mixed precision) | Ước tính VRAM | Ghi chú tối ưu |
| :--- | :---: | :--- |
| **Trọng số mô hình** (~400M VLM đóng băng `bf16` + ~110M phần train `bf16`) | ~1.05 GB | VLM có thể lượng tử hóa 4-bit NF4 nếu muốn giảm xuống ~0.35 GB |
| **Optimizer States** (AdamW 8-bit / `bitsandbytes` cho ~110M tham số train) | ~0.45 GB | Nếu dùng AdamW FP32 chuẩn cho 110M params cũng chỉ ~0.88 GB |
| **Gradients** (`bf16` cho ~110M tham số train) | ~0.22 GB | Không lưu gradient cho backbone VLM đóng băng |
| **Activations** (Batch size = 16, Grad Accum = 4 → Effective BS = 64, Grad Checkpointing) | ~5.0–6.5 GB | Chỉ giữ point cloud 512+512 điểm; có thể cache sẵn VLM embeddings trên SSD |
| **PyTorch CUDA Context & Dataloader Overhead** | ~1.5 GB | Dùng RAM 64 GB + SSD 932 GB để prefetch |
| **TỔNG VRAM TRAIN DỰ KIẾN** | **~8.2 – 9.7 GB** | **An toàn tuyệt đối dưới mức trần 16 GB của RTX 4080!** |
| **Thời gian train dự kiến (20,000 steps / task hoặc multi-task)** | **~3–5 giờ / lần chạy** `[ước lượng]` | Rất thoải mái để chạy toàn bộ Baselines và Ablation Studies trong 2–3 tuần. |

---

## 4. Kế hoạch Thí nghiệm & Đánh giá Chuẩn Hội nghị Top-Tier

### 4.1. Thiết kế 5 Bài toán Thực nghiệm (Tasks) "Đánh trúng Tử huyệt" của Baseline
Mỗi task thu thập **30–50 demonstrations** qua LeRobot teleoperation (hoặc leader-follower / SpaceMouse):

1. **Task 1 — Sub-mm Peg-in-Hole Insertion (Khe hở 0.3 mm & 0.5 mm):** Cắm chốt trụ/chốt vuông khít. Chứng minh độ sâu cận cảnh D405 giúp định tâm chuẩn trước khi chạm, và Variable Impedance giúp tự trượt vào lỗ mà không bị kẹt cứng (jamming).
2. **Task 2 — Electronic Connector / USB-A & RJ45 Plugging:** Cắm giắc vào ổ cắm đặt ở góc nghiêng nhẹ hoặc thay đổi vị trí. Dây cắm có tính đàn hồi nhẹ, cần lực ấn dứt khoát theo trục cắm sau khi vào miệng lỗ.
3. **Task 3 — Threaded Cap Screwing (Vặn nắp chai / vặn bu-lông vào đai ốc):** Yêu cầu kiểm soát lực nén dọc trục đồng thời với chuyển động xoay — baseline thuần vị trí sẽ dễ làm trượt ren hoặc quá tải dòng điện motor Damiao.
4. **Task 4 — Surface Wiping / Compliant Tracing trên mặt nghiêng chưa biết độ cao:** Vừa giữ tiếp xúc êm để lau sạch vết mực, vừa không đè gãy giẻ/bút hoặc làm quá dòng khớp.
5. **Task 5 — Long-Horizon 2-Stage Assembly dưới điều kiện Đổi góc Camera Ngoài (Viewpoint OOD):** Gắp linh kiện từ khay bằng D435i → di chuyển sang trạm lắp ráp dùng D405 + compliance. Khi đánh giá, **dịch chuyển camera D435i sang góc mới lệch 20°–30°** để kiểm tra khả năng tổng quát hóa.

### 4.2. Thí nghiệm Đối chứng Độc nhất trong Isaac Lab (Chặn phản biện F/T)
* Chạy các Task 1 & 2 trong **Isaac Lab** (nơi B601-DM đã có mô hình vật lý tích hợp):
  * So sánh **GeoComp-VLA (Sensorless QDD Wrench)** vs. **Oracle GeoComp-VLA (Ground-Truth 6-axis F/T sensor từ simulator)** vs. **No-Force GeoComp-VLA**.
  * **Mục tiêu kết quả:** Chứng minh ước lượng lực không cảm biến trên QDD đạt **≥ 90% tỷ lệ thành công của F/T sensor thật** trong khi chi phí cảm biến lực bằng \$0.

### 4.3. Danh sách Baselines & Ablation Studies Bắt buộc
* **Baselines so sánh trực tiếp (đều chạy được trên RTX 4080 16 GB):**
  1. **ACT** (2D RGB đa góc nhìn — baseline kinh điển của LeRobot).
  2. **SmolVLA (450M)** (2D RGB đa góc nhìn + Flow Matching — đại diện Lightweight 2D VLA SOTA).
  3. **DP3** (3D Point Cloud + Diffusion Policy — đại diện 3D kinematic-only SOTA).
  4. **OpenVLA-OFT (4-bit QLoRA)** *(chọn lọc nếu chạy ổn trên 16 GB VRAM cho 1–2 task)* hoặc **CompVLA-style 2D+Torque** (chính mô hình của bạn nhưng bỏ D405 depth, dùng 2D RGB + Torque).
* **Ablation Studies (cắt bỏ từng thành phần để chứng minh mọi đóng góp đều cần thiết):**
  1. `- w/o D405 Close-up 3D` (chỉ dùng D435i 3D + 2D wrist RGB): kiểm chứng vai trò độ sâu < 1 mm của D405 ở pha pre-contact.
  2. `- w/o Sensorless Wrench` (không đưa $\hat{\mathbf{w}}_{\text{ext}}$ vào đầu vào): kiểm chứng vai trò phản hồi lực ở pha post-contact.
  3. `- w/o Variable Impedance` (chỉ dự đoán vị trí với $K_p$ cố định cứng hoặc cố định mềm): chứng minh cơ chế đồng dự đoán $K_p$ giúp giảm peak contact force và jamming.
  4. `- Sample Efficiency Sweep`: 10 demos vs. 25 demos vs. 50 demos.
  5. `- Calibration Curve`: Biểu đồ đo sai số lực ước lượng $\hat{\mathbf{w}}_{\text{ext}}$ so với cân điện tử tham chiếu (N).

### 4.4. Bộ Chỉ số Đánh giá (Evaluation Metrics)
* **Task Success Rate (%):** Trên 20 lần chạy thật mỗi kịch bản (In-Distribution & OOD Viewpoint/Object Position).
* **Peak Contact Force / Jamming Rate (N & %):** Lực va chạm cực đại và tỷ lệ bị kẹt phải dừng khẩn cấp.
* **Cycle Time (s):** Thời gian hoàn thành trung bình trên các lần thành công.
* **Control Loop & Inference Frequency (Hz):** Đo thực tế trên RTX 4080 + Xeon 6138.

---

## 5. Lộ trình Triển khai Kỹ thuật 16 Tuần (Tương thích Stack `reBot-DevArm`)

| Giai đoạn | Thời gian | Đầu việc kỹ thuật cụ thể | Tiêu chí hoàn thành (Milestone) |
| :--- | :---: | :--- | :--- |
| **GĐ 1: Hạ tầng & System ID** | Tuần 1–3 | • Cài đặt Ubuntu (hoặc Linux RT/WSL2 CAN nếu hỗ trợ, khuyến nghị Ubuntu native cho CAN 1 Mbps ổn định), ROS2 / Python SDK cho `B601-DM`, `lerobot`, `pinocchio`, `librealsense2`.<br>• Thiết kế & in 3D giá gắn **D405 lên cổ tay** B601-DM.<br>• Thực hiện **Hand-Eye Calibration** (`D405` eye-in-hand + `D435i` eye-to-hand).<br>• Nhận dạng ma sát khớp $(\tau_c, \tau_v)$ và kiểm chứng Pinocchio $\hat{\mathbf{w}}_{\text{ext}}$ với cân điện tử. | Sai số Hand-Eye < 1.5 mm; vòng điều khiển MIT 200 Hz chạy ổn định; sai số ước lượng lực tĩnh < 1–1.5 N. |
| **GĐ 2: Digital Twin & Baseline** | Tuần 4–6 | • Dựng kịch bản Task 1–2 trong **Isaac Lab** cho B601-DM.<br>• Thu thập tập dữ liệu nhỏ đầu tiên (20 demos thật/task) qua **LeRobot**.<br>• Chạy xong 2 baseline **ACT** và **SmolVLA** trên RTX 4080 để có mốc so sánh ban đầu. | Có bảng benchmark đầu tiên cho ACT & SmolVLA; chứng minh được lỗi kẹt/lệch khi không có D405 & Impedance. |
| **GĐ 3: Phát triển `GeoComp-VLA`** | Tuần 7–10 | • Code module **Dual-Scale PointNet** (D435i + D405 TCP frame) và **Wrench History Encoder** tích hợp vào codebase `lerobot / smolvla`.<br>• Cài đặt **Joint Action–Impedance Flow Matching Head** và bộ nội suy 200 Hz gửi MIT command.<br>• Train thử nghiệm trên RTX 4080 (kiểm soát VRAM < 12 GB), tinh chỉnh hyper-parameters. | Mô hình hội tụ mượt trên RTX 4080; chạy closed-loop thật trên B601-DM đạt ≥ 25 Hz policy / 200 Hz MIT loop. |
| **GĐ 4: Thí nghiệm & Ablation** | Tuần 11–13 | • Thu thập đủ dữ liệu và chạy đánh giá toàn diện **5 Tasks thật** (mỗi điều kiện 20 trials).<br>• Chạy thí nghiệm đối chứng **Sensorless vs. Oracle F/T trong Isaac Lab**.<br>• Chạy đầy đủ **DP3 baseline** và **5 Ablation Studies** + vẽ biểu đồ, quay video uncut cho supplementary material. | Có bảng số liệu thống kê hoàn chỉnh, biểu đồ lực tiếp xúc (force profile) sạch đẹp, video demo rõ nét. |
| **GĐ 5: Viết & Nộp Bài báo** | Tuần 14–16 | • Viết paper chuẩn LaTeX (8 trang IEEE ICRA/RA-L hoặc CoRL format).<br>• Biên tập video 3–5 phút, công khai repo GitHub (dễ tái lập trên `reBot-DevArm`).<br>• Rà soát lại theo checklist của Reviewer (tính trung thực số liệu, giới hạn phương pháp). | Hoàn thiện bản thảo sẵn sàng nộp **ICRA / IEEE RA-L / CoRL**. |

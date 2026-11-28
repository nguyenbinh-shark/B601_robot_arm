# 01. Tổng hợp Tài liệu Đầu vào, Phần cứng & SOTA VLA (2024–2026)

> **Mục tiêu tài liệu:** Hệ thống hóa toàn bộ dữ liệu phần cứng, tài liệu học thuật cục bộ trong `P:\prj_2026.1\VLA` và đối chiếu với các mô hình Vision-Language-Action (VLA) SOTA giai đoạn 2024–2026 dưới **ràng buộc thực tế GPU 16 GB VRAM (RTX 4080)**.

---

## 1. Hồ sơ Phần cứng & Tài nguyên Tính toán (Đã xác minh từ Workspace)

### 1.1. Thông số phần cứng Robot & Cảm biến
| Thành phần | Model / Phiên bản xác minh | Thông số kỹ thuật cốt lõi | Ý nghĩa cho nghiên cứu VLA |
| :--- | :--- | :--- | :--- |
| **Cánh tay robot** | **reBot Arm B601-DM** (từ [robot_B601.pdf](file:///p:/prj_2026.1/VLA/robot_B601.pdf), SKU 100065783) | • **6+1 DOF** (6 trục + 1 parallel gripper)<br>• Động cơ QDD Damiao: **3× DM4340P** (khớp 1–3) + **4× DM4310** (khớp 4–6 & gripper)<br>• Tải trọng định mức: **1.5 kg**, độ lặp lại: **±0.2 mm**, tầm với ~767 mm, nguồn 24V<br>• Giao tiếp CAN bus **1 Mbps**, hỗ trợ **MIT impedance mode** ($\tau = K_p(q_{\text{des}}-q) + K_d(\dot{q}_{\text{des}}-\dot{q}) + \tau_{\text{ff}}$) & đọc torque phản hồi<br>• Hệ sinh thái: ROS1/2, Pinocchio (bù trọng lực), Hugging Face **LeRobot**, NVIDIA **Isaac Sim / Isaac Lab** | • Khác biệt lớn so với tay servo hobby (như SO-100/SO-101): có **backdrivable QDD + đọc dòng/mô-men + điều khiển trở kháng MIT**.<br>• Độ lặp lại ±0.2 mm đủ cho thao tác chính xác cỡ sub-millimeter.<br>• Có sẵn Isaac Lab & LeRobot để thu thập dữ liệu, sim-to-real và triển khai nhanh. |
| **Camera toàn cảnh** | **Intel RealSense D435i** (gắn cố định / third-person) | • RGB-D chủ động (active IR stereo) + IMU tích hợp<br>• Tầm hoạt động hiệu quả ~0.3–3.0 m | Cung cấp bối cảnh 3D toàn bàn (global workspace point cloud), định vị thô vật thể và quan sát chướng ngại vật/người cộng tác. |
| **Camera cổ tay** | **Intel RealSense D405** (wrist-mounted) | • RGB-D cận cảnh chuyên dụng khoảng cách **7–50 cm**<br>• Độ chính xác chiều sâu đạt mức **dưới milimet** ở cự ly gần | Vũ khí cực hiếm trong các setup VLA giá rẻ (đa số chỉ dùng webcam 2D hoặc D435 bị mù ở < 30 cm). Giúp nhìn rõ khe hở, ren vít, cổng cắm USB/socket trước khi va chạm. |

### 1.2. Tài nguyên tính toán & Ràng buộc "Cứng" (từ [cấu hình PC.jpg](file:///p:/prj_2026.1/VLA/c%E1%BA%A5u%20h%C3%ACnh%20PC.jpg))
* **CPU:** 2× Intel Xeon Gold 6138 @ 2.00 GHz (Dual-socket server CPU)
* **RAM:** 64.0 GB DDR4 (2400 MT/s)
* **GPU:** **NVIDIA GeForce RTX 4080 (16 GB VRAM)**
* **Lưu trữ:** 932 GB SSD (~820 GB trống)

> [!IMPORTANT]
> **Ràng buộc kỹ thuật bắt buộc (16 GB VRAM Ceiling):**
> 1. **KHÔNG thể** full fine-tune các VLA 3B–7B ($\pi_0$, OpenVLA-7B, GR00T N1) bằng BF16 trên RTX 4080 16 GB (yêu cầu thực tế > 24–78 GB VRAM).
> 2. **CHỈ khả thi** với một trong hai chiến lược:
>    * **Nhóm Lightweight VLA / 3D Policy (≤ 500M–1B tham số):** Fine-tune trực tiếp thoải mái trên 16 GB VRAM (ví dụ: **SmolVLA 450M**, **DP3**, **ACT**, hoặc tự thiết kế **Action Expert nhỏ 50M–200M** ghép với VLM/Vision Encoder đóng băng).
>    * **Nhóm VLM 2B–7B đóng băng / QLoRA 4-bit + Async Inference:** Đóng băng backbone VLM (hoặc dùng 4-bit NF4 + LoRA rank thấp $r=8\dots 16$, gradient checkpointing, batch size nhỏ + gradient accumulation), chỉ train các adapter nhỏ (3D/Force adapter + Flow Matching Action Head).

---

## 2. Tóm tắt Hệ thống Tài liệu Cục bộ

### 2.1. Ba bài báo khoa học gốc trong Workspace

#### Paper 1: Real-time constraint-based planning and control of robotic manipulators for safe human–robot collaboration
* **Nguồn:** Kelly Merckaert, Bryan Convens, Marco M. Nicotra, Bram Vanderborght — *Robotics and Computer–Integrated Manufacturing (RCIM)*, Vol. 87, 2024, Art. 102711 ([DOI: 10.1016/j.rcim.2023.102711](https://doi.org/10.1016/j.rcim.2023.102711), file [1-s2.0-S0736584523001862-main.pdf](file:///p:/prj_2026.1/VLA/1-s2.0-S0736584523001862-main.pdf)).
* **Ý tưởng cốt lõi:** Kết hợp bộ lập kế hoạch toàn cục **RRT-Connect** (tránh bẫy cực tiểu địa phương trong môi trường tĩnh có nhiều vật cản) với bộ điều khiển phản xạ thời gian thực **Trajectory-based Explicit Reference Governor (ERG)** (đảm bảo chặt chẽ ràng buộc động học, giới hạn khớp, vận tốc, mô-men và né người đang di chuyển) thông qua một **Reference Selector** (< 1 ms).
* **Kiến trúc & Dữ liệu thực nghiệm:** Thử nghiệm trên cánh tay **Franka Emika Panda** với cảm biến chiều sâu (OctoMap + skeleton tracking) qua 6 kịch bản (tĩnh & động). RRT-Connect chạy ~30–130 ms, ERG chạy ~10–30 ms, Reference Selector < 1 ms.
* **Điểm mạnh:** Có **bảo chứng toán học về an toàn (provable safety)** dưới giới hạn cơ cấu chấp hành và né vật cản động thời gian thực.
* **Điểm yếu:** Chỉ xử lý bài toán chuyển động không va chạm tới pose mục tiêu (motion planning), **chưa hiểu ngữ nghĩa tác vụ**, chưa xử lý tiếp xúc lực (contact-rich) và không có dự đoán ý định con người.
* **Liên hệ với hướng VLA của bạn:** Có thể dùng ERG hoặc Control Barrier Function (CBF) làm **lớp khiên an toàn thời gian thực (Safety Shield / Constraint Layer)** bọc ngoài các hành động sinh ra từ VLA — một hướng rất được ưa chuộng ở ICRA/RA-L/RCIM khi đưa VLA vào không gian làm việc chung với người.

#### Paper 2: NVP-HRI: Zero shot natural voice and posture-based human–robot interaction via large language model
* **Nguồn:** Yuzhi Lai, Shenghai Yuan, Youssef Nassar, Mingyu Fan, Thomas Weber, Matthias Rätsch — *Expert Systems With Applications (ESWA)*, Vol. 268, 2025, Art. 126360 ([DOI: 10.1016/j.eswa.2024.126360](https://doi.org/10.1016/j.eswa.2024.126360), file [1-s2.0-S0957417424032275-main.pdf](file:///p:/prj_2026.1/VLA/1-s2.0-S0957417424032275-main.pdf), code: [github.com/laiyuzhi/NVP-HRI](https://github.com/laiyuzhi/NVP-HRI.git)).
* **Ý tưởng cốt lõi:** Hệ thống tương tác người–robot zero-shot kết hợp **giọng nói tự nhiên + tư thế chỉ trỏ (deictic posture)** dùng **SAM (Segment Anything Model)** trên dữ liệu RGB-D để phân đoạn vật thể chưa từng thấy (unknown objects) và **LLM** để biên dịch chuỗi hành động với bộ **Action/Trajectory Constraints** + **Cross-check mechanism** nhằm giảm ảo giác (hallucination).
* **Thực nghiệm:** Chạy trên Universal Robot (UR) ở môi trường phòng thí nghiệm, nhà bếp, phòng khách; đạt mức cải thiện hiệu quả thao tác lên tới **59.2%–65.2%** so với điều khiển cử chỉ truyền thống.
* **Điểm yếu:** Đây là **pipeline rời rạc (modular LLM + SAM + Motion Planner)**, không học chính sách phản hồi vòng kín ở tần số cao, không xử lý được thao tác khéo léo cần điều khiển liên tục (insertion, vặn, gắp vật biến dạng), và phụ thuộc điều kiện ánh sáng cho ước lượng tư thế (OpenPose).
* **Liên hệ với hướng VLA của bạn:** Cho thấy cách đặt bài toán **Open-vocabulary / Zero-shot object interaction** và **giảm hallucination bằng ràng buộc cú pháp/quỹ đạo**, nhưng nếu chuyển sang VLA end-to-end hoặc hệ thống phân cấp (VLM Planner + Force/3D VLA Executor) sẽ vượt trội hoàn toàn về kỹ năng thao tác vật lý.

#### Paper 3: Effects of Human-Like Characteristics in Sampling-Based Motion Planning on the Legibility of Robot Arm Motions
* **Nguồn:** Carl Gaebert, Oliver Rehren, Sebastian Jansen, Katharina Jahn, Peter Ohler, Günter Daniel Rey, Ulrike Thomas — *ACM Transactions on Human-Robot Interaction (THRI)*, Vol. 14, No. 3, Art. 40, March 2025 ([DOI: 10.1145/3714475](https://doi.org/10.1145/3714475), file [3714475.pdf](file:///p:/prj_2026.1/VLA/3714475.pdf)).
* **Ý tưởng cốt lõi:** Nghiên cứu ảnh hưởng của **hàm chi phí giống người (human-likeness cost function)** trong Sampling-Based Motion Planning (SBMP) — tối ưu góc khuỷu tay (elbow swivel angle), giới hạn khớp tự nhiên và hình dạng end-effector (parallel gripper vs. bàn tay nhiều ngón) — lên **tính dễ đoán ý định (legibility)** của chuyển động cánh tay robot.
* **Thực nghiệm:** Nghiên cứu người dùng trực tuyến ($N = 94$ người tham gia) so sánh 4 kiểu chuyển động (functional, legible heuristic, human-like, expert kinesthetic).
* **Điểm mạnh & Điểm yếu:** Kết quả cho thấy chuyển động giống người tăng cảm giác tự nhiên (naturalness), nhưng mô hình nghiên cứu qua video online (chưa đánh giá an toàn/tiếp xúc vật lý trực tiếp tại chỗ) và chỉ dừng ở bài toán path planning kinematically.
* **Liên hệ với hướng VLA của bạn:** Nếu làm VLA hướng tới HRI/handover hoặc hợp tác người–robot, việc đưa **legibility / human-likeness reward hoặc cost** vào quá trình sinh quỹ đạo VLA (hoặc post-processing quỹ đạo) là một góc nhìn khá độc đáo, nhưng không mạnh bằng hướng tận dụng **D405 + Torque** cho tác vụ kỹ thuật cao.

---

### 2.2. Bài giảng & Tài liệu Nền tảng (`Shared/`, `References/`, `video_yt_list.txt`)

1. **Bài giảng trọng tâm VLA ([19. Vision-Language-Action (VLA) Models.pdf](file:///p:/prj_2026.1/VLA/Shared/19.%20Vision-Language-Action%20%28VLA%29%20Models.pdf), 27 trang — Gyeongsik Moon, Korea Univ., slide credit Yunzhu Li, 05/2025):**
   * Giải thích sự chuyển dịch từ **RL trong mô phỏng** (rollout chậm, không có nhãn tường minh, sim-to-real gap) sang **VLA Supervised Learning** trên dữ liệu teleoperation (Mobile ALOHA) kết hợp **Diffusion / Flow-Matching** (OpenVLA, $\pi_0$, $\pi_{0.5}$, Helix, Gemini Robotics, GR00T, DYNA-1).
   * **Các vấn đề mở được nhấn mạnh ngay trên slide 23–27 (cực kỳ quan trọng):**
     * *Slide 23:* Đánh giá mô hình ngoài đời thực đắt đỏ, nhiễu; **tương quan yếu giữa training loss và real-world success rate**!
     * *Slide 24:* Sim-to-real gap (vật cứng/biến dạng/vải), số hóa thế giới thực (digitalization of real world).
     * *Slide 25–26:* Thiếu **3D? Structural Prior? Learning + Physics?** Các VLM/LLM nền tảng hiện tại **thiếu hiểu biết hình học (geometric), hiện thân (embodied) và tương tác vật lý (physical interactions)**.
     * *Slide 27:* Adaptation / Life-long learning (cải thiện qua trải nghiệm sau khi triển khai).

2. **Hệ thống slide 3D Vision, Generative Models & Robotics (`Shared/` 1–18 & `References/` 23 file + [URL.docx](file:///p:/prj_2026.1/VLA/References/URL.docx)):**
   * Bạn đang sở hữu bộ tài liệu rất bài bản từ 3 khóa học uy tín (Korea University CV, Andreas Geiger – Uni Tübingen, Davide Scaramuzza – RPG UZH, Stanford CS231n 2025):
     * **Hình học 3D & Camera (`Shared/` 2–9, `References/`):** Camera Calibration, Epipolar Geometry, Triangulation, SfM, MVS. Đây là nền tảng trực tiếp để làm **Hand-Eye Calibration chính xác** giữa D435i (ngoài) và D405 (cổ tay) và hợp nhất point cloud đa góc nhìn.
     * **Biểu diễn 3D & 3DGS (`Shared/` 12–14, `3dv_part1.pdf`, `Lecture_10_3_GS_and_Humans_lecture.pdf`):** Point Cloud, Voxel, Mesh, Implicit Function và **3D Gaussian Splatting (3DGS)** — cực kỳ hữu ích nếu bạn cần Real-to-Sim hoặc biểu diễn 3D gọn nhẹ.
     * **Generative Models & Kinematics/RL (`Shared/` 15–18, `lecture_13/14/17.pdf`):** VAE, GAN, Diffusion/Flow Matching, Forward/Inverse Kinematics, 3D Rotations (SO(3)/quaternions), MDP/Q-Learning/RL.

3. **Danh sách Video & Tài nguyên (`video_yt_list.txt`):**
   * `fRVtOCbOnJI`: *The Future of Robotics: How Vision-Language-Action (VLA) Models Work*
   * `jnCog3oMxzM`: *Vision-Language-Action (VLA) Models Explained: One Model, Every Robot, Zero Retraining (2026)*
   * `8dZUOo5xWFw`: *Introduction to VLAs / Understanding VLA Models: The ChatGPT Moment for Robotics*
   * `Bnqt-YOkAGI`: *[Introduction to Computer Vision] 19. Vision-Language-Action (VLA) Models* (bài giảng khớp với file `19...pdf`)
   * Các repo tham chiếu: `huggingface/lerobot`, `Physical Intelligence (Pi-0)`, `SmolVLA`, `NVIDIA GR00T`, `SO-ARM`, `LeKiwi`.

---

## 3. Bảng So sánh Các Mô hình VLA SOTA (2024–2026) dưới Ràng buộc RTX 4080 (16 GB)

| Mô hình (Năm / Nguồn) | Link xác thực | Kiến trúc & Action Head | Đầu vào (Modality) | Tham số | Tốc độ suy luận (Hz) | VRAM Fine-tune / Inference | Khả năng chạy trên **RTX 4080 (16 GB) + B601-DM** |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **ACT** *(RSS 2023, baseline LeRobot)* | `huggingface/lerobot` | CVAE + Transformer Action Chunking | 2D RGB (đa cam) + Joint state | ~80M | > 50 Hz (rất nhẹ) | ~2–4 GB | **Rất dễ.** Baseline bắt buộc trong LeRobot, train ~30–60 phút. Không hiểu ngôn ngữ mở. |
| **DP3** *(RSS 2024)* | [arXiv:2403.03954](https://arxiv.org/abs/2403.03954) | Sparse PointNet Encoder + Diffusion Action Policy | **3D Point Cloud** + Joint state | ~100M–150M | ~15–30 Hz *(ước lượng theo DDIM 10 bước)* | ~6–12 GB | **Rất tốt.** Chạy mượt trên 16 GB VRAM, đặc biệt hợp D435i/D405 point cloud; nhưng thiếu VLM ngữ nghĩa. |
| **OpenVLA** *(CoRL 2024)* | [arXiv:2406.09246](https://arxiv.org/abs/2406.09246) | SigLIP + DINOv2 + Llama-2 7B (Discrete Action Tokens) | 2D RGB (1 góc nhìn) + Text | **7B** | ~3–6 Hz (chậm) | Fine-tune LoRA 4-bit: ~16–22 GB; BF16: >28 GB | **Rất chật / Hạn chế.** Inference 4-bit chậm, thiếu wrist-cam & 3D, dễ OOM trên 16 GB nếu thêm depth/history. |
| **OpenVLA-OFT** *(2025)* | `openvla/openvla` | OpenVLA + Parallel Decoding + Continuous L1 Action Chunking + OFT | 2D RGB (có wrist cam) + Proprio + Text | **7B** | ~4.2–71.4 Hz trên A100 *(tùy batch/chunk)* | ~20–27 GB (LoRA/OFT) | **Khó train thoải mái trên 16 GB** (cần 4-bit QLoRA chặt chẽ, batch=1–2). |
| **$\pi_0$ / $\pi_0$-FAST** *(PI, 2024–2025)* | [arXiv:2410.24164](https://arxiv.org/abs/2410.24164) | PaliGemma VLM + **Flow Matching** Action Expert | Multi-view 2D RGB + Joint state + Text | **~3B** | Cao (action chunk 50 bước) | ~25–78 GB (full/LoRA tiêu chuẩn; cần GPU 24–80 GB) | **Vượt ngưỡng 16 GB** nếu fine-tune chuẩn; chỉ inference 4-bit/quantized mới vừa 16 GB. |
| **GR00T N1** *(NVIDIA, 2025)* | [arXiv:2503.14734](https://arxiv.org/abs/2503.14734) | Dual-system VLM + Diffusion Transformer (Humanoid-oriented) | Multi-view 2D RGB + Proprio + Text | Vài tỷ (Large) | Lên tới ~120 Hz ở tầng low-level | ~78 GB+ (khuyến nghị A100/H100) | **Không phù hợp** để train/ablate trực tiếp trên 1× RTX 4080 16 GB. |
| **SmolVLA** *(Hugging Face, 2025)* | [arXiv:2506.01844](https://arxiv.org/abs/2506.01844) | SmolVLM2 (truncated) + **Flow Matching** Action Expert + **Async Stack** | Multi-view 2D RGB + Joint state + Text | **~450M** | Cao (tách luồng async inference + chunking) | **6–16 GB** (train 1 GPU consumer rất mượt) | **Ứng viên nền tảng #1 cho RTX 4080 16 GB.** Tích hợp sẵn trong LeRobot, hỗ trợ B601-DM. Nhược điểm: chỉ dùng 2D RGB, mù độ sâu 3D & mù lực! |
| **SpatialVLA** *(RSS 2025)* | [arXiv:2501.15830](https://arxiv.org/abs/2501.15830) | VLM + **Ego3D Position Encoding** + Adaptive Action Grids | RGB + Depth / 3D + Text | ~3B–4B `[cần kiểm tra lại bản release]` | Trung bình (~5–15 Hz) | ~24–40 GB+ để train | **Khó train trên 16 GB**, nhưng ý tưởng Ego3D Encoding rất đáng học hỏi để đưa vào backbone nhỏ. |
| **PointVLA** *(IEEE RA-L 2025)* | [arXiv:2503.07511](https://arxiv.org/abs/2503.07511) | Đóng băng VLA 2D + **Modular 3D Point Cloud Skip-Block Injection** | 2D RGB + **3D Point Cloud** + Text | 7B (nếu dùng OpenVLA) + Adapter nhỏ | ~3–6 Hz (theo backbone) | Phụ thuộc backbone (~18–24 GB với 7B) | **Kiến trúc modular cực hay**, hoàn toàn có thể áp dụng triết lý này lên **SmolVLA 450M** để vừa khít 16 GB! |
| **BridgeVLA / GeoVLA / 3DVLA** *(2025–2026)* | [2506.07961](https://arxiv.org/abs/2506.07961) / [2508.09071](https://arxiv.org/abs/2508.09071) / [2605.29416](https://arxiv.org/abs/2605.29416) | Chiếu 3D thành 2D multi-view heatmaps (BridgeVLA) hoặc geometry tokens | RGB-D / Point Cloud + Text | Khác nhau theo backbone | Trung bình–Cao | ~16–40 GB | Tham khảo kỹ thuật **2D–3D Input-Output Alignment** giúp ít dữ liệu (few-shot) vẫn chuẩn xác. |
| **ForceVLA / ForceVLA2** *(2025–2026)* | [2505.22159](https://arxiv.org/abs/2505.22159) / [2603.15169](https://arxiv.org/abs/2603.15169) | VLA + **Force-aware MoE (FVLMoE)** / Hybrid Force-Position | 2D RGB + **6-axis F/T sensor** + Text | Quy mô VLA lớn (nhiều GB) | Đủ cho contact-rich | > 24 GB | Phụ thuộc **cảm biến F/T 6 trục đắt tiền** mà B601-DM không có sẵn, và chỉ dùng ảnh 2D. |
| **TA-VLA** *(2025)* & **CompVLA** *(2026)* | [2509.07962](https://arxiv.org/abs/2509.07962) / [2609.23614](https://arxiv.org/abs/2609.23614) | Torque Adapter trong Denoising Decoder (TA-VLA); dự đoán quỹ đạo + **Variable Stiffness** (CompVLA) | 2D RGB + **Joint Torque / F/T** + Text | Dựa trên $\pi_0$ / RDT (≥ 1B–3B) | Cao ở tầng VIC | ≥ 24 GB | Ý tưởng hay nhưng: (1) dùng backbone quá nặng cho 16 GB, (2) **thiếu độ sâu 3D cận cảnh (pre-contact blindness)**. |
| **FailSafe / VLA-Tug / VLaRL** *(2025–2026)* | [VLA-Tug](https://arxiv.org/find/all/1/all:+VLA-Tug/0/1/0/all/0/1) / `FailSafe` / `VLaRL` | Latent probing phát hiện lỗi (VLA-Tug) + Residual RL sim-to-real (VLaRL) | RGB + Latent VLA + Sim RL | Nhẹ ở phần probe/residual | Real-time (probe nhẹ) | ~12–24 GB | Rất tốt để làm lớp bổ trợ, nhưng bản thân bộ probe/RL trên 2D vẫn thiếu tín hiệu tiếp xúc vật lý cận cảnh. |

---

### Kết luận rút ra từ Bước 1
1. **Điểm nghẽn tính toán:** Với **RTX 4080 (16 GB VRAM)**, tuyệt đối tránh lao vào fine-tune các mô hình 3B–7B nặng nề làm đối tượng chính. **SmolVLA (450M, Flow Matching, Async Inference, LeRobot-native)** hoặc kiến trúc **Lightweight Dual-System (Frozen Compact VLM + 3D/Force Flow-Matching Expert)** là bệ phóng lý tưởng nhất.
2. **Điểm nghẽn khoa học của SOTA:**
   * Nhóm **Lightweight VLA** (SmolVLA) chạy nhanh trên 16 GB nhưng **chỉ dùng ảnh 2D RGB** → mù chiều sâu cận cảnh và mù lực tiếp xúc.
   * Nhóm **3D VLA** (DP3, PointVLA, SpatialVLA) giải quyết được hình học 3D nhưng **mù lực (kinematic-only)** → dễ kẹt hoặc gãy vật khi cắm/lắp/vặn.
   * Nhóm **Force/Compliance VLA** (ForceVLA, CompVLA, TA-VLA) giải quyết được khi *đã chạm*, nhưng **mù hình học cận cảnh trước khi chạm (pre-contact blindness)**, phụ thuộc ảnh 2D hoặc cảm biến F/T gắn cổ tay đắt đỏ, và dùng backbone quá nặng.
   * Đây chính là cơ hội vàng cho bộ phần cứng **reBot-DevArm B601-DM (QDD torque + MIT mode) + D435i + D405 (sub-mm close-up 3D)**.

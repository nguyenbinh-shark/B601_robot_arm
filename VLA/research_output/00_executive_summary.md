# 00. Tóm tắt Điều hành (Executive Summary — Đọc trong 5 phút)

> **Kết luận nhanh:** Bộ phần cứng bạn đang có (**reBot Arm B601-DM + RealSense D435i + RealSense D405 + RTX 4080 16 GB**) là một cấu hình **rất mạnh và cực kỳ hiếm** để viết bài báo Q1/Top-tier (ICRA, IEEE RA-L, CoRL), miễn là bạn **không** chạy đua mô hình lớn hay làm pick-and-place thông thường, mà đánh thẳng vào bài toán **Thao tác Tiếp xúc Chính xác Dưới Milimet Không cần Cảm biến Lực F/T (Sub-mm Contact-Rich Manipulation without F/T Sensors)**.

---

## 1. Bối cảnh & Ràng buộc Phần cứng Thực tế (Đã kiểm chứng từ Workspace)

* **Robot:** `reBot Arm B601-DM` ([robot_B601.pdf](file:///p:/prj_2026.1/VLA/robot_B601.pdf)) — 6+1 DOF, motor QDD Damiao (3× DM4340P + 4× DM4310), độ lặp lại ±0.2 mm, tải 1.5 kg, CAN 1 Mbps, hỗ trợ **MIT Impedance Mode** ($\tau, K_p, K_d$), **Pinocchio**, **LeRobot**, **Isaac Lab**.
* **Cảm biến:** `D435i` (3D toàn cảnh 0.3–3 m) + `D405` (3D cận cảnh < 1 mm ở 7–50 cm gắn cổ tay).
* **PC/GPU:** Dual Intel Xeon Gold 6138, 64 GB RAM, **NVIDIA RTX 4080 (16 GB VRAM)** ([cấu hình PC.jpg](file:///p:/prj_2026.1/VLA/c%E1%BA%A5u%20h%C3%ACnh%20PC.jpg)).
  * *Hệ quả bắt buộc:* Loại bỏ việc full fine-tune các mô hình 3B–7B ($\pi_0$, OpenVLA-7B, GR00T N1). Sử dụng chiến lược **Lightweight VLM (~400M đóng băng/LoRA) + Adapter 3D/Lực + Flow-Matching Action Expert (~100M)** → chỉ tốn **~8.5–10 GB VRAM** khi train trên RTX 4080.

---

## 2. Khoảng trống Lớn nhất của SOTA VLA (2025–2026) & Đề xuất Số 1

Qua phân tích SOTA và bộ tài liệu cục bộ ([01_materials_summary.md](file:///p:/prj_2026.1/VLA/research_output/01_materials_summary.md), [02_research_gaps.md](file:///p:/prj_2026.1/VLA/research_output/02_research_gaps.md)):
* **Các 3D-VLA** (*DP3, SpatialVLA, PointVLA*) chỉ học hình học, **mù lực khi va chạm** → dễ kẹt (jamming) khi cắm/lắp khe hở < 1 mm.
* **Các Force/Compliance VLA** (*ForceVLA, CompVLA, TA-VLA*) chỉ dùng **ảnh 2D RGB** nên **mù chiều sâu trước khi chạm (pre-contact blindness)**, lại đòi hỏi **cảm biến F/T \$3,000–\$5,000** và GPU > 24 GB.

### Ba Đề xuất & Lựa chọn Tối ưu ([03_three_proposals_review.md](file:///p:/prj_2026.1/VLA/research_output/03_three_proposals_review.md))

| Xếp hạng | Tên đề xuất | Đóng góp cốt lõi | Phù hợp phần cứng & 16 GB VRAM |
| :---: | :--- | :--- | :---: |
| **#1 (CHỌN)** | **`GeoComp-VLA`** *(Sub-mm 3D + Sensorless Force/Impedance)* | Nối liền **Pre-contact 3D (D435i + D405)** với **Post-contact Sensorless Compliance (Damiao QDD + Pinocchio)** trong Flow-Matching VLA ~510M tham số, đồng dự đoán quỹ đạo + độ cứng $K_p$. | **9.8 / 10** — Tận dụng sạch 100% điểm mạnh phần cứng; chặn nghi ngờ bằng đối chứng Oracle F/T trong Isaac Lab. |
| **#2** | **`SafeRecover-VLA`** *(Failure Detection + ERG Safety)* | Phát hiện lỗi (trượt/kẹt) bằng D405 + QDD torque, tự sửa sai và bọc khiên an toàn **ERG/CBF** (kế thừa trực tiếp 3 paper RCIM/ESWA/THRI của bạn). | **9.0 / 10** — Rất hợp làm **bài báo #2 (RCIM Q1 / IROS)** mở rộng ngay trên nền tảng của bài #1. |
| **#3** | **`Wrist3D-VLA`** *(Canonical 3D + Real2Sim)* | Hợp nhất 3D về hệ quy chiếu cổ tay để bất biến góc camera + tăng cường dữ liệu bằng Isaac Lab/3DGS. | **8.5 / 10** — Cạnh tranh cao với PointVLA/BridgeVLA nếu không có thêm yếu tố lực. |

---

## 3. Tóm tắt Bản thiết kế `GeoComp-VLA` ([04_best_proposal_blueprint.md](file:///p:/prj_2026.1/VLA/research_output/04_best_proposal_blueprint.md))

* **Kiến trúc:**
  * *Semantic:* SmolVLM2 (~400M, đóng băng/LoRA, async 10–15 Hz).
  * *3D Geometry:* Dual-Scale PointNet (~5M) xử lý 512 điểm D435i (Base frame) + 512 điểm D405 (TCP frame).
  * *Sensorless Force:* Pinocchio RNEA + mô hình ma sát hiệu chỉnh trên CPU Xeon (200 Hz) → $\hat{\mathbf{w}}_{\text{ext}} \in \mathbb{R}^6$ (16 bước lịch sử) → Encoder (~2M).
  * *Action–Impedance Head:* Flow Matching (~100M, 25 Hz) xuất đồng thời chunk 16 bước $(\text{pose}/q_{\text{des}}, g, \log \mathbf{K}_p)$ → nội suy 200 Hz gửi thẳng lệnh **MIT Mode** qua CAN 1 Mbps.
* **5 Bài toán thực nghiệm ăn điểm:** (1) Peg-in-hole 0.3–0.5 mm, (2) Cắm giắc USB-A/RJ45, (3) Vặn nắp có ren, (4) Lau/chà bề mặt nghiêng chưa biết độ cao, (5) Lắp ráp 2 bước khi dời vị trí camera D435i + đối chứng **Sensorless vs. Oracle F/T trong Isaac Lab**.
* **Baselines:** ACT, SmolVLA (2D), DP3 (3D-only), và Ablations (bỏ D405, bỏ lực ước lượng, bỏ $K_p$ biến thiên).

---

## 4. Ba Việc Cần Làm Ngay Trong Tuần Đầu Tiên

1. **Thiết kế & in 3D ngàm gắn `D405` lên cổ tay `reBot B601-DM`** (từ file CAD mở của repo `Seeed-Projects/reBot-DevArm`) sao cho tâm D405 nhìn chéo vào đầu kẹp ở khoảng cách ~10–15 cm (nằm gọn trong vùng nét nhất của D405 là 7–50 cm).
2. **Chạy thử vòng lặp CAN 1 Mbps (200 Hz) ở MIT Mode + Pinocchio Gravity Compensation** trên Ubuntu với B601-DM để kiểm chứng rằng tay đứng yên được khi giữ $K_p=0, \tau_{\text{cmd}} = \hat{\tau}_g(q)$ và đo được độ nhạy khi bạn dùng tay chạm nhẹ vào đầu kẹp.
3. **Cài đặt `lerobot` + chạy test fine-tune mẫu `SmolVLA` trên RTX 4080 (16 GB)** để chốt chính xác batch size & VRAM thực tế trên máy của bạn trước khi ghép thêm nhánh 3D D405 và Force.

---

## 5. Danh mục Toàn bộ Báo cáo đã Tạo
* [00_executive_summary.md](file:///p:/prj_2026.1/VLA/research_output/00_executive_summary.md) — Tóm tắt điều hành (file này)
* [01_materials_summary.md](file:///p:/prj_2026.1/VLA/research_output/01_materials_summary.md) — Tóm tắt toàn bộ tài liệu cục bộ, phần cứng & bảng so sánh SOTA VLA 2024–2026
* [02_research_gaps.md](file:///p:/prj_2026.1/VLA/research_output/02_research_gaps.md) — Phân tích 5 khoảng trống nghiên cứu 2025–2026 & các hướng cần tránh
* [03_three_proposals_review.md](file:///p:/prj_2026.1/VLA/research_output/03_three_proposals_review.md) — 3 đề xuất bài báo, phản biện đóng vai Reviewer & bảng chấm điểm
* [04_best_proposal_blueprint.md](file:///p:/prj_2026.1/VLA/research_output/04_best_proposal_blueprint.md) — Thiết kế kỹ thuật chi tiết, toán học, VRAM, thí nghiệm & roadmap 16 tuần cho `GeoComp-VLA`

# Hướng dẫn in 3D & Lắp ghép cụm sau tay thu dữ liệu B601 (AS5048A · M3/M2 Tự Taro)

Tất cả chi tiết phía sau động cơ `RS00` đã được tối ưu gọn sạch trên FreeCAD cho công nghệ **in 3D FDM**:
- **Lỗ hẹp tự taro (Self-tapping 3D-printed holes):** Toàn bộ nắp đậy, đế cảm biến, khung cò, vỏ bảo vệ AS5048A và thanh răng đều dùng lỗ trụ hẹp chuẩn in 3D (**`Ø2.75 mm` cho ốc M3**, **`Ø1.75 mm` cho ốc M2**) có **miệng vát côn dẫn hướng (lead-in chamfer)** để đặt ốc vào vặn thẳng ngay, bám ren cực chắc mà **không cần nhét đai ốc lỉnh kỉnh**, giúp thành hông thân máy liền lạc, kín bụi và thẩm mỹ.
- **Chỉ giữ đúng 3 đai ốc M3 tại báng tay cầm chính:** 2 bu-lông xuyên cổ mộng báng tay (`M3×40`) và 1 bu-lông xuyên đuôi vành cò (`M3×30`) chịu toàn bộ mô-men bẻ khi cầm cả cụm đầu robot nên giữ hốc lục giác âm cho **3 đai ốc M3** để siết lực lớn không bao giờ tuôn. **Không dùng bất kỳ đai ốc M2 nào (`0` đai ốc M2).**
- **11 file STL và STEP xoay sẵn mặt phẳng đặt in (`Z = 0`):** Có thể kéo thả trực tiếp file `.stl` trong `STL_In_3D/` hoặc file `.step` trong `STEP_Tung_Part/02_Chi_Tiet_In_3D_Xoay_San_Ban_In/` vào Slicer (OrcaSlicer / Bambu Studio / PrusaSlicer) và bấm in ngay; kèm đủ STEP rời từng chi tiết ở tọa độ lắp ghép trong `STEP_Tung_Part/01_Chi_Tiet_In_3D_Toa_Do_Lap_Ghep/` và `03_Linh_Kien_Co_Khi_Dien_Tu_Oc_Vit/`.

---

## 1. Danh sách 11 chi tiết in 3D (`STL_In_3D/`)

Khuyến nghị thiết lập Slicer: **3–4 vòng tường (`perimeters` / `wall loops`)** để thành lỗ `Ø2.75` và `Ø1.75` đủ thịt nhựa cho răng ốc M3/M2 cắn sâu; riêng bánh răng và thanh răng in layer `0.12 mm`, `80–100% infill`.

| STT | File STL | Chi tiết | Kích thước trên bàn in (X × Y × Z, mm) | Ghi chú đặt in |
|---:|---|---|---|---|
| 01 | `01_IntegratedHandle.stl` | Thân chính (`IntegratedHandle`) | `79.0 × 56.0 × 96.5` | Mặt sau phẳng chạm bàn in, thành ngoài liền khối 100%, **0 support**. |
| 02 | `02_Grip.stl` | Báng tay cầm (`Grip`) | `47.0 × 94.0 × 36.0` | Đặt mặt bên phẳng chạm bàn in (support nhẹ dưới lưỡi mộng). |
| 03 | `03_BackCover.stl` | Nắp sau (`BackCover`) | `40.0 × 51.0 × 7.5` | Mặt ngoài phẳng chạm bàn in, **0 support**. |
| 04 | `04_TrackerMount.stl` | Đế VIVE Tracker (`TrackerMount`) | `32.0 × 44.0 × 24.0` | Đáy phẳng chạm bàn in. |
| 05 | `05_TriggerPinion.stl` | Bánh răng `m0.8 Z18` (`TriggerPinion`) | `16.0 × 15.8 × 25.4` | Layer `0.12 mm`, `100% infill`, brim + support nhỏ dưới vai. |
| 06 | `06_MagnetHub.stl` | Ổ nam châm `Ø6×3` (`MagnetHub`) | `9.2 × 9.2 × 6.3` | Đáy phẳng chạm bàn in, **0 support**. |
| 07 | `07_TriggerRack.stl` | Thanh răng `m0.8` (`TriggerRack`) | `38.0 × 8.0 × 5.8` | Mặt bên phẳng chạm bàn in, **0 support**, răng nằm ngang cực nét. |
| 08 | `08_SqueezePaddle.stl` | Cò bấm trượt (`SqueezePaddle`) | `18.5 × 30.1 × 13.6` | Đặt mặt bên phẳng kín `Y = +6.8` chạm bàn in. |
| 09 | `09_TriggerFrame.stl` | Khung cò nguyên khối (`TriggerFrame`) | `61.5 × 37.0 × 41.5` | Mặt bích phẳng `Z = -26` úp sát bàn in. |
| 10 | `10_TriggerGuard.stl` | Vành bảo vệ rộng 26,2 mm khe ngón trỏ (`TriggerGuard`) | `106.5 × 58.0 × 26.0` | Đặt mặt bên phẳng rộng chạm bàn in (khoang luồn ngón trỏ đã nới rộng `26.2 × 32.5 mm`). |
| 11 | `11_EncoderHousing.stl` | Vỏ bảo vệ AS5048A (`EncoderHousing`) | `27.6 × 16.6 × 13.0` | Mặt lưng phẳng kín hoàn toàn chạm bàn in, **0 support**. |

---

## 2. Bảng vật tư ốc vít M3 / M2 tinh gọn (BOM)

| Quy cách ốc | Số lượng | Vị trí lắp | Kiểu bắt ren |
|---|---:|---|---|
| **M3 × 6** SHCS | **2** | `D435OriginalMount` → Camera `RealSense D435` (`45 mm`) | Vặn qua gá dày `3.0 mm` vào ren kim loại M3 mặt lưng `D435` (ăn sâu đúng `3.0 mm` chuẩn hãng Intel). |
| **M3 × 14** SHCS | **4** | `IntegratedHandle` → Motor `RS00` (`PCD Ø38`) | Vặn vào ren kim loại M3 có sẵn của motor `RS00` (ăn sâu `4.0 mm`). |
| **M3 × 12** SHCS | **8** | `TrackerMount` (4) + `TriggerFrame` (4) → `IntegratedHandle` | **Tự taro** trực tiếp vào lỗ in `Ø2.75 mm` sâu `11–11.5 mm` (**không cần đai ốc**). |
| **M3 × 10** SHCS | **6** | `BackCover` (4) → `IntegratedHandle`; Mũi `TriggerGuard` (2) → `TriggerFrame` | **Tự taro** trực tiếp vào lỗ in `Ø2.75 mm` sâu `8–10 mm` (**không cần đai ốc**). |
| **M3 × 40** SHCS | **2** | Cổ mộng `Grip` ↔ `IntegratedHandle` | Xuyên ngang 40 mm + **2 × Đai ốc M3** âm hốc lục giác (chịu lực cầm tay chính). |
| **M3 × 30** SHCS | **1** | Đuôi `TriggerGuard` ↔ `Grip` | Xuyên ngang 30 mm + **1 × Đai ốc M3** âm hốc lục giác báng tay. |
| **M2 × 10** *(hoặc M2×12)* | **2** | `SqueezePaddle` ↔ `TriggerRack` | Xuyên qua má trái + thanh răng, **tự taro** vào má phải `Ø1.75 mm` dày `3.8 mm` (**0 đai ốc**). |
| **M2 × 8** SHCS | **2** | `EncoderHousing` → `TriggerFrame` | **Tự taro** trực tiếp vào vấu nhựa `Ø1.75 mm` dày `5.5 mm` (**0 đai ốc**). |
| **M2 × 5** *(hoặc M2×6)* | **2** | `AS5048A PCB` → `EncoderHousing` | **Tự taro** vào lỗ mù `Ø1.75 mm` sâu `4.1 mm`, mặt lưng vỏ kín đẹp (**0 đai ốc**). |
| **Vít trí M2 × 3** *(hoặc ốc M2×4)* | **1** | `MagnetHub` → Trục vát D `TriggerPinion` | **Tự taro** vào lỗ `Ø1.75 mm` ép thẳng lên mặt vát chữ D của trục `Ø4`. |
| **Vít 1/4"-20 UNC × 3/8"** | **1** | `TrackerMount` → `VIVE Tracker 3.0` | Vặn từ hốc dưới đế lên ren chuẩn của VIVE Tracker. |

> **Tổng kết vật tư cực gọn:**
> - **Ốc M3:** `2 × M3×6` (bắt cam D435), `4 × M3×14`, `8 × M3×12`, `6 × M3×10`, `1 × M3×30`, `2 × M3×40` và **chỉ đúng `3 × Đai ốc M3`**.
> - **Ốc M2:** `2 × M2×5` (hoặc `M2×6`), `2 × M2×8`, `2 × M2×10` (hoặc `M2×12`), `1 × Vít trí M2×3` và **`0` đai ốc M2**.
> - **Phụ kiện cụm cò:** `2 × Ty thép Ø3×58 mm`, `1 × Ty lò xo Ø3×41 mm`, `2 × Bạc đồng Ø4×Ø6×3.7 mm`, `1 × Lò xo nén Ø9×0.8×36.4 mm`, `1 × Nam châm đường kính Ø6×3 mm`.

---

## 3. Mẹo vặn ốc tự taro vào nhựa in 3D bền đẹp
1. Đảm bảo Slicer đặt **tối thiểu 3–4 vòng tường (`wall loops`)** để xung quanh lỗ `Ø2.75` / `Ø1.75` là nhựa đặc hoàn toàn (không ăn vào lớp infill rỗng).
2. Lần đầu tiên vặn ốc vào lỗ mới in: ấn nhẹ theo trục thẳng (nhờ miệng vát côn dẫn hướng ốc sẽ tự căn tâm), xoay đều tay tạo ren đến khi đầu ốc vừa chạm đáy bậc âm (`counterbore`) và nặng tay thì dừng — không cố vặn quá lực sau khi đã kịch mặt bích.

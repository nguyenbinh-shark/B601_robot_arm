# Kết quả thí nghiệm

| Câu hỏi | Dữ liệu để xem |
| --- | --- |
| Hai bộ điều khiển bám cùng quỹ đạo thế nào? | [Demo servo góc và HAC](baseline_demo/) · [Benchmark cơ sở](benchmark.json) |
| Bù tải và tinh chỉnh luật có tác dụng gì? | [HAC thích nghi](adaptive/) · [Đối chứng PID và Mamdani](feedback_compare/) · [Tinh chỉnh từng khớp](hac_refine/) |
| Cấu hình HAC nào được chọn? | [Tham số và sáu bảng luật sau tối ưu](hac_optimize/locked.json) · [Benchmark độc lập](hac_optimize/benchmark.json) |
| Quỹ đạo và tải ảnh hưởng đến tầm với ra sao? | [Quỹ đạo dài và gần biên](hac_extended/) · [Bản đồ tải–tầm với](torque_workspace/workspace.png) |
| Tay máy gắp–đặt thế nào? | [Ảnh scene](scene_preview/vla_scene_preview.png) · [Video so sánh hai bộ điều khiển](torque_workspace/gap_dat_servo_va_hac.mp4) · [Thí nghiệm T1–T8](real_tasks/) |
| Báo cáo ở đâu? | [Bản mở rộng và gói LaTeX](hac_extended/) · [Báo cáo ban đầu](hac_report/) |

Kết quả tích hợp ROS và camera nằm trong [desktop/](desktop/). Số đo thời gian tính của lõi điều khiển nằm trong [hardware/](hardware/rt_benchmark.json). Các lượt chạy lịch sử có trong [kho lưu trữ](../archive/README.md).

# reBot Arm B601-RS · Điều khiển HAC trong MuJoCo

Dự án nghiên cứu điều khiển tay máy sáu khớp bằng đại số gia tử (HAC). Mỗi khớp dùng một bảng luật ngôn ngữ riêng. Bộ servo góc và HAC mômen nhận cùng quỹ đạo để kiểm thử bám đường và gắp–đặt trong MuJoCo.

![Hai bộ điều khiển gắp khối xanh trong MuJoCo, nhìn từ bên và từ trên cao](artifacts/torque_workspace/gap_dat_frame.png)

## Bắt đầu

[Cài môi trường và chạy mô phỏng đầu tiên](docs/guides/simulation.md) · [Sử dụng Control Studio và MoveIt](docs/guides/control-studio.md)

Sau khi cài đặt, chạy HAC đã tối ưu trên quỹ đạo Cartesian với tải mô phỏng 5 kg.

```sh
rtk .venv/bin/python -m b601.demo --backend hac-optimized --trajectory cartesian --payload 5
```

## Kết quả chính

| Nội dung | Tệp xem ngay |
| --- | --- |
| HAC Differential Evolution | [Sáu bảng luật và tham số đã khóa](artifacts/hac_optimize/locked.json) · [Đồ thị so sánh](artifacts/hac_optimize/comparison.png) |
| Báo cáo HAC và quỹ đạo dài | [PDF](artifacts/hac_extended/HAC_B601_RS_extended.pdf) · [Nguồn LaTeX](artifacts/hac_extended/HAC_B601_RS_extended_LaTeX.zip) · [Video](artifacts/hac_extended/video/HAC_B601_RS_extended.mp4) |
| Tải và tầm với trong MuJoCo | [Bản đồ 0,75–5 kg](artifacts/torque_workspace/workspace.png) · [Đồ thị số 8](artifacts/torque_workspace/figure_eight.png) · [Video số 8](artifacts/torque_workspace/so_8_trong_ngan_sach_momen.mp4) |
| Gắp–đặt với MoveIt | [Video servo góc và HAC](artifacts/torque_workspace/gap_dat_servo_va_hac.mp4) · [Đồ thị](artifacts/torque_workspace/pick_place.png) |
| Kịch bản thao tác T1–T8 trong mô phỏng | [Video](artifacts/real_tasks/real_tasks_showcase.mp4) · [Kết quả T1–T7](artifacts/real_tasks/scenarios_t1_t7.json) · [Độ nhạy với tham số mô hình ở T8](artifacts/real_tasks/domain_randomization.png) |

## Cấu trúc repo

| Thư mục | Nội dung |
| --- | --- |
| [b601/](b601/) | Gói Python cho điều khiển, mô phỏng, ứng dụng desktop và các lệnh benchmark |
| [native/](native/) | Lõi HAC C++17 và cầu nối camera RealSense |
| [configs/](configs/) | Cấu hình tay máy và camera |
| [models/](models/) | Script tải đúng phiên bản URDF, MJCF và mesh của Seeed |
| [ros2/](ros2/) | Docker, MoveIt, RViz và các bài kiểm tra tích hợp |
| [tests/](tests/) | Kiểm thử tự động |
| [docs/](docs/) | Hướng dẫn, thiết kế, tiến độ và nhật ký thí nghiệm |
| [artifacts/](artifacts/README.md) | Kết quả mô phỏng, bảng luật đã khóa, báo cáo và video |
| [archive/](archive/README.md) | Vết benchmark và log lịch sử kèm danh sách SHA-256 |
| [VLA/](VLA/) | Tư liệu nghiên cứu thị giác, ngôn ngữ và hành động |

## Tài liệu kỹ thuật

- [Mô hình B601-RS](docs/simulation/MODEL.md) · [Thiết kế HAC](docs/simulation/HAC.md) · [Ước lượng tải và HAC thích nghi](docs/simulation/ADAPTIVE_HAC.md)
- [Benchmark cơ sở](docs/simulation/BENCHMARK.md) · [Giao tiếp phần cứng và điều kiện thử](docs/HARDWARE.md)
- [Quy trình](docs/WORKFLOW.md) · [Tiến độ](docs/PROGRESS.md) · [Nhật ký thí nghiệm](docs/EXPERIMENTS.md)

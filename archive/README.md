# Lưu trữ thí nghiệm B601-RS

`archive/artifacts/` giữ vết benchmark của HAC thích nghi, đối chứng PID/Mamdani và lần tinh chỉnh HAC trước DE. Khu vực này cũng giữ dữ liệu dò tham số, các lần thử thất bại và log hoặc bản ghi desktop từ phiên cũ. Đường dẫn dưới `archive/` giữ nguyên cấu trúc cũ để đối chiếu với [nhật ký thí nghiệm](../docs/EXPERIMENTS.md).

Dữ liệu chính nằm trong [artifacts](../artifacts/). Các lệnh `b601.adaptive_report`, `b601.feedback_plot` và `b601.hac_refine_plot` tự tìm vết đã lưu trữ nếu chưa có vết mới trong `artifacts/`. Khi chạy benchmark mới, dữ liệu mới được ghi vào `artifacts/`.

Kiểm tra tính toàn vẹn của 66 tệp đã chuyển từ thư mục gốc của repo.

```sh
rtk sha256sum --check --quiet archive/SHA256SUMS
```

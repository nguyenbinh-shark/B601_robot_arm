# Báo cáo HAC B601-RS

`main.tex` là nguồn báo cáo. `generated.tex` chứa bảng và chỉ số trích từ benchmark đã khóa. Thư mục `figures/` chứa toàn bộ hình cần để biên dịch độc lập.

Cần LuaLaTeX, latexmk, font Noto Serif, Noto Sans, Noto Sans Mono và các gói LaTeX được khai báo trong `main.tex`. Chạy tại thư mục chứa tệp.

```sh
rtk latexmk -lualatex -interaction=nonstopmode -halt-on-error main.tex
```

Trong workspace B601-RS, `b601.prepare_hac_report` đọc benchmark và manifest video để tái tạo bảng và hình. `b601.render_hac_report` chạy lại bốn ca đã chọn, đối chiếu vết và ghi các góc quay bằng EGL và FFmpeg. Nếu hệ thống chưa có FFmpeg, gói Python `imageio-ffmpeg` cung cấp bộ mã hóa thay thế.

Phần quỹ đạo tầm xa và gần biên nằm trong `extended.tex`. Dùng `b601.hac_extended benchmark`, `b601.plot_hac_extended` và `b601.render_hac_extended` để tái lập ba ca, đồ thị và video bổ sung.

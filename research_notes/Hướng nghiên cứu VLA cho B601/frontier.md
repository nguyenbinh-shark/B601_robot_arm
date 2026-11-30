# Các mốc VLA và điểm bắt đầu cho B601

## Đến 30 tháng 11 năm 2026, mô hình làm được gì?

### Takeaway
VLA nối ảnh, chỉ dẫn và hành động. Mô hình có thể kết hợp kỹ năng qua nhiều tác vụ, nhưng mức tổng quát phải gắn với bộ thử và robot cụ thể. [RT-2](https://robotics-transformer2.github.io/) · [π0.7](https://www.pi.website/blog/pi07)

### Cited Findings
- RT-2 (7/2023) mã hóa hành động thành token. Open X (10/2023) hợp nhất hơn một triệu quỹ đạo, 22 hiện thân và thử RT-1-X, RT-2-X. OpenVLA (2024) công khai model 7B tiền huấn luyện với 970.000 episode. Trang tác giả ghi rõ video WidowX/Google dùng zero-shot, còn Franka cần tinh chỉnh. [RT-2](https://robotics-transformer2.github.io/) · [Open X](https://robotics-transformer-x.github.io/) · [OpenVLA](https://openvla.github.io/)
- Đến 4/2026 nhóm π0.7 báo cáo kết hợp kỹ năng để dùng thiết bị bếp mới và gấp đồ trên robot không có dữ liệu gấp đồ riêng. Đây là thử nghiệm của nhóm trên thiết lập cụ thể. [π0.7](https://www.pi.website/blog/pi07)
- Preprint Asynchronous Robot Policies tháng 11/2026 tách mô-đun ngữ nghĩa chậm và mô-đun sinh hành động nhanh, một phản ứng trước độ trễ tính toán khi điều khiển theo thị giác. [ARP](https://arxiv.org/abs/2611.05155)

### Inferences
- Đối với người mới: policy là hàm chọn hành động. Ảnh + “đặt khối đỏ vào khay trái” + trạng thái robot → một đoạn điểm đặt ngắn → servo bám → quan sát lại. Khi đổi “trái” thành “phải” trong cùng cảnh thì đích đúng phải đổi. [SmolVLA](https://huggingface.co/docs/lerobot/main/smolvla)

### Gaps
- Các thí nghiệm trên chưa đo tỷ lệ thành công, độ trễ hoặc khả năng phục hồi riêng của B601.

## Nút thắt nào có bằng chứng?

### Takeaway
Độ bền với thay đổi hình học, hiểu lệnh đúng ngữ cảnh và trễ phản hồi còn là vấn đề có thể tạo thí nghiệm nhỏ, cố ý tách nguyên nhân lỗi. [LIBERO-Plus](https://arxiv.org/abs/2510.13626) · [Spa-Bench](https://arxiv.org/abs/2610.12696) · [ARP](https://arxiv.org/abs/2611.05155)

### Cited Findings
- LIBERO-Plus phân tích bảy trục thay đổi trong mô phỏng. Góc camera hoặc tư thế ban đầu khiến một số điều kiện giảm từ khoảng 95% xuống dưới 30%. [LIBERO-Plus](https://arxiv.org/abs/2510.13626)
- Spa-Bench, preprint tháng 10/2026, thử sáu nhiệm vụ bàn trên SO-101. Ba policy được đánh giá đầy đủ đạt 67,5–73,3% với tổ hợp không gian quen, 40,7–52,0% với tổ hợp giữ lại. Cùng cảnh và cùng cử động, gọi đích trực tiếp thay vì mô tả bằng quan hệ không gian cải thiện 28,3–40,0 điểm phần trăm. [Spa-Bench](https://arxiv.org/abs/2610.12696)
- Hướng thu tay người + tiếp xúc đã có cạnh tranh. TouchBridge (preprint 10/2026) dùng cảm biến xúc giác đầu ngón và tái ánh xạ trên bốn tác vụ, báo cáo 72,5% từ demonstration người so với 77,5% từ số demonstration điều khiển từ xa tương đương. [TouchBridge](https://arxiv.org/abs/2610.40349)

### Inferences
- Để đánh giá B601, giữ nguyên cảnh và đổi đích theo lời, chấm đúng vật/đích riêng với cầm, nâng và đặt. Giữ vật/ngày thu ngoài tập train. Báo riêng tình huống rơi vật, phản ứng nhầm, không phục hồi. Các số ở trên cung cấp bằng chứng rủi ro, không suy ra tỷ lệ cho B601. [Spa-Bench](https://arxiv.org/abs/2610.12696)

### Gaps
- Chỉ ghép cảm biến tiếp xúc với VLA hoặc làm tay thu dữ liệu không đủ để tuyên bố đầu tiên. Cần kiểm chứng tín hiệu nào thực sự giải thích cải thiện và so với phương pháp tương đương.

## Triển khai nhỏ nhất trên B601 như thế nào?

### Takeaway
Nhà cung cấp đã có hướng dẫn riêng cho B601-RS + LeRobot + SmolVLA. Đây là đối chứng có thể tái sử dụng. [Seeed Studio](https://wiki.seeedstudio.com/rebot_arm_b601_rs_lerobot/)

### Cited Findings
- Tài liệu Hugging Face dùng checkpoint 450M, lấy ~50 episode làm điểm khởi đầu (ví dụ 5 vị trí × 10 lượt), báo 20.000 bước khoảng 4 giờ trên một A100 cho cấu hình minh họa. Có thể hạ batch size. Đây là số của tutorial chứ chưa đo trên PC của chủ dự án. [SmolVLA và hướng dẫn tinh chỉnh](https://huggingface.co/docs/lerobot/main/smolvla)
- Seeed dùng khóa camera nhất quán lúc thu và rollout, phối hợp camera + trạng thái + chỉ dẫn để xuất action chunk. Tài liệu của hãng và bản LeRobot main có thể dùng CLI khác nhau, cần chốt phiên bản tương thích. ACT là baseline bắt chước thị giác/trạng thái dự đoán chuỗi hành động, có notebook chính thức. [Seeed](https://wiki.seeedstudio.com/rebot_arm_b601_rs_lerobot/) · [LeRobot notebooks](https://huggingface.co/docs/lerobot/main/notebooks)

### Inferences
- Chọn 2 mục tiêu có thể diễn đạt bằng hai lệnh trong cùng ảnh. Baseline ACT đơn nhiệm kiểm tra camera/động học. Khi so cùng bài đa nhiệm, cung cấp task ID cho ACT hoặc đánh giá riêng theo từng đích. Đầu tiên xem replay rồi chạy baseline trong mô phỏng. Thử 100 bước huấn luyện ở batch nhỏ, ghi peak VRAM, thời gian/bước, độ trễ p50/p95, sau đó mới dự toán. Trường độ sâu hoặc telemetry mở rộng đòi hỏi sửa processor/model hoặc mô-đun ngoại vi; ghi vào dataset không tự động giúp model tận dụng chúng. [SmolVLA](https://huggingface.co/docs/lerobot/main/smolvla)

### Gaps
- Mức 50 demo chỉ gợi ý pipeline và pilot một nhiệm vụ. Không có mức VRAM, Hz, đủ mẫu để công bố hay mức chính xác B601 đảm bảo từ các tài liệu này.

# Khoảng trống và phép thử cho B601

## Điều gì đã có?

### Takeaway
Chỉ ghép ảnh, lịch sử động cơ và VLA nhẹ sẽ trùng trực tiếp với MIM-VLA. Tương tự, một tay cầm thu demo hoặc một luật cứu gắp tự nó khó tạo điểm mới. [MIM-VLA, preprint tháng 10/2026](https://arxiv.org/abs/2610.08425) · [UMI, RSS 2024](https://umi-gripper.github.io/) · [ProbeAct, preprint](https://arxiv.org/abs/2606.09740)

### Cited Findings
- MIM-VLA mã hóa dòng, vị trí, vận tốc và cờ hợp lệ thành token cho nhánh điều khiển kẹp của SmolVLA, có nhãn tiếp xúc/pha. Nhóm thử phân biệt độ cản, thăm dò vật giống hình và gắp vật dễ vỡ. 75,0% so với 48,8% trên phép chọn vật có độ cản cao hơn trong 13 cặp vật là kết quả riêng của phép thử đó. [Bài gốc](https://arxiv.org/abs/2610.08425)
- UMI thu demo tay cầm, biểu diễn quỹ đạo tương đối và ghép trễ quan sát–thực thi. UMI-FT đã có bản với sensor F/T 6 trục trên từng ngón và đồng học vị trí, lực kẹp, độ cứng. FARM đã nghiên cứu chuyển từ tay cầm sang ngàm đồng hình kết hợp GelSight. [UMI](https://umi-gripper.github.io/) · [UMI-FT, ICRA 2026](https://umi-ft.github.io/) · [FARM, ICRA 2026](https://www.dfki.de/web/forschung/projekte-publikationen/publikation/17771)
- ProbeAct đã dùng tín hiệu nội tại kẹp và động học tay để nhận biết lỗi gắp/vận chuyển/đặt, còn FPC-VLA dùng giám sát thị giác-ngôn ngữ theo keyframe để phát hiện và sửa lỗi. [ProbeAct](https://arxiv.org/abs/2606.09740) · [FPC-VLA](https://fpcvla.github.io/)
- FD-VLA chưng cất tín hiệu lực lúc huấn luyện và chạy suy luận không cần F/T. CompVLA học đồng thời chuyển động và độ cứng, dùng F/T làm nhãn khi huấn luyện. Đề xuất GeoComp cũ coi sensorless compliance như khoảng trống rộng, kèm cấu hình B601-DM đã ghi trong chính tài liệu. [FD-VLA, ICRA 2026](https://arxiv.org/abs/2602.02142) · [CompVLA, CoRL 2026](https://www.microsoft.com/en-us/research/articles/compvla-stiffness-as-a-learnable-action-for-robots/) · [Blueprint cũ](../../VLA/research_output/04_best_proposal_blueprint.md)

### Inferences
- Thu hẹp phần còn có thể đóng góp vào chuyển quyết định sửa lỗi của người từ tay cầm sang tay máy quanh thời điểm chạm, và đo giá trị của việc căn sự kiện khi chuyển giữa hai bố trí. Hướng nguy cơ thấp hơn nghiên cứu lắp ghép dưới milimét vốn cần đo sai số, lực và độ cứng độc lập.

### Gaps
- Các nguồn đã kiểm chưa chứng minh tính mới tuyệt đối của câu hỏi hoặc xác nhận trạng thái phần cứng B601. Cần tra tiếp bằng mô tả chính xác phương pháp khi thiết kế chốt.

## Câu hỏi nào có thể bị bác bỏ?

### Takeaway
Với cùng ngàm và dữ liệu trình diễn bằng tay, căn cửa sổ lịch sử theo lần chạm đầu tiên có giúp B601 học từ người *khi nào nên đặt xuống và gắp lại sau một lần gắp lệch*, qua đó chuyển đúng vật đến đúng khay ở các vật chưa thấy với ít lần can thiệp nhầm hơn hay không? Đây là đề xuất thí nghiệm.

### Cited Findings
- Biểu diễn dựa trên dữ liệu động cơ đã có kiểm chứng trên vật thật, nhưng các bài toán chính được MIM-VLA nêu là đánh giá độ cản, chủ động thăm dò và gắp nhẹ. Phép so sánh gần nhất trong đề tài sẽ là phiên bản B601 của lớp học từ lịch sử động cơ và nhãn pha. [MIM-VLA](https://arxiv.org/abs/2610.08425)

### Inferences
- Trong demo, người gắp cả thành công và gắp lệch rồi sửa. Dán nhãn timeline bằng video độc lập: ngón chạm, bắt đầu nhấc, vật nghiêng/trượt, quyết định hạ xuống, điểm gắp mới, đặt đích. Policy chỉ nhận thông tin đã đến trước thời điểm quyết định. Không đưa nhãn video tương lai, cò tay hoặc tracker không sẵn có khi robot tự chạy vào input. Tính tư thế đầu kẹp qua FK khi triển khai.
- Từ ảnh đầu kẹp, câu lệnh, độ mở đặt/đo, vận tốc, telemetry RS00 lưu đúng ý nghĩa và cờ hợp lệ, ước lượng mốc chạm và dùng head nhỏ dự đoán tiếp tục/hạ rồi gắp lại. Cho mọi phương pháp cùng một tập hành động phục hồi được phép, cùng ngân sách một lần thử lại và cùng giới hạn lệnh. Che bàn tay người khỏi ảnh nếu cần; kiểm tra khác biệt truyền động/hệ trục/cập nhật giữa hai bố trí.
- Hai đối tượng và hai khay hiện trong cùng cảnh, thay câu chỉ thị để đảo vật và đích. Chấm cả đích ngôn ngữ và giữ vật. Có thể giới hạn giai đoạn đầu ở gắp hụt/gắp nông nhìn được trong camera đánh giá. Không giả định mômen là đủ để phát hiện trượt tiếp tuyến khi khe ngàm và dòng gần như cố định.

### Gaps
- Chưa rõ hai bố trí có tín hiệu đo tương đồng, phản hồi có tách gắp hụt/gắp nông khỏi gắp tốt, hay lỗi có xuất hiện đủ thường xuyên. Thu pilot trên giá bàn và xem chậm video trước khi đầu tư huấn luyện.

## Bằng chứng nào đủ thuyết phục?

### Takeaway
So sánh cùng mô hình nền, thiết bị và điều kiện thử. Bằng chứng quan trọng nhất là tỷ lệ hoàn thành đúng nhiệm vụ trên robot, cùng tỷ lệ yêu cầu gắp lại sai ở những lần vốn nắm chắc.

### Cited Findings
- UMI báo cáo ảnh hưởng của bù trễ khi thực thi. ProbeAct cung cấp cơ sở cho đối chứng máy trạng thái dựa vào kẹp và động học. [UMI](https://umi-gripper.github.io/) · [ProbeAct](https://arxiv.org/abs/2606.09740)

### Inferences
- So với (1) VLA cơ sở, (2) cùng VLA + luật dựa vào sai số độ mở/telemetry với ngưỡng chỉnh trên tập phát triển, (3) cùng VLA + head và cửa sổ thời gian cố định có cùng tín hiệu, số tham số, nhãn và ngân sách huấn luyện, (4) phương pháp căn sự kiện. Nêu khi baseline chỉ lấy cảm hứng từ MIM-VLA/ProbeAct. Đối chứng ACT hữu ích cho câu hỏi cần VLA đến đâu, nhưng phải được cung cấp task ID hoặc đích tương đương trong thử nghiệm đa nhiệm.
- Che kênh động cơ, bỏ căn thời gian hoặc thay bằng tín hiệu trễ có kiểm soát. Chia theo vật, ngày, người trình diễn nếu đủ người, giữ nguyên episode nguyên vẹn. Trộn thứ tự phương pháp, tái tạo cùng bộ tư thế ban đầu cả trường hợp nắm tốt và gắp lệch. Dùng mặt đặt thấp, vật nhẹ có lót, chỉ thử robot sau xác nhận và ủy quyền.
- Đăng ký trước primary metric đúng vật vào đúng khay cuối lượt, chấm riêng phát hiện đúng/sai, cứu được trong số ca lỗi, số ca can thiệp sai trên gắp tốt, thời gian, số lần thử và can thiệp người. Ghi mẫu số, hiệu số điểm phần trăm so baseline mạnh nhất và khoảng tin cậy 95% bootstrap theo block vật/ngày nếu đủ block, báo cả từng vật và số seed. Ước lượng cỡ mẫu từ tỷ lệ cặp bất đồng pilot và mức cải thiện có ý nghĩa, tránh dùng nhiều frame làm lượt độc lập.
- Pilot gợi ý 20–30 episode có đối chứng. Nếu telemetry không giúp xác định pha trong mẫu giữ lại hoặc luật đơn giản đạt ngang học máy trên robot thì thu hẹp hoặc bác giả thuyết. Chưa nên đặt ngưỡng sub-mm, N hay tỉ lệ thành công như một kết quả.

### Gaps
- Khi chỉ có kết quả MuJoCo hoặc replay, kết luận phải giới hạn ở các chế độ đó. Chưa có kết quả để dự đoán chấp nhận tại IROS.

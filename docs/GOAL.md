# Dùng Goal và tiếp tục sau gián đoạn

Goal là mục tiêu gắn với cuộc trò chuyện, không thay thế checkpoint trong workspace. Theo [tài liệu OpenAI về Goals](https://developers.openai.com/cookbook/examples/codex/using_goals_in_codex), Goal có thể tiếp tục qua các lượt khi còn hoạt động và còn ngân sách; khi đạt giới hạn, nó có thể dừng. Tài liệu này không bảo đảm tự chạy lại ngay sau khi hạn mức 5 giờ được cấp lại. Không tạo script lặp lại yêu cầu hoặc tìm cách vượt giới hạn.

## Kích hoạt khi sẵn sàng

Mẫu sau dùng trong cuộc trò chuyện này sau khi người dùng quyết định bắt đầu công việc:

```text
/goal Phát triển và kiểm chứng hệ thống điều khiển HAC cho reBot Arm B601-RS trong MuJoCo theo AGENTS.md và docs/WORKFLOW.md. Ưu tiên HAC có bảng luật ngôn ngữ, lượng hóa bằng đại số gia tử và tuning trực tiếp luật. Song song, xây dựng bộ điều khiển góc tạm thời trong MuJoCo để kiểm thử tầng trên qua giao diện chung, rồi kiểm thử lại bằng HAC khi sẵn sàng. Hoàn thành các giai đoạn bằng bằng chứng từ mô hình, kiểm thử và benchmark; cập nhật docs/PROGRESS.md và docs/EXPERIMENTS.md sau mỗi mốc. Tiếp tục công việc độc lập khi có thể; nếu bị chặn, ghi nguyên nhân, bằng chứng và bước tiếp theo. Không coi kết quả mô phỏng là xác nhận trên robot thật.
```

## Quản lý và khôi phục

- `/goal` xem Goal hiện tại; `/goal pause` tạm dừng; `/goal resume` tiếp tục Goal đã tạm dừng; `/goal clear` xóa Goal, theo khả năng của phiên bản Codex đang dùng.
- Sau khi bị giới hạn, kiểm tra trạng thái Goal và hạn mức trong ứng dụng. Khi có thể tiếp tục, mở lại cuộc trò chuyện này và dùng chức năng tiếp tục phù hợp; nếu Goal đang tạm dừng, dùng `/goal resume`. Không khẳng định lệnh đó khôi phục được mọi trạng thái giới hạn ngân sách.
- Nếu phải bắt đầu cuộc trò chuyện mới, yêu cầu agent đọc `AGENTS.md` và `docs/PROGRESS.md`, rồi đối chiếu với trạng thái workspace; Goal cũ gắn với cuộc trò chuyện cũ, không tự trở thành Goal của cuộc trò chuyện mới.
- Checkpoint được cập nhật sau mỗi mốc nhỏ. Khi bị ngắt đột ngột, phần việc sau checkpoint có thể chưa được ghi và phải được kiểm tra lại từ tệp, log và tiến trình.

Đang ở chế độ chỉ lập kế hoạch thì agent chỉ lập kế hoạch; cần chế độ cho phép thực thi để sửa tệp và chạy thử. Workflow này không tự kích hoạt Goal.

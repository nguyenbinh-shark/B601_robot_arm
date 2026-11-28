# Quy tắc làm việc: B601-RS

## Bắt đầu và tiếp tục

1. Đọc `docs/PROGRESS.md`, `docs/WORKFLOW.md` và các kết quả liên quan; kiểm tra trạng thái thực tế của workspace, tiến trình đang chạy và Git nếu có trước khi sửa.
2. Xác định bước nhỏ tiếp theo có thể kiểm chứng; tiếp tục công việc được giao mà không yêu cầu xác nhận cho lựa chọn triển khai thông thường.
3. Sau mỗi mốc có ý nghĩa, kiểm thử phù hợp và cập nhật `docs/PROGRESS.md`. Ghi thí nghiệm vào `docs/EXPERIMENTS.md`, kèm kết quả thất bại và đường dẫn bằng chứng. Không chờ đến sát giới hạn sử dụng.
4. Khi tiếp tục sau gián đoạn, coi checkpoint là điểm bắt đầu, không phải bằng chứng chắc chắn về trạng thái hiện tại: kiểm tra lại tệp, tiến trình, log và kết quả trước khi chạy tiếp. Không chạy trùng một tác vụ đang hoạt động.

## Lệnh và dữ liệu

- Tiền tố mọi lệnh shell bằng `rtk`, kể cả từng lệnh trong chuỗi; chỉ dùng `rtk proxy` khi đầu ra đã lọc không sử dụng được. Tuân thủ chỉ dẫn người dùng và hệ thống có ưu tiên cao hơn.
- Bảo toàn tệp và thay đổi có sẵn của người dùng; không xóa, ghi đè hoặc đặt lại `VLA/` khi không có yêu cầu. Không giả định workspace đã là Git repository.
- Không ghi bí mật, thông tin xác thực hoặc dữ liệu riêng vào checkpoint và log chia sẻ.
- Không tự tạo vòng lặp gửi lại yêu cầu để né quota hoặc giới hạn sử dụng.

## Kỹ thuật và an toàn

- Xây dựng HAC bằng luật ngôn ngữ, định lượng ngữ nghĩa đại số gia tử và nội suy; ưu tiên tối ưu trực tiếp luật với các ràng buộc có tài liệu. Miền vật lý được cố định trước khi tuning luật và vẫn được công bố như các tham số ảnh hưởng kết quả.
- Trong lúc phát triển HAC, xây dựng nhánh điều khiển vị trí tạm thời trong MuJoCo để kiểm thử tầng trên. Phân biệt rõ bộ điều khiển tạm thời với HAC momen; dùng giao diện và quỹ đạo chung để có thể thay thế, không dùng kết quả của nó để chứng minh HAC.
- Kiểm thử và tuning trước trên MuJoCo. Phân biệt dữ liệu đo, thông số từ nguồn, giá trị nhận dạng và giả định; không coi mô phỏng là kiểm chứng robot thật.
- Không điều khiển, cấp lệnh hay thử nghiệm trên robot thật chỉ dựa vào mô phỏng. Phần cứng cần điều kiện an toàn và ủy quyền phù hợp; không giả định cắt momen là trạng thái an toàn cho tay máy.
- Không tuyên bố hiệu năng, ổn định, khả năng chịu tải hoặc thời gian thực khi chưa có bằng chứng kiểm thử tương ứng. Ghi nhận vi phạm và kết quả âm.

## Trạng thái và dừng

- Không đánh dấu hoàn thành khi chỉ mới đạt một phần, hết thời gian hoặc hết quota. Nếu thất bại, lưu bằng chứng, tránh lặp vô hạn và thử hướng khác có cơ sở.
- Khi không thể tiến thêm, ghi nguyên nhân, các cách đã thử, công việc độc lập còn có thể làm và đầu vào cần thiết. Tuân thủ điều khiển Goal của hệ thống; tạm dừng, tiếp tục và giới hạn ngân sách do người dùng hoặc hệ thống quyết định.

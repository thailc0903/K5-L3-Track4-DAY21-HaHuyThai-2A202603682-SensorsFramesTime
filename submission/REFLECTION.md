# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| ChatGPT/Codex | Trợ lý hướng dẫn làm các hàm, hỗ trợ điền mã và sửa lỗi, hướng dẫn chạy lệnh kiểm tra; hỗ trợ viết báo cáo theo khung từ kết quả thực chạy. Tôi chạy lệnh và đối chiếu kết quả. | Chưa ghi nhận gợi ý sai về mã qua các kết quả kiểm tra đã gửi. |

Nếu không dùng AI, ghi "không dùng" trong bảng. Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra.

Tôi chạy check CP1 (6 test), CP3 và check CP4 (5 test), rồi chạy run.py all thấy CP1–CP5 đều ĐẠT. Số liệu sinh ra cho thấy RMS tĩnh giảm từ 13,0264 xuống 0,0549 px; không lấy số của log khác.

## Việc tốn nhiều thời gian nhất

Phần đồng bộ thời gian cần theo dõi nhiều bước nhất: phân biệt t_meas, t_recv và t_rel, rồi nối chuỗi pose đúng thứ tự.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra quy ước trục và timestamp đo thực của từng cảm biến; thử đứng yên, chạy thẳng và quay để tách lỗi calib khỏi lỗi thời gian.

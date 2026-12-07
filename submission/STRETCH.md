# Báo cáo phần làm thêm Day 21

## ST1. Chiếu LiDAR nuScenes lên camera

Không thực hiện do chưa có đủ dữ liệu LiDAR và metadata nuScenes; không đề nghị chấm điểm ST1.

## ST2. Ước lượng độ trễ bằng cross-correlation

**Cách làm:** Fit hướng tường bằng PCA trong mỗi vòng LiDAR, unwrap góc theo chu kỳ π rồi lấy tốc độ quay giữa hai vòng. So với tốc độ quay trung bình cùng khoảng từ odometry; quét độ trễ −50 đến 250 ms, bước 0,25 ms và chọn tương quan chuẩn hóa lớn nhất. Thời gian LiDAR dùng scan_stamp cộng trung bình t_rel của điểm tường. Không dùng camera trong phép ước lượng; chỉ đọc kết quả CP5 sau đó để đối chiếu.

**Kết quả:** τ tương quan = 94,75 ms, CP5 = 84,50 ms, chênh +10,25 ms; hệ số tương quan 0,98908 trên 43 khoảng. Số liệu: `results/stretch_ST2.json`; hình: `results/stretch_ST2.png`. Đây là ước lượng độc lập gần đúng, chưa chính xác bằng CP5; tương quan cao không bảo đảm độ trễ đúng.

**Giải thích và giới hạn:** Đứng yên hoặc chạy thẳng không có tín hiệu quay để căn thời gian. Quay đều cũng chưa đủ vì tốc độ quay gần hằng số; cần đoạn tăng/giảm tốc quay. Vì vậy dùng S3 cùng các đoạn chuyển tiếp lân cận. Tường trong một vòng quét bị méo khi robot quay, làm hướng PCA và thời điểm hiệu dụng có bias; kết quả có thể kém chính xác hơn phương pháp CP5.

## ST3. Độ phủ bàn cờ và sai số tiêu cự

**Cách làm:** Sinh bàn cờ phẳng 9×6 điểm ở 16 pose, so hai cách đặt ở vùng giữa và phủ rộng ảnh. Giữ cùng tiêu cự thật 800 px, nhiễu 0,5 px mỗi trục và chạy 30 seed. Fit đồng thời f, f·k1 và f·k2 bằng bình phương tối thiểu; so RMS tái chiếu và sai số tuyệt đối của f.

**Kết quả:** Trung vị trên 30 seed:

| Cách đặt bàn cờ | RMS tái chiếu (px) | Sai số tuyệt đối f (px) | Condition number |
|---|---:|---:|---:|
| Vùng giữa | 0,70530 | 0,39802 | 39013,73 |
| Phủ rộng | 0,70575 | 0,13611 | 155,37 |

RMS gần như bằng nhau, nhưng sai số f của cách phủ rộng thấp hơn khoảng 2,92 lần. Số liệu: `results/stretch_ST3.json`; hình: `results/stretch_ST3.png`.

**Giải thích và giới hạn:** Khi bàn cờ chỉ ở giữa, r² và r⁴ nhỏ nên khó phân biệt ảnh hưởng của tiêu cự với méo xuyên tâm. RMS trên điểm đã đo có thể thấp nhưng tham số chưa ổn định. Phủ rộng ảnh giúp ràng buộc các tham số tốt hơn. Mô phỏng này giả sử pose bàn cờ và tâm ảnh đã biết; chưa phải bài toán hiệu chuẩn đầy đủ phải ước lượng cả pose.

## Phạm vi thực hiện

Nộp ST2 (+5) và ST3 (+3), tổng mức bonus tối đa 8 điểm, do giảng viên chấm theo kết quả và giải thích. Bỏ qua ST1. Tổng điểm toàn bài sau bonus tối đa 100.

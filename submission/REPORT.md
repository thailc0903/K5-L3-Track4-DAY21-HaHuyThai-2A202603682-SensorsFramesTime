# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Dự đoán do sai góc hoặc vị trí lắp đặt giữa LiDAR và camera; robot đứng yên nên lệch thời gian không gây dịch chuyển. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Dự đoán do lệch timestamp giữa hai cảm biến, khiến ghép số đo tại hai vị trí khác nhau của robot. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến gây sai lệch pixel giảm theo 1/Z; lệch xoay gây sai lệch pixel gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch vị trí do sai thời gian tăng theo vận tốc, xấp xỉ Δx = v·Δt; vận tốc gấp đôi thì độ lệch gấp đôi. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Dự đoán S3, vì quay nhanh làm vị trí cọc trên ảnh thay đổi mạnh khi lệch thời gian, giúp xác định độ trễ rõ hơn. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Dự đoán encoder khi bánh ít trượt; IMU tích phân bị trôi, còn giữ mẫu GNSS cuối không phản ánh quãng đường robot đã đi. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,988 | (3,240362 s; 0,066368 s), (12,307253 s; 0,066145 s) | — |
| LiDAR | 10,000 | Không có | 76,493 |
| odom | 100,000 | Không có | 9,827 |
| GNSS | 10,000 | (11,95 s; 3,10 s) | 2051,914 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 24,953, encoder 0,439, giữ mẫu GNSS cuối 45,000.

Vì sao sai số vị trí của IMU tăng theo t²: Bias gia tốc b tích phân thành sai số vận tốc b·t, rồi thành sai số vị trí ½b·t²; thời gian gấp đôi thì sai số do bias gấp bốn.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 10,790–13,862 px theo u | Sai góc yaw và dịch ngang giữa hai cảm biến. | So du theo 1/Z ở S0: cọc gần Z = 5,680 m lệch 10,790 px; cọc xa Z = 34,699 m lệch 13,859 px. Fit có cả hằng số và thành phần 1/Z (hình fig_cp4_du_vs_Z.png). | θ = 1,0423°, d = −3,5665 cm; RMS tái chiếu trước/sau khi sửa: 13,0264 / 0,0549 px | Quét lưới tinh chỉnh yaw và dịch ngang; giữ nguyên T_B_C. | T_B_L trong results/calib_corrected.json. |
| Khi chạy: lệch 0,12616 m ở S1 khi chưa bù thời gian | Timestamp LiDAR trễ so với thời điểm đo. | Giảm tốc từ 1,5 xuống 0,75 m/s: độ dịch giảm gần một nửa; so cost S0/S3 trong hình fig_cp5_cost.png. | τ = 84,5 ms; độ dịch ở S1/S2 = 0,12616 / 0,06224 m, tỉ số 2,027; sau bù còn −0,000386 / −0,000389 m. | Dùng t_point = scan_stamp − τ + t_rel, nội suy pose và đưa điểm về thời điểm ảnh. | Sửa driver gắn timestamp; dùng t_meas của camera và bước nội suy trong pipeline. |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu chỉ phụ thuộc ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L; nhiều cặp extrinsics cho cùng phép biến đổi tương đối. Vì vậy lab giữ ᴮT_C và chỉ sửa ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. S0 không chuyển động nên gần như không nhạy với τ (RMS 0,810–0,918 px, dao động do nhiễu odom). S2 chạy chậm nên cost thay đổi ít (1,095–1,670 px); S1 nhanh hơn nên nhạy hơn (1,072–20,657 px). S3 quay nhanh nên nhạy nhất (1,412–289,483 px trên lưới thô). Các đường curves.S0–S3 và fig_cp5_cost.png thể hiện khác biệt này.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Log đứng yên với cọc ở nhiều độ sâu giúp tìm θ và d tương đối, nhưng không xác định được τ. Cần thêm chạy thẳng ở hai tốc độ và quay tại chỗ; sau sửa kiểm lại RMS tĩnh, cost thời gian và RMS tường sau deskew.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 76,0 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −8,5 ms. Giải thích kết quả: Calib sai khiến phép tìm τ bù một phần sai lệch hình học; sửa extrinsics trước cho τ = 84,5 ms. Vì vậy phải tách hiệu chuẩn hình học và thời gian.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: nhận [0,45; −0,30], mong đợi [0,10; 0,05]. | Lấy nhầm cx và cy trong K. | Dùng cx = K[0, 2], cy = K[1, 2]. Ảnh vuông có cx = cy sẽ che lỗi này. |
| B2 `frames.chain` | `test_chain_order_b2` sai; ví dụ LiDAR → camera nhận [1; 1,2; 6,6], mong đợi [1; 0,3; 5,7]. | Nhân ma trận ngược thứ tự, thành B @ A thay vì A @ B. | Đổi thành `out = out @ np.asarray(T, float)`. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: nhận [10; 1; −0,5], mong đợi [10; −1; −0,5]. | Sai dấu hệ số đổi x_C sang y_B. | Đổi phần tử hàng 2, cột 1 thành −1 để y_B = −x_C. |
| B4 `timing.camera_time` | `test_camera_time_b4`: nhận [1,03; 2,03] thay vì [1; 2] s, lệch 30 ms. | Ghép theo thời điểm nhận ảnh t_recv thay vì thời điểm đo. | Trả về `cam["t_meas"]`. |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).

1. Phù hợp: sửa θ = 1,0423°, d = −3,5665 cm làm RMS tĩnh giảm từ 13,0264 xuống 0,0549 px.
2. Phù hợp: bù τ = 84,5 ms làm độ dịch S1 giảm từ 0,12616 xuống −0,000386 m.
3. Phù hợp với mô hình gần đúng: fit du = 14,5274 − 21,4922/Z có cả lệch xoay và tịnh tiến; hai thành phần trái dấu nên tổng du tăng theo Z trên log này.
4. Phù hợp: tỉ số độ dịch S1/S2 là 2,027, gần tỉ số vận tốc 2.
5. Phù hợp: cost S3 biến thiên 1,412–289,483 px, mạnh hơn S0 và S2 trên lưới thô.
6. Phù hợp: encoder sai 0,439 m, thấp hơn IMU 24,953 m và giữ GNSS cuối 45,000 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,14228 / 0,01650 m (`results/cp5_deskew.json`, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: Bù méo do robot chuyển động trong một vòng quét bằng cách đưa các điểm về cùng mốc pose; không tự sửa extrinsics, timestamp sai, nhiễu đo hay chuyển động riêng của vật.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? Cọc đứng yên, nhãn LiDAR có sẵn, camera không méo và odometry được coi là chuẩn. Robot thật có vật chuyển động, ghép nhầm, méo ảnh, trượt bánh và độ trễ biến thiên; vì vậy các mức RMS thấp ở đây chưa bảo đảm độ chính xác tương tự ngoài thực tế.

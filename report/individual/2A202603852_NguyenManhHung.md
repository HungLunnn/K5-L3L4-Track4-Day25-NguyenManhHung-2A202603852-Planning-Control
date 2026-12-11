# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên **Nguyễn Mạnh Hùng**
- MSSV **2A202603852**
- [Repo cấu hình trong bản làm việc](https://github.com/HungLunnn/K5-L3L4-Track4-Day25-NguyenManhHung-2A202603852-Planning-Control)
- [Số liệu gốc](../../src/av/results.json) · [Nhật ký chạy](../../src/av/results/runs.csv)

## 0. Dự đoán so với kết quả

| TN | Dự đoán ghi trước khi chạy | Kết quả đo | Đối chiếu và giải thích |
|---|---|---|---|
| C | Tôi dự đoán 2/3 bãi đỗ sẽ tới đích mà không va chạm ở tốc độ đặt 1,5 m/s, vì cung bo mặc định 3 m chặt hơn bán kính quay ở góc lái tối đa, dễ làm xe cắt lệch tại lối hẹp. | 3/3 bãi tới đích và không va chạm, độ cong đo lớn nhất 0,310 m⁻¹ ở tốc độ đặt 1,5 m/s. | Sai về số bãi. Thử cung rộng hơn khi có chỗ và kiểm tra lượt bám giúp tìm được đường chạy được cho cả 3 bãi. |
| A | Tôi dự đoán Stanley mất khả năng hoàn thành trước pure pursuit ở tốc độ đặt 30 m/s và trễ 0,3 s, vì quãng xe đi trong lúc chờ lệnh vượt khoảng từ tâm xe đến trục trước, làm phản hồi theo sai số cũ. | Ở tốc độ đặt 23 và 30 m/s, Stanley rời đường ở trễ 0,2 s. Pure pursuit hoàn thành ở 0,2 s và rời đường ở 0,3 s. | Đúng thứ tự, sai mốc trễ. Stanley phản hồi theo sai số trục trước và góc hướng đã cũ. |
| B | Tôi dự đoán bộ tham số chọn ở trễ 0,1 s vẫn hoàn thành ít nhất 3/4 seed eval ở tốc độ đặt 23 m/s và trễ 0,2 s, nhưng CTE rms trung vị tăng, vì phản hồi sai số ngang và phản ứng với xe cắt làn đều đến muộn hơn. | Ở tốc độ đặt 23 m/s, hoàn thành 4/4 và 0/4 ở trễ 0,1 và 0,2 s. CTE rms trung vị 0,247 → 0,967 m. | Đúng một phần. CTE rms trung vị tăng khi phản hồi tới muộn hơn. |

## 1. Động học và đỗ xe (TN C)

Trong mô hình xe đạp, bước Euler dùng tốc độ cũ để cập nhật vị trí và góc hướng, rồi kẹp tốc độ mới từ 0 trở lên. Bán kính quỹ đạo trục sau ở góc lái tối đa là `R = 2,8 / tan(0,55) = 4,567 m`. Độ cong tương ứng là `1 / R = 0,219 m⁻¹`. Cung fillet mặc định 3 m có độ cong 0,333 m⁻¹, dưới ngưỡng 0,40 m⁻¹ của bộ kiểm bãi nhưng vượt độ cong xe có thể duy trì ở trục sau. Vì vậy bộ lập kế hoạch thử bán kính 4,567 m trước và kiểm tra xe có thể chạy qua đường đã bo bằng bộ bám pure pursuit có sẵn.

| Seed | Đường hợp lệ | Độ cong lớn nhất (m⁻¹) | Độ dài (m) | Tới đích | Va chạm |
|---|---|---|---|---|---|
| 16024290054610729686 | Có | 0,220 | 41,03 | Có | Không |
| 4782314363666421810 | Có | 0,310 | 44,39 | Có | Không |
| 15215736632442018127 | Có | 0,220 | 39,94 | Có | Không |

Ở tốc độ đặt 1,5 m/s, cả ba đường hợp lệ và cả ba lượt bám tới đích. Seed `4782314363666421810` có đường dài 44,39 m và độ cong đỉnh 0,310 m⁻¹, lớn nhất trong ba bãi. Độ cong này được đo từ các dây cung 1 m của đường tham chiếu. Lượt bám thực tế ở bãi đó có CTE cực đại 0,779 m.

## 2. Trễ actuator (TN A)

Mỗi ô ghi hoàn thành / CTE rms (m). Đường trống, seed tuning `14747628105315341615`. Tốc độ trong bảng là tốc độ đặt.

| Luật lái | Tốc độ đặt (m/s) | 0 s | 0,1 s | 0,2 s | 0,3 s |
|---|---|---|---|---|---|
| Pure Pursuit | 15 | Có / 0,015 | Có / 0,015 | Có / 0,015 | Không / 0,376 |
| Pure Pursuit | 23 | Có / 0,023 | Có / 0,023 | Có / 0,023 | Không / 0,443 |
| Pure Pursuit | 30 | Có / 0,028 | Có / 0,027 | Có / 0,027 | Không / 0,512 |
| Stanley | 15 | Có / 0,056 | Có / 0,056 | Có / 0,056 | Không / 0,361 |
| Stanley | 23 | Có / 0,080 | Có / 0,080 | Không / 0,326 | Không / 0,325 |
| Stanley | 30 | Có / 0,094 | Có / 0,094 | Không / 0,355 | Không / 0,332 |

Ở tốc độ đặt 23 và 30 m/s, Stanley rời đường ngay ở trễ 0,2 s, còn pure pursuit rời đường ở 0,3 s. Ở 15 m/s, cả hai cùng rời đường ở 0,3 s. CTE rms của các lượt rời đường chỉ tính đến khi dừng, nên khi xếp hạng cần xét `completed` trước.

Ở 23 m/s và trễ 0,2 s, xe đi khoảng `v × τ = 23 × 0,2 = 4,6 m` trong 4 bước FIFO. Pure pursuit nhìn trước `max(4, 0,5 × 23) = 11,5 m`. Quãng đi trong lúc chờ lệnh bằng 40% khoảng này. Stanley lấy sai số tại trục trước, cách tâm xe 1,4 m. Quãng 4,6 m gấp khoảng 3,3 lần khoảng đó. Lệnh Stanley kết hợp sai số ngang với sai số góc hướng. Trễ làm cả hai thành phần phản hồi muộn. Khi xe đã qua điểm cần chỉnh, lệnh cũ có thể làm xe chỉnh quá và dao động. Khoảng nhìn trước cho thêm dự báo hình học cho pure pursuit trong cấu hình này. Ở mức trễ 0,3 s, cả hai luật đều rời đường ở tốc độ đặt 23 m/s.

Tại 23 m/s và trễ 0,1 s, pure pursuit có `jerk_max` 36,150 m/s³ nhưng `jerk_max_settled` 1,177 m/s³. Chỉ số sau bỏ giây đầu, khi FIFO rỗng rồi cấp lệnh đầu tiên như một bước nhảy. Ở cùng tốc độ và độ trễ, Stanley có `jerk_max_settled` 1,258 m/s³. Phần trễ được thêm qua `av_lab/delay.py` ngoài AV-SIM.

## 3. Controller cao tốc (TN B)

Ở tốc độ đặt 23 m/s và trễ 0,1 s, lưới tuning chọn `k_lat = 2,5` và `k_soft = 1,0`. Cặp này hoàn thành 4/4 seed và có CTE rms trung vị 0,247 m trên các lượt hoàn thành. Lệnh `tune` xếp theo số lượt hỏng tăng dần, rồi CTE rms trung vị tăng dần và tiến độ trung bình giảm dần. Lệnh `eval` dùng cặp đó cho cả bốn mức trễ.

Controller dùng đa thức bậc 5 cho dịch chuyển ngang. Với đổi làn từ trạng thái nghỉ ngang, `min_duration` lấy giá trị lớn hơn giữa `sqrt(10|D|/(sqrt(3)·a_max))` và `cbrt(60|D|/j_max)`. Lựa chọn này thỏa cả hai cận, trong đó ít nhất một cận đạt đúng giới hạn khi `D ≠ 0`. Vòng PI của TN A chống bão hòa bằng cách kẹp tích phân vào `[-i_limit, i_limit]` trước khi tính và kẹp lệnh tốc độ.

### Chất lượng trên bốn seed eval ở trễ 0 s

| Chỉ số | Kết quả | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms (m) | 0,248 | ≤ 0,30 | Có |
| `jerk_max_settled` (m/s³) | 6,101 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất (m/s²) | 1,023 | ≤ 3,0 | Có |
| Thời gian tới đích (s) | 51,600 | — | — |

### So sánh theo độ trễ ở tốc độ đặt 23 m/s

Tiến độ, CTE rms và jerk là trung vị của bốn lượt eval ở từng mức trễ.

| Trễ (s) | Hoàn thành | Tiến độ (%) | CTE rms (m) | `jerk_max_settled` (m/s³) |
|---|---|---|---|---|
| 0,0 | 4/4 | 100,00 | 0,248 | 6,101 |
| 0,1 | 4/4 | 100,00 | 0,247 | 6,153 |
| 0,2 | 0/4 | 7,61 | 0,967 | 495,873 |
| 0,3 | 0/4 | 5,48 | 0,977 | 503,510 |

Ở tốc độ đặt 23 m/s, cả bốn lượt eval rời đường ở trễ 0,2 và 0,3 s. Tiến độ trung vị giảm từ 100% ở 0,1 s xuống 7,61% ở 0,2 s và 5,48% ở 0,3 s. Với quãng đi danh định 4,6 m và 6,9 m trong khoảng chờ lệnh, hiệu chỉnh góc hướng và CTE của Stanley có thể đến sau khi xe đã vượt qua quỹ đạo tham chiếu. Jerk trung vị tăng từ 6,153 m/s³ ở 0,1 s lên 495,873 m/s³ ở 0,2 s, phù hợp với dao động lái lớn. Lý do dừng ghi nhận là rời đường ở cả tám lượt trễ cao.

Lượt `park` thứ hai tái tạo mã băm sau khi bỏ khoảng trắng cuối dòng trong `solution.py`. Thuật toán và dự đoán giữ nguyên, và cả hai lượt được lưu trong `runs.csv`.

## 4. Giới hạn

1. Chỉ đo trong AV-SIM với mô hình xe đạp và trễ FIFO cố định theo bước 0,05 s. Độ bám lốp, sai số phần cứng và trễ thay đổi theo thời gian chưa được đo.
2. TN A dùng một seed đường trống và ba tốc độ đặt 15, 23, 30 m/s. Các mốc rời đường chỉ được phân giải theo lưới trễ cách nhau 0,1 s của bài.
3. TN B dùng bốn seed eval ở tốc độ đặt 23 m/s. CTE là sai số tới tâm làn gần nhất, vì vậy sai số khi đổi làn có thể tăng dù xe bám ổn quỹ đạo chuyển làn. Tỉ lệ hoàn thành trên bốn seed cũng chưa cho biết tần suất lỗi trên các cấu hình giao thông khác.

**Diffusion planner.** TN A dùng cùng đường tham chiếu và luật bám ở từng ô đo. Nếu diffusion planner sinh đúng đường đó, với controller, tốc độ và FIFO giữ nguyên, cơ chế trễ và kết quả không đổi. Nếu quỹ đạo mới trơn hơn hoặc có độ cong khác, sai số có thể đổi vì tín hiệu tham chiếu đã đổi. Quỹ đạo vẫn cần controller bám và phải được kiểm tra các ràng buộc động học trước khi dùng.

## 5. Bonus

### MPC có và không bù trễ

So sánh trên cùng seed đường trống ở tốc độ đặt 23 m/s. Mỗi ô ghi hoàn thành / CTE rms (m) / `jerk_max_settled` (m/s³).

| Trễ (s) | Pure pursuit | Stanley | MPC | MPC bù trễ |
|---|---|---|---|---|
| 0,1 | Có / 0,023 / 1,18 | Có / 0,080 / 1,26 | Có / 0,014 / 7,20 | Có / 0,018 / 9,44 |
| 0,2 | Có / 0,023 / 1,26 | Không / 0,326 / 450,12 | Không / 0,341 / 241,40 | Có / 0,022 / 10,68 |
| 0,3 | Không / 0,443 / 302,71 | Không / 0,325 / 361,53 | Không / 0,361 / 233,37 | Có / 0,027 / 12,03 |

Ở 23 m/s và 0,2 s, MPC không bù trễ rời đường còn MPC bù trễ hoàn thành với CTE rms 0,022 m. Pure pursuit cũng hoàn thành ở 0,023 m, với jerk đã ổn định 1,26 m/s³ so với 10,68 m/s³ của MPC bù trễ. Ở 23 m/s và 0,3 s, chỉ MPC bù trễ hoàn thành trong bốn phương án. Bản bù trễ dự báo sai số qua các lệnh đã gửi trong FIFO rồi giải MPC ở trạng thái dự báo.

### Safety filter

Ở tốc độ đặt 23 m/s, mỗi ô có dạng controller gốc → controller có filter. CTE rms và jerk là trung vị của bốn seed, còn khoảng cách nhỏ nhất là giá trị thấp nhất trong bốn lượt của mỗi cấu hình.

| Trễ (s) | Hoàn thành | CTE rms (m) | `jerk_max_settled` (m/s³) | Khoảng cách nhỏ nhất (m) |
|---|---|---|---|---|
| 0,0 | 4/4 → 4/4 | 0,248 → 0,248 | 6,101 → 81,435 | 1,500 → 1,500 |
| 0,1 | 4/4 → 4/4 | 0,247 → 0,247 | 6,153 → 81,349 | 1,500 → 1,500 |
| 0,2 | 0/4 → 4/4 | 0,967 → 0,265 | 495,873 → 42,963 | 14,624 → 1,348 |
| 0,3 | 0/4 → 4/4 | 0,977 → 0,409 | 503,510 → 97,716 | 15,570 → 1,002 |

Ở 23 m/s và trễ 0,2 s, filter đưa số lượt hoàn thành từ 0/4 lên 4/4. Trung vị CTE rms giảm từ 0,967 xuống 0,265 m và jerk giảm từ 495,873 xuống 42,963 m/s³. Bốn lượt gốc đều rời đường sớm, nên khoảng cách tối thiểu của hai nhóm được đo trên các quãng chạy khác nhau. Ở cùng tốc độ và trễ 0 s, cả hai nhóm hoàn thành 4/4, nhưng jerk tăng từ 6,101 lên 81,435 m/s³ khi thêm filter. Filter phanh theo ngưỡng TTC và có thể đổi lệnh phanh đột ngột sau vòng giới hạn jerk của ACC. Ở trễ 0,3 s với filter, gia tốc ngang đỉnh trung vị là 3,321 m/s² dù góc lái được kẹp theo ngưỡng danh định 3 m/s². Bộ lọc kẹp theo tốc độ lúc phát lệnh, còn FIFO làm lệnh được áp dụng ở trạng thái khác.

### Biểu đồ

![CTE rms theo trễ, vẽ từ delay_sweep.csv](../../src/av/figures/delay_cte.png)

Chạy lại biểu đồ bằng `python src/av/figures/plot.py` từ gốc repo với Python có Matplotlib.

## Ghi nhận hỗ trợ

Dùng Codex để đọc đề, đề xuất và triển khai lời giải, soạn dự đoán trước khi chạy, kiểm thử, tổng hợp số liệu và soạn báo cáo. Công thức và giao diện dựa trên đề AV, docstring của starter và phần đọc bắt buộc về diffusion planner trong `docs/READING.md`. Môi trường kiểm dùng Python 3.12.16 và NumPy 2.5.5 từ bộ gói cục bộ.

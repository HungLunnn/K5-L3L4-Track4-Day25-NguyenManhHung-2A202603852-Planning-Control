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

Dùng Codex để đọc đề, đề xuất và triển khai lời giải, soạn dự đoán trước khi chạy, kiểm thử, tổng hợp số liệu và soạn báo cáo. Công thức và giao diện dựa trên đề AV, docstring của starter và phần đọc bắt buộc về diffusion planner trong `docs/READING.md`. Môi trường kiểm hai nhánh dùng Python 3.12.16 và NumPy 2.5.5 từ bộ gói cục bộ.

# Nhánh phụ

## Robot · Nguyễn Mạnh Hùng · 2A202603852

[Số liệu gốc](../../src/robot/results.json) · [Ma trận A](../../src/robot/results/matrix.csv) · [Bản đồ pha B](../../src/robot/results/phase.csv) · [Quét nhiễu](../../src/robot/results/noise.csv) · [Nhật ký chạy](../../src/robot/results/runs.csv)

### 0. Dự đoán so với kết quả

| TN | Dự đoán ghi trước khi chạy | Kết quả đo | Đối chiếu |
|---|---|---|---|
| A | Ở v_ref 0,6 m/s, tôi dự đoán A* + làm mượt với khoảng nhìn trước 0,3 m có nhiều lượt tới đích nhất trên 5 seed tuning và nhanh nhất nếu hòa. Shortcut bỏ các đoạn gấp khúc của lưới, còn khoảng nhìn ngắn hạn chế cắt góc khi đường áp sát vật cản. Với l_d 1,0 m tôi dự đoán có nhiều va chạm hơn. | Cả bốn planner đạt 5/5 ở 0,3 m. A* làm mượt có thời gian tới đích trung bình thấp nhất trong bốn cấu hình đó, 12,74 s. A* làm mượt va chạm 2/5 ở 1,0 m và 0/5 ở 0,3 m, cùng tốc độ đặt 0,6 m/s. | Đúng về cấu hình được chọn và xu hướng va chạm. Dự đoán cơ chế phù hợp với khoảng hở và CTE đo được ở mục 2. |
| B | Ở v_ref 0,6 m/s khi bám tâm hành lang, tôi dự đoán ô W 0,6 m và l_d 1,0 m có ít lượt tới đích hơn ô W 1,2 m và l_d 1,0 m. Bề rộng lớn cho robot bán kính 0,2 m thêm chỗ để cắt góc, nên ngưỡng l_d còn đạt 5/5 lượt tới đích sẽ tăng theo W. | Ở khoảng nhìn 1,0 m, tốc độ đặt 0,6 m/s, số lượt tới đích là 0/5 tại W = 0,6 m và 5/5 tại W = 1,2 m. Ngưỡng 5/5 tăng từng bước 0,2 m theo lưới đã quét. | Đúng trên lưới và năm seed tuning. Bề rộng tăng 0,6 m cho tâm robot thêm 0,3 m khoảng hở theo phương ngang tính từ tâm hành lang. |

### 1. Tay máy và lưới chiếm chỗ

- `arm` có 117/200 điểm với tới được, đúng 117 điểm lọc theo vành khuyên `0,1 ≤ r ≤ 0,7 m` với hai khâu dài 0,4 m và 0,3 m. Sai số FK lớn nhất của hai nhánh IK là 3,775 × 10⁻¹⁶ m.
- Với đích (0,5 m, 0,2 m), luật cos cho `cos(q₂) = (0,5² + 0,2² − 0,4² − 0,3²)/(2 × 0,4 × 0,3) = 1/6`. Thế `q₂ = ±acos(1/6)` vào `q₁ = atan2(y,x) − atan2(l₂sin(q₂), l₁ + l₂cos(q₂))` cho hai nghiệm (0,962026, −1,403348) rad và (−0,201013, 1,403348) rad.
- Bán kính làm phồng 0,25 m trên lưới 0,05 m là 5 ô. Với một điểm xa biên, đếm cặp số nguyên `i² + j² ≤ 25` được `11 + 2 × (9 + 9 + 9 + 7 + 1) = 81` ô, gồm cả ô gốc.

### 2. Planner × controller (TN A)

Tốc độ đặt 0,6 m/s trên năm seed tuning. Mỗi ô theo khoảng nhìn ghi **tới đích / va chạm** trên 5 lượt, tiếp theo là thời gian trung bình của các lượt tới đích. Hai cột cuối là trung vị qua năm seed.

| Planner | Khoảng nhìn 0,3 m | Khoảng nhìn 0,6 m | Khoảng nhìn 1,0 m | Lập kế hoạch (ms) | Độ cong đỉnh (m⁻¹) |
|---|---|---|---|---:|---:|
| A* | 5 / 0 · 13,29 s | 4 / 1 · 12,99 s | 2 / 3 · 13,40 s | 19,50 | 12,83 |
| A* + làm mượt | 5 / 0 · 12,74 s | 4 / 1 · 12,55 s | 3 / 2 · 13,67 s | 36,37 | 9,46 |
| RRT* | 5 / 0 · 12,81 s | 4 / 1 · 12,58 s | 4 / 1 · 13,73 s | 408,35 | 10,35 |
| RRT* + làm mượt | 5 / 0 · 12,76 s | 4 / 1 · 12,55 s | 4 / 1 · 13,70 s | 477,42 | 11,07 |

Quy tắc `choose` chọn A* làm mượt tại 0,3 m theo số lần tới đích trước, rồi thời gian tới đích trung bình. Chỉ cấu hình đó chạy trên năm seed eval. Kết quả ở 0,6 m/s là **5/5 tới đích**, thời gian trung bình **11,26 s**, CTE rms trung vị **0,032 m** và khoảng hở nhỏ nhất **0,049 m**.

Trên năm phòng tuning ở 0,6 m/s và khoảng nhìn 0,3 m, A* và RRT* chưa làm mượt có thời gian lập kế hoạch trung vị 19,50 ms và 408,35 ms, chênh khoảng 20,9 lần. A* mở trung vị 1.952 ô, còn RRT* giữ trung vị 1.007 nút sau 1.500 vòng lấy mẫu. RRT* kiểm tra nhiều đoạn cho mỗi lần chọn cha và nối lại nên chi phí mỗi nút có thể cao hơn. Hai bộ đếm phản ánh hai loại công việc.

Ví dụ trên seed tuning `7164301297139069962`, A* có biên làm phồng 0,25 m và đường tham chiếu có độ cong đỉnh 12,83 m⁻¹. Với cùng đường và tốc độ đặt 0,6 m/s, tăng khoảng nhìn từ 0,3 lên 1,0 m làm CTE cực đại tăng từ 0,093 lên 0,413 m và khoảng hở nhỏ nhất giảm từ 0,067 xuống −0,005 m. Mức dịch chuyển ngang cực đại tăng 0,320 m, lớn hơn phần biên làm phồng danh định `0,25 − 0,20 = 0,05 m`. CTE đo tới đường chứ không có dấu theo hướng vào vật cản. Khoảng hở âm và trạng thái va chạm ở 1,0 m là bằng chứng robot đã ăn vào biên. Cơ chế phù hợp là pure pursuit hướng qua bên trong các đoạn cua của đường A*.

### 3. Khoảng nhìn trước × bề rộng hành lang (TN B)

Năm seed tuning, đường tham chiếu là tâm hành lang, tốc độ đặt 0,6 m/s. Các ô ghi số lượt tới đích trên 5. Cột eval dùng khoảng nhìn chọn từ tuning và ghi thêm thời gian trung bình của các lượt tới đích.

| W (m) \ khoảng nhìn (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | Chọn (m) | Eval |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 · 19,44 s |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 · 19,23 s |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 · 19,12 s |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 | 5/5 · 18,95 s |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 · 18,83 s |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 · 18,83 s |

**Ranh giới quan sát.** Với tốc độ đặt 0,6 m/s, điều kiện đạt 5/5 trên lưới tuning bám tâm xấp xỉ `l_d ≲ W − 0,20 m`. Chẳng hạn W = 1,0 m đạt 5/5 tại 0,8 m và 1/5 tại 1,0 m. W = 1,4 m đạt 5/5 tại 1,2 m và 4/5 tại 1,4 m. Hàng W = 1,6 m chạm mép quét ở 1,4 m, nên chưa đo được nơi bắt đầu mất lượt.

**Giải thích hình học.** Ở một góc đổi hướng `θ`, xét robot và đích cách đỉnh góc bằng nhau trên hai nhánh, với dây cung nối chúng dài `L ≈ l_d`. Trung điểm dây cung lệch tâm hành lang `L sin(θ/2)/2`. Cung tròn lý tưởng của pure pursuit tiếp tuyến với hai nhánh có độ lệch ở trung điểm `L tan(θ/4)/2`. Ở W = 0,8 m, sau khi trừ bán kính robot 0,2 m, tâm robot được lệch tối đa `0,8/2 − 0,2 = 0,20 m`. Với góc 110° và L = 0,8 m, độ lệch theo dây là 0,328 m, còn theo cung là 0,208 m. Với L = 0,6 m, độ lệch theo cung còn 0,156 m. Năm lượt tuning ở W = 0,8 m khớp chiều dự đoán này, 5/5 tại 0,6 m và 0/5 tại 0,8 m ở tốc độ đặt 0,6 m/s. Cung đối xứng là phép tính cục bộ. Bộ điều khiển thực chọn lại đích sau mỗi 0,05 s, còn tốc độ quay thay đổi có giới hạn.

**Cách kiểm tra ngoại lệ.** Góc gắt hơn có thể khiến cùng W và khoảng nhìn mất lượt vì `tan(θ/4)` tăng theo θ. Có thể dựng lại hành lang với cùng seed và chiều dài mỗi đoạn, lần lượt cố định góc ở 60° và 110° bằng `corridor_world(turn_deg=...)`. Quét lưới W × khoảng nhìn với `navigate` ở 0,6 m/s rồi so ngưỡng 5/5 và khoảng hở nhỏ nhất giữa hai nhóm.

**Vì sao cấu hình được chọn dịch chuyển.** Từ W = 0,6 đến 1,4 m, khoảng nhìn được chọn tăng từ 0,4 lên 1,2 m. Ở W = 1,2 m và tốc độ đặt 0,6 m/s, 1,0 m và 0,8 m đều đạt 5/5 trên tuning, nhưng 1,0 m có thời gian đến đích trung bình 18,36 s so với 18,59 s. Tại W = 1,6 m, 1,2 m và 1,4 m đều đạt 5/5, nhưng thời gian tương ứng là 18,27 s và 18,37 s nên `choose` giữ 1,2 m.

### 4. Giới hạn

1. Đây là mô phỏng NumPy 2D với robot tròn, tích phân unicycle ở 20 Hz và giới hạn tốc độ/gia tốc lệnh. LiDAR mô phỏng quét 2D và chưa có phản xạ nhiều lần. Kết quả áp dụng cho mô phỏng này.
2. Ma trận TN A dùng năm phòng tuning và năm phòng eval. Thời gian lập kế hoạch phản ánh phần cứng và môi trường Python dùng để chạy, còn số ô/nút và kết quả bám đường được tái lập bằng seed.
3. TN B chỉ quét sáu bề rộng từ 0,6 m đến 1,6 m, bảy khoảng nhìn từ 0,2 m đến 1,4 m và tốc độ đặt cố định 0,6 m/s. Bề rộng đều và bốn góc đổi hướng nằm trong 60°–110°. Độ phân giải của ranh giới quan sát theo khoảng nhìn là 0,2 m.

**Diffusion planner.** Trong TN A, quỹ đạo diffusion có khoảng hở hoặc độ cong khác sẽ làm đổi sai số bám và kết quả va chạm của pure pursuit. Trong TN B, khi quỹ đạo tham chiếu vẫn là tâm hành lang thì bộ sinh quỹ đạo cho TN A không ảnh hưởng đến phép đo. Nếu đưa quỹ đạo diffusion vào TN B, cần đo lại ranh giới và kiểm khoảng hở, độ cong cùng giới hạn điều khiển trên đường mới.

### 5. Bonus Robot

**Tự dựng bản đồ LiDAR.** Robot bắt đầu với lưới trống, cộng điểm cuối của các tia có phản hồi, làm phồng 0,25 m rồi lập lại đường bằng A* mỗi giây. Trên cùng năm phòng tuning, khoảng nhìn 0,6 m và tốc độ đặt 0,6 m/s, A* trên bản đồ có sẵn đạt 4/5 ở TN A. Với bản đồ LiDAR, tỉ lệ tới đích là 3/5, 4/5, 4/5 và 3/5 ứng với độ lệch chuẩn nhiễu 0,00, 0,02, 0,05 và 0,10 m. Các mức 0,02 và 0,05 m bằng mốc TN A trên mẫu này.

Seed `7164301297139069962` ở nhiễu 0,00 m có `status = collision` sau 6,20 s, 7 lần lập kế hoạch, 324 ô hit và khoảng hở nhỏ nhất −0,002086 m. A* với bản đồ có sẵn trên cùng seed, khoảng nhìn 0,6 m và tốc độ đặt 0,6 m/s tới đích với khoảng hở nhỏ nhất 0,015 m. Giả thuyết là vùng bị che khuất giữa hai lần quét hoặc cách lượng tử hóa điểm LiDAR làm đường mới áp sát vật cản. Pure pursuit có thể cắt vào khoảng hở còn lại. `map_hits` đếm số ô có phản hồi tích lũy và không đo độ đúng của bản đồ.

**Đổi đường tham chiếu sang A*.** Ở tốc độ đặt 0,6 m/s, ngưỡng khoảng nhìn lớn nhất đạt 5/5 tuning trên đường tâm là 0,4 / 0,6 / 0,8 / 1,0 / 1,2 / 1,4 m theo thứ tự bề rộng tăng dần. Với đường A*, dãy đó là 0,2 / 0,2 / 0,2 / 0,2 / 0,2 / 0,4 m. Ví dụ ở W = 1,2 m, tại khoảng nhìn 1,0 m, đường tâm đạt 5/5 và đường A* đạt 0/5. A* tối thiểu hóa chiều dài trên lưới đã làm phồng và có thể chạy sát mép trong của góc. Khi đó quỹ đạo bám có ít khoảng hở để cắt góc hơn.

![Số lượt tới đích theo bề rộng và khoảng nhìn, với đường tâm và đường A*](../../src/robot/figures/phase_success.png)

Tạo biểu đồ từ CSV bằng `python src/robot/figures/plot.py` với Matplotlib.

### So sánh hai nhánh

**AV**, trên bốn seed eval với controller cao tốc ở tốc độ đặt 23 m/s, CTE rms trung vị tăng từ 0,247 m ở trễ 0,1 s lên 0,967 m ở trễ 0,2 s, cùng lúc số lượt hoàn thành giảm từ 4/4 xuống 0/4. **Robot**, khi bám tâm hành lang tại W = 1,2 m và tốc độ đặt 0,6 m/s, CTE rms trung vị trên năm seed tuning tăng từ 0,089 m ở khoảng nhìn 0,8 m lên 0,126 m ở 1,0 m, với 5/5 lượt tới đích ở cả hai ô. Tại cùng khoảng nhìn 1,0 m và tốc độ, thu W từ 1,2 m xuống 1,0 m làm số lượt tới đích giảm từ 5/5 xuống 1/5. CTE rms trung vị của ô hẹp là 0,116 m và gồm cả lượt dừng sớm, nên cần đọc cùng tỉ lệ tới đích. Trong hai thiết lập này, trễ AV giữ lệnh cũ khi xe tiếp tục tiến, còn khoảng nhìn dài của Robot nhắm qua góc sớm và bề rộng hành lang quyết định biên độ lệch tâm chấp nhận được.

### Ghi nhận hỗ trợ nhánh Robot

Dùng Codex để triển khai các TODO và bonus, ghi dự đoán trước khi chạy, chạy bộ kiểm, vẽ biểu đồ từ CSV và soạn báo cáo từ kết quả tái lập. Dùng docstring của starter, quy tắc của đề và phần đọc diffusion planner trong `docs/READING.md`.

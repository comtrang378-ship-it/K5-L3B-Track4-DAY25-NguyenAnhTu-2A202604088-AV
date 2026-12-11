# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- **Họ tên:** Nguyễn Anh Tú
- **MSSV:** 2A202604088
- **Repo:** https://github.com/comtrang378-ship-it/K5-L3B-Track4-DAY25-NguyenAnhTu-2A202604088-AV
- **Python:** 3.12.10
- **NumPy:** 2.5.5

> Tất cả kết quả dưới đây là mô phỏng trên AV-SIM, không phải thử nghiệm trên xe thật. Số liệu lấy từ `src/av/results.json` và các CSV tương ứng; lượt sweep-delay được dùng là attempt 2, parking attempt 1, tune attempt 1 và eval attempt 1. Các kết quả hiện khớp với `solution.py` (solution SHA `0dc45bed46d2`).

## 0. Dự đoán và kết quả

| TN | Dự đoán trước khi chạy | Kết quả đo | Đánh giá | Vì sao |
|---|---|---|---|---|
| C | Margin lớn hơn an toàn hơn nhưng dễ không tìm được đường. | 2/3 seed có đường hợp lệ và follower tới đích, không va chạm. Seed `3236102278635734263` có đường không hợp lệ và follower va chạm. Độ cong lớn nhất ghi nhận là `0.334465 1/m`. | Đúng một phần. | Hai seed đầu chạy thành công; seed thứ ba cho thấy tăng margin không đảm bảo đường sau rút gọn và bo góc vẫn bám được. |
| A | Stanley ổn định hơn Pure Pursuit ở trễ cao; hỏng trước ở 30 m/s, trễ 0,3 s. | Pure Pursuit hoàn thành đến trễ 0,2 s ở cả 15/23/30 m/s và hỏng ở 0,3 s. Stanley hoàn thành đến 0,2 s ở 15 m/s, nhưng hỏng từ 0,2 s ở 23 và 30 m/s; ở 0,3 s cả ba mức tốc độ đều hỏng. | Đúng một phần. | Stanley có CTE thấp hơn Pure Pursuit ở các lượt thất bại tại 0,3 s, nhưng prediction chưa nêu việc Stanley đã hỏng ở 0,2 s tại 23 và 30 m/s. |
| B | Dự đoán cấu hình tuning sẽ cân bằng tốt, kết quả eval có thể khác tuning. | Tune chọn `k_lat=2.5`, `k_soft=1.0`. Eval ở trễ 0 có 4/4 lượt hoàn thành; median CTE rms `0.2511 m`, jerk settled `6.1325 m/s³`, gia tốc ngang lớn nhất `1.0248 m/s²`. | Nhìn chung phù hợp, nhưng dự đoán khá chung. | Cấu hình được chọn đạt các ngưỡng đánh giá ở trễ 0, dù median CTE trên eval tốt hơn tuning (0.3406 m). |

## 1. Động học và đỗ xe (TN C)

### 1.1. Bán kính quay tính tay

Với góc lái cực đại `δ_max = 0.55 rad` và chiều dài cơ sở `L = 2.8 m`:

\[
R = \frac{L}{\tan(\delta_{max})}
  = \frac{2.8}{\tan(0.55)}
  \approx 4.567\text{ m}
\]

\[
\kappa_{max} = \frac{1}{R} \approx 0.2190\text{ 1/m}
\]

Bán kính fillet yêu cầu là 3 m, tương ứng độ cong `1/3 ≈ 0.3333 1/m`, vẫn thấp hơn giới hạn kiểm tra đường đỗ `0.40 1/m`. Tuy vậy cung bán kính 3 m chặt hơn bán kính quay lý thuyết của xe (4.567 m), nên đạt điều kiện `check_path` chưa đồng nghĩa xe có thể chạy mọi cung đó; cần xem thêm kết quả follower.

### 1.2. Kết quả đỗ xe

| Seed | Đường hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Follower tới đích | Va chạm |
|---|---:|---:|---:|---:|---:|
| 16613111997399942624 | Có | 0.334465 | 39.5149 | Có | Không |
| 7000758311072366683 | Có | 0.232464 | 33.8678 | Có | Không |
| 3236102278635734263 | Không | 0.332873 | 38.2590 | Không | Có |

Có 2/3 đường hợp lệ; follower hoàn thành 2/3 lượt và không va chạm ở hai lượt đó. Seed cuối vẫn tới gần tọa độ đích theo kiểm tra endpoint, nhưng đường va chạm và follower không tới đích. Độ cong lớn nhất trên ba đường nằm trong ngưỡng `0.40 1/m`; điều đó một mình không bảo đảm đường tránh vật cản hay chạy được bằng follower.

## 2. Trễ actuator (TN A)

Kết quả dưới đây là đường trống, seed tuning đầu tiên (`1832715540232708053`). Mỗi ô ghi **hoàn thành / CTE rms (m)**. Với lượt không hoàn thành, CTE là metric trên phần quãng đường đã chạy trước khi rời đường, không nên so như một lượt hoàn chỉnh.

| Luật | Tốc độ (m/s) | τ=0 s | τ=0,1 s | τ=0,2 s | τ=0,3 s |
|---|---:|---:|---:|---:|---:|
| Pure Pursuit | 15 | Có / 0.0149 | Có / 0.0148 | Có / 0.0148 | Không / 0.3782 |
| Pure Pursuit | 23 | Có / 0.0233 | Có / 0.0227 | Có / 0.0227 | Không / 0.4426 |
| Pure Pursuit | 30 | Có / 0.0290 | Có / 0.0276 | Có / 0.0274 | Không / 0.4731 |
| Stanley | 15 | Có / 0.0482 | Có / 0.0482 | Có / 0.0485 | Không / 0.2968 |
| Stanley | 23 | Có / 0.0694 | Có / 0.0695 | Không / 0.3830 | Không / 0.3177 |
| Stanley | 30 | Có / 0.0823 | Có / 0.0823 | Không / 0.3601 | Không / 0.3752 |

Pure Pursuit hoàn thành 9/12 lượt và Stanley 7/12; tổng cộng 16/24 lượt. Pure Pursuit hỏng ở 0,3 s tại cả ba tốc độ; Stanley bắt đầu hỏng ở 0,2 s tại 23 và 30 m/s. Vì vậy prediction rằng Stanley chỉ hỏng trước ở 30 m/s, 0,3 s là chưa đầy đủ. Ở 0,3 s, CTE trên đoạn chạy được của Stanley thấp hơn Pure Pursuit tại cả ba tốc độ, nhưng cả hai luật đều rời đường.

Trong thời gian trễ, xe đi xấp xỉ `d = vτ`. Ví dụ `v=23 m/s`, `τ=0.2 s` cho `d=4.6 m`; tại `v=30 m/s`, `τ=0.3 s` là `9 m`. Pure Pursuit dùng khoảng nhìn `l_d=max(4,0.5v)`: lần lượt 11.5 m ở 23 m/s và 15 m ở 30 m/s. Stanley đo cross-track tại trục trước (cách tâm xe `L/2=1.4 m`) tới điểm gần nhất trên đường tham chiếu. Độ trễ làm lệnh phản hồi dựa trên sai số đã cũ; khi xe đi xa trong thời gian chờ, lệnh lái không còn phù hợp với vị trí hiện tại. Look-ahead của Pure Pursuit giúp dự báo hướng phía trước, nhưng ở 0,3 s không đủ để giữ xe trên đường trong sweep này.

Độ êm được so bằng `jerk_max_settled`, bỏ giây đầu. Khi hàng đợi trễ mới bắt đầu phát lệnh, lệnh đầu tiên tạo bước thay đổi lớn nên `jerk_max` có thể bị chi phối bởi quá độ khởi động; tài liệu lab ghi nhận khoảng 36–40 m/s³ cho trễ, trong khi một số trường hợp rời đường tạo đỉnh còn lớn hơn. Ví dụ Pure Pursuit ở 30 m/s có jerk settled 7.8955 tại trễ 0, 8.5880 tại 0,2 s, rồi 375.27 tại 0,3 s khi xe rời đường. Vì vậy cần đọc jerk cùng trạng thái hoàn thành và điều kiện thử, không chỉ xếp hạng bằng một số jerk.

## 3. Controller cao tốc (TN B)

### 3.1. Tham số được chọn

- `k_lat = 2.5`
- `k_soft = 1.0`
- Tuning: trễ `0.1 s`, 4 seed tuning, grid gồm 9 tổ hợp.

Cả 9 tổ hợp đều hoàn thành đủ 4/4 lượt. Theo tiêu chí ưu tiên số lượt lỗi rồi median CTE rms, cấu hình `(2.5, 1.0)` đứng đầu với median CTE `0.3406 m`; cấu hình `(2.5, 2.0)` kế tiếp ở `0.3419 m`. Kết quả eval khác tuning: median CTE tại trễ 0 giảm còn `0.2511 m` trên 4 seed eval.

### 3.2. Eval tại trễ 0

| Metric | Đo được (median, 4 seed) | Ngưỡng | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms (m) | 0.2511 | ≤ 0.30 | Có |
| `jerk_max_settled` (m/s³) | 6.1325 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất (m/s²) | 1.0248 | ≤ 3.0 | Có |
| Thời gian hoàn thành (s) | 51.675 | — | — |

Cả bốn lượt đều không va chạm; khoảng cách nhỏ nhất median là 1.50 m. Thời gian từng seed là 51.35, 51.60, 52.00 và 51.75 s.

### 3.3. Theo mức trễ

| Trễ actuator | Completed | Tiến độ median | CTE rms median (m) | Jerk settled median (m/s³) |
|---|---:|---:|---:|---:|
| 0 s | 4/4 | 100% | 0.2511 | 6.1325 |
| 0.1 s | 4/4 | 100% | 0.2507 | 6.1678 |
| 0.2 s | 0/4 | 9.38% | 1.0199 | 274.2130 |
| 0.3 s | 0/4 | 7.18% | 0.8232 | 243.6485 |

Tại 0,2 và 0,3 s, cả bốn lượt đều rời đường sớm, nên CTE và jerk là số đo trên các quãng chạy dở dang; median CTE 0,3 s nhỏ hơn 0,2 s không có nghĩa điều khiển tốt hơn. Kết quả cho thấy cấu hình được tune tại 0,1 s không chịu được các trễ 0,2–0,3 s: trễ làm sai số cập nhật muộn, còn controller vẫn chạy ở tốc độ trung bình khoảng 20–22 m/s. Đây là giới hạn của cấu hình và bộ bù hiện tại, không phải bằng chứng rằng tăng gain đơn thuần sẽ giải quyết được trễ.

### 3.4. Lịch sử chạy thí nghiệm

- Sweep-delay: 2 lần chạy; báo cáo dùng attempt 2 theo `results.json`.
- Parking: 1 lần chạy.
- Tune: 1 lần chạy.
- Eval: 1 lần chạy.
- Tune sau eval: Không. Không có lượt tune lại sau eval trong `runs.csv`/`results.json`.

## 4. Giới hạn và thảo luận diffusion planner

1. Đây là kết quả mô phỏng với mô hình xe đạp động học và các kịch bản traffic đã lập trình; không thể suy rộng trực tiếp sang xe thật.
2. TN A dùng một seed đường trống. Sweep cho thấy mức nhạy trễ phụ thuộc luật và tốc độ: Pure Pursuit rời đường ở 0,3 s, còn Stanley rời đường từ 0,2 s ở 23 và 30 m/s.
3. TN C chỉ có ba seed. Hai đường đạt kiểm tra và follower tới đích, một đường va chạm; kiểm tra độ cong ≤0,40 1/m không bảo đảm follower tránh được chướng ngại.

Diffusion planner có thể học sinh quỹ đạo từ dữ liệu, nhưng đầu ra vẫn cần bộ điều khiển bám quỹ đạo. Trễ actuator tác động ở vòng điều khiển phía sau planner nên bản thân planner không loại bỏ được sai lệch do lệnh tới muộn. TN A cho thấy cả hai luật đều có thể rời đường ở trễ lớn; muốn xử lý cần dự đoán/bù trạng thái trễ, giới hạn tốc độ phù hợp và kiểm tra an toàn, không chỉ thay cách sinh quỹ đạo.

## 5. Kết luận

Trong bài này, em triển khai mô hình xe đạp, A* và xử lý đường đỗ, quỹ đạo đổi làn bậc năm, PID, Pure Pursuit, Stanley, LaneKeeper và Controller cao tốc. Bãi đỗ thành công 2/3 seed đã ghi nhận; Controller đạt 4/4 lượt eval tại trễ 0 với CTE rms median 0.2511 m và jerk settled median 6.1325 m/s³. Trễ 0,2–0,3 s làm Controller đã tune tại 0,1 s rời đường cả 4 seed, cho thấy bám đường cần xét tốc độ đi cùng trễ và không thể dựa riêng vào chất lượng quỹ đạo tham chiếu. Bài học chính là phải đánh giá planner, controller, giới hạn động học và actuator như một hệ thống kín.

## Ghi nhận hỗ trợ

- **Công cụ AI:** OpenAI Codex hỗ trợ rà soát lỗi API trong `solution.py`, sửa các lỗi đã xác nhận bằng test TODO 1–7 và hỗ trợ tổng hợp số liệu vào báo cáo. Em cần tự kiểm tra nội dung và chịu trách nhiệm về kết quả nộp.
- **Bạn học:** Không áp dụng; không có hỗ trợ bạn học được khai báo.
- **Tài liệu:** `src/av/README.md`, `src/av/CHECKPOINTS.md`, `src/av/av_lab/scaffold.py`, `src/av/av_lab/experiments.py` và `docs/READING.md`.
- **Phạm vi hỗ trợ:** Đối chiếu API và test trong repo, đọc kết quả thí nghiệm đã lưu, tính toán/diễn giải metric, biên tập báo cáo. Không có kết quả chạy trên xe thật.


# Báo cáo Day 24 · Robot

- Họ tên: Lai Trong Duc
- MSSV: `2A202604019`
- Môi trường: Python `3.12.16`, NumPy `2.5.5`, pytest `9.2.0`
- Commit trước reveal: `e7b37b2` (`solution_sha`: `914507975d29`)
- Tệp kết quả: `src/robot/results.json`, `src/robot/results/A.csv`, `src/robot/results/B.csv`, `src/robot/results/C.csv`, `src/robot/results/runs.csv`
- Verifier (`verify.py --mssv 2A202604019 --rerun`): **`56/56 mục PASS`** (không có `FAIL` hay `WARN`; 9/9 ngưỡng trên eval đạt, `pytest` `56 passed, 1 skipped`, chạy lại TN A/B/C và `diagnose` khớp trong dung sai `0.0001`).

## A · Offset thời gian

- Dự đoán ban đầu (`2026-12-10T11:25:05.087478+07:00`, sha `78c32ae32119`): Khi quét offset LiDAR 0–200 ms trên các cấu hình pose và gyro, sai lệch do trễ tăng theo $v\cdot\Delta t$ và $\omega\cdot\Delta t\cdot r$ nên ở chế độ `nearest` và `interpolated` không bù trễ, ATE tăng mạnh còn tỷ lệ NIS và NEES trong dải 95% giảm; chế độ `compensated` ước lượng offset bằng cực tiểu NIS và kết hợp `use_gyro=True` sẽ giữ ATE nhỏ nhất và NIS/NEES ổn định hơn.
- Cơ chế và điều kiện: Quét `offset` $\in \{0.00, 0.05, 0.10, 0.15, 0.20\}$ s trên 4 seed tuning và 4 seed eval (mỗi cấu hình 20 lượt/split); chọn cấu hình trên `tuning` theo ATE trung bình nhỏ nhất.

Bảng tổng hợp theo split × cấu hình (trung bình trên 20 lượt mỗi dòng):

| Split | Mode | `use_gyro` | ATE (m) | NIS in-band (95%) | NEES in-band (95%) | NIS mean | Sai số $|\hat{\tau}-\tau|$ (s) |
|---|---|---|---:|---:|---:|---:|---:|
| tuning | `compensated` | False | 0.0287 | 0.9461 | 0.7727 | 2.1115 | 0.0020 |
| tuning | `compensated` | True | 0.0351 | 0.8641 | 0.6271 | 4.0717 | 0.0020 |
| tuning | `interpolated` | False | 0.0628 | 0.9329 | 0.3441 | 2.4009 | — |
| tuning | `interpolated` | True | 0.0700 | 0.8148 | 0.2525 | 7.9670 | — |
| tuning | `nearest` | False | 0.0622 | 0.9330 | 0.3487 | 2.4033 | — |
| tuning | `nearest` | True | 0.0693 | 0.8146 | 0.2542 | 7.8829 | — |
| eval | `compensated` | False | 0.0459 | 0.9438 | 0.5657 | 2.1578 | 0.0080 |

- Cấu hình được chọn trên `tuning`: `{'mode': 'compensated', 'use_gyro': False}` (`ATE = 0.0287 m`). Trên `eval`, cấu hình này đạt `ATE = 0.0459 m`, `NIS_in_band = 0.9438`, `NEES_in_band = 0.5657`.
- Minh họa $v\cdot\Delta t$ và $\omega\cdot\Delta t\cdot r$ từ `results/A.csv`: lấy hàng `tuning` đầu tiên (`seed=400452130192534740`, `offset = 0.10 s`, `use_gyro=False`):
  - Giả định minh họa theo thiết kế phòng 2D: tốc độ tiến danh định $v = 0.5\text{ m/s}$, tốc độ quay khi rẽ góc $\omega = 0.4\text{ rad/s}$, khoảng cách tới beacon tiêu biểu $r = 3.0\text{ m}$, sai lệch thời gian chưa bù $\Delta t = 0.10\text{ s}$.
  - Thành phần sai lệch tịnh tiến: $v \cdot \Delta t = 0.5 \times 0.10 = 0.050\text{ m}$.
  - Thành phần sai lệch do quay tại beacon: $\omega \cdot \Delta t \cdot r = 0.4 \times 0.10 \times 3.0 = 0.120\text{ m}$ (gấp 2.4 lần thành phần tịnh tiến ở các giá trị giả định này; tổng hợp cả lượt trên hàng CSV chưa bù ở `offset=0.10 s` cho `ATE = 0.0478 m` và `NEES_in_band = 0.2266` cho cả `nearest` lẫn `interpolated`, trong khi `compensated` ước lượng $\hat{\tau} = 0.09\text{ s}$ giúp `ATE` giảm xuống `0.0137 m` và `NEES_in_band` tăng lên `0.9547`; trên hàng `eval` mẫu `seed=7501493535615454289` tại `offset=0.10 s`, `compensated` đạt `ATE = 0.0149 m`, `NEES_in_band = 0.9523`).
- Đối chiếu dự đoán ban đầu: Dự đoán đúng ở chiều hướng bù offset (`compensated` giảm mạnh ATE và cải thiện NEES/NIS so với `nearest` và `interpolated`), nhưng **chưa đúng** ở lựa chọn `use_gyro`: trên `tuning` có một lượt `gyro_drift` (0.03 rad/s sau giây 25) trong khi mô hình EKF không ước lượng bias gyro nên `use_gyro=True` có phương sai góc nhỏ nhưng bị thiên lệch hệ thống, làm `NIS_mean` tăng lên 4.0717 (`compensated`) và `ATE` tăng từ 0.0287 m lên 0.0351 m; ngược lại `use_gyro=False` giữ hiệp phương sai odometry phù hợp hơn nên thắng khi chọn trên `tuning`.

## B · Quỹ đạo và quyết định

- Dự đoán ban đầu (`2026-12-10T11:29:47.615540+07:00`, sha `11b7c0909997`): Trên 4 kiểu người đi bộ và horizon 1–3 s, sai số ADE/FDE và tỷ lệ miss (FDE > 0.5 m) của mọi mô hình đều tăng theo horizon: CV tốt nhất cho người đi đều, CTRV cải thiện rõ trên người quay đều nhờ ước lượng tốc độ quay $\omega$ nhưng kém ổn định hơn khi đi–dừng hoặc đổi hướng ngẫu nhiên, còn static có FDE nhỏ khi người đứng yên nhưng lớn khi di chuyển. Về luật dừng ở $C = 0.1$ và $1.2\text{ m}$, luật `worst_case` bảo thủ nên ít dừng sót nhưng nhiều dừng thừa, còn luật `predictive` giảm dừng thừa nhưng có rủi ro dừng sót cao hơn khi mô hình CV sai lệch, thể hiện ở độ phủ một phía $3\sigma$ trên nhóm `cv_wrong` thấp hơn 99.87% so với nhóm `cv_right`.
- Chọn tham số tracker trên `tuning` theo `fde` (FDE trung bình của mô hình `cv` trên toàn bộ horizon/kiểu người):

| Split | `sigma_a` (m/s²) | HOTA | IDF1 | FDE(cv) (m) |
|---|---:|---:|---:|---:|
| tuning | 0.5 | 0.1543 | 0.1232 | 1.8082 |
| tuning | 1.0 | 0.3286 | 0.3310 | 1.7339 |
| tuning | 2.0 | 0.4164 | 0.4838 | 1.6638 |
| tuning | 4.0 | 0.4295 | 0.5492 | 1.7097 |
| eval | 2.0 | 0.3382 | 0.4418 | 1.6907 |

Cấu hình chốt trên `tuning` là `{'sigma_a': 2.0}`. Bảng sai số dự đoán trên `eval` (trung bình qua 4 seed eval, miss tính theo FDE > 0.5 m):

| Mô hình | Kiểu người | Horizon (s) | ADE (m) | FDE (m) | Miss |
|---|---|---:|---:|---:|---:|
| `cv` | `cv` | 1 | 0.3299 | 0.5158 | 0.3605 |
| `cv` | `cv` | 2 | 0.5861 | 1.1504 | 0.6549 |
| `cv` | `cv` | 3 | 0.9304 | 2.0367 | 0.8569 |
| `ctrv` | `cv` | 1 | 0.3582 | 0.5914 | 0.4614 |
| `ctrv` | `cv` | 2 | 0.6876 | 1.4154 | 0.7847 |
| `ctrv` | `cv` | 3 | 1.1274 | 2.5143 | 0.9071 |
| `static` | `cv` | 1 | 0.8095 | 1.3437 | 1.0000 |
| `static` | `cv` | 2 | 1.3906 | 2.4724 | 0.9963 |
| `static` | `cv` | 3 | 1.9460 | 3.5244 | 0.9963 |
| `cv` | `ctrv` | 1 | 0.3869 | 0.7006 | 0.7827 |
| `cv` | `ctrv` | 2 | 0.8705 | 1.9818 | 0.9955 |
| `cv` | `ctrv` | 3 | 1.5554 | 3.7490 | 1.0000 |
| `ctrv` | `ctrv` | 1 | 0.2790 | 0.4023 | 0.2559 |
| `ctrv` | `ctrv` | 2 | 0.4280 | 0.7220 | 0.5848 |
| `ctrv` | `ctrv` | 3 | 0.5820 | 1.0211 | 0.7444 |
| `static` | `ctrv` | 1 | 0.7242 | 1.2224 | 1.0000 |
| `static` | `ctrv` | 2 | 1.2553 | 2.2166 | 1.0000 |
| `static` | `ctrv` | 3 | 1.7183 | 2.9475 | 1.0000 |
| `cv` | `walk_stop` | 1 | 0.3301 | 0.5377 | 0.4471 |
| `cv` | `walk_stop` | 2 | 0.6110 | 1.2180 | 0.8132 |
| `cv` | `walk_stop` | 3 | 0.9664 | 2.0558 | 0.9535 |
| `ctrv` | `walk_stop` | 1 | 0.3499 | 0.5939 | 0.5148 |
| `ctrv` | `walk_stop` | 2 | 0.6819 | 1.3873 | 0.8299 |
| `ctrv` | `walk_stop` | 3 | 1.0817 | 2.2785 | 0.9855 |
| `static` | `walk_stop` | 1 | 0.4954 | 0.7863 | 0.6492 |
| `static` | `walk_stop` | 2 | 0.8116 | 1.4013 | 0.7686 |
| `static` | `walk_stop` | 3 | 1.1158 | 1.9883 | 0.8896 |
| `cv` | `random_walk` | 1 | 0.4982 | 0.9003 | 0.7867 |
| `cv` | `random_walk` | 2 | 1.0181 | 2.0843 | 0.9428 |
| `cv` | `random_walk` | 3 | 1.6063 | 3.3575 | 0.9894 |
| `ctrv` | `random_walk` | 1 | 0.4762 | 0.8504 | 0.6759 |
| `ctrv` | `random_walk` | 2 | 0.9624 | 1.9587 | 0.9159 |
| `ctrv` | `random_walk` | 3 | 1.4855 | 2.9459 | 0.9726 |
| `static` | `random_walk` | 1 | 0.7370 | 1.2084 | 1.0000 |
| `static` | `random_walk` | 2 | 1.2127 | 2.0358 | 1.0000 |
| `static` | `random_walk` | 3 | 1.5933 | 2.5722 | 1.0000 |

- So sánh CV với CTRV, static và bài đọc (`docs/READING.md`, Schöller và cộng sự, 2019):
  - Trên người đi đều (`cv`), CV đạt sai số nhỏ nhất ở cả ba horizon (`FDE = 0.5158 → 2.0367 m`), vì CTRV thêm nhiễu ước lượng $\omega$ từ cửa sổ ngắn (`0.5914 → 2.5143 m`) còn `static` bỏ qua hoàn toàn vận tốc (`1.3437 → 3.5244 m`).
  - Trên người quay đều (`ctrv`), CTRV vượt trội rõ rệt (`FDE = 0.4023 → 1.0211 m` so với `0.7006 → 3.7490 m` của CV ở 3 s) do CV ngoại suy tiếp tuyến thẳng khiến quỹ đạo tách dần khỏi cung tròn.
  - Trên `walk_stop` và `random_walk` ở horizon 3 s, `static` lại có `FDE` thấp hơn CV (`1.9883 m` so với `2.0558 m` trên `walk_stop`; `2.5722 m` so với `3.3575 m` trên `random_walk`) vì người đổi hướng hoặc dừng đột ngột khiến ngoại suy vận tốc bị vọt lố. Điều này khớp nhận xét đối chiếu bài Schöller và cộng sự trong `docs/READING.md`: trong dữ liệu người đi bộ ngoài trời tự nhiên phần lớn quỹ đạo ngắn gần thẳng nên CV là baseline rất mạnh, nhưng trong phòng hẹp 10×10 m có người quay vòng, đi–dừng và né tường phản xạ, giả định CV thuần túy bị vi phạm có hệ thống.
- Bảng quyết định dừng trên `eval` (tổng hợp 4 seed eval, `n = 1792`, `danger = 30`, `missing_track = 377`):

| `C` (m) | Luật dừng | `missed_stops` | `extra_stops` | `missing_track` | `danger` | `n` |
|---:|---|---:|---:|---:|---:|---:|
| 0.1 | `worst_case` | 13 | 452 | 377 | 30 | 1792 |
| 0.1 | `predictive` | 16 | 426 | 377 | 30 | 1792 |
| 1.2 | `worst_case` | 4 | 601 | 377 | 30 | 1792 |
| 1.2 | `predictive` | 4 | 543 | 377 | 30 | 1792 |

- Độ phủ thực nghiệm một phía $3\sigma$ (kỳ vọng chuẩn Gaussian 99.87%):
  - `cv_right` (người đi đều): `0.9692` (96.92%, `n = 292`).
  - `cv_wrong` (ba kiểu còn lại): `0.9742` (97.42%, `n = 1123`).
  - Cả hai đều thấp hơn 99.87% vì hiệp phương sai trạng thái CV trong tracker (`sigma_a = 2.0 m/s²`) phản ánh gần đúng nhiễu chuyển động nhưng chưa bao gồm đầy đủ sai số đổi hướng đột ngột, phản xạ tường, độ trễ khởi tạo vận tốc khi track mới xác nhận và sai số định vị robot. Đáng chú ý trên tập `eval` này `cv_wrong` không thấp hơn `cv_right` do `sigma_a = 2.0` nới rộng vùng bất định đủ lớn, trong khi các tình huống `cv_right` bị lẹm 3.08% chủ yếu từ các bước tracker mới hội tụ vận tốc hoặc bị che khuất.
- Phân tích rủi ro đánh đổi: Tăng $C$ từ 0.1 m lên 1.2 m giảm `missed_stops` từ 13–16 xuống 4 nhưng làm `extra_stops` tăng thêm 117–149 lần (từ 426 lên 543 với `predictive`, 452 lên 601 với `worst_case`). Chọn `predictive` giảm số lần dừng thừa (426 vs 452 ở $C=0.1$; 543 vs 601 ở $C=1.2$), nhưng ở $C=0.1\text{ m}$ làm tăng `missed_stops` từ 13 lên 16 do giả định người đi theo CV với $3\sigma$ đánh giá thấp khả năng người đột ngột quay hướng lao về phía robot. Ngoài ra còn 377 mẫu `missing_track` buộc dừng bảo thủ, làm tăng thêm số lần dừng thừa.

## C · Chẩn đoán

- Dự đoán ban đầu (`2026-12-10T11:40:51.764159+07:00`, sha `0d56e28d843d`): Trên lưới tuning với cùng seed và ngưỡng $h$ (4 và 5) qua 4 kịch bản sạch, `wheel_slip`, `gyro_drift` và `lidar_jump` (`onset=25 s`), CUSUM tích luỹ từng kênh residual chuẩn hoá sẽ phát hiện sớm hơn (`delay` nhỏ hơn và ít lượt `delay_censored` hơn) so với NIS cửa sổ ở các lỗi trôi biên độ nhỏ như `wheel_slip` và `gyro_drift` vì sai lệch bền vững nhỏ không đủ đẩy trung bình NIS 20 mẫu vượt ngưỡng ngay; với lỗi nhảy bước thời gian `lidar_jump`, CUSUM trên kênh `time_residual` cũng báo ngay tại bước nhảy, còn NIS cửa sổ báo trễ hơn nhưng thường ít báo giả hơn trên lượt sạch nếu ngưỡng $h$ đủ lớn.
- Mốc xác thực quy trình:
  - Commit chẩn đoán trước reveal: `e7b37b2`
  - Thời điểm `diagnose`: `2026-12-10T11:49:01.147519+07:00`
  - Thời điểm `reveal`: `2026-12-10T11:49:45.382309+07:00` (sau `diagnose` 44.23 s)

Bảng so sánh trên `tuning` (`onset = 25.0 s` với các seed có lỗi; tổng hợp `window` vs `cusum` ở cùng seed và $h$):

| Seed (`tuning`) | Lỗi thật (công khai) | Method | `h` | Chẩn đoán `(fault, onset s)` | `delay` (s) | `delay_censored` | `fa/min` | Đúng | `loss` |
|---:|---|---|---:|---|---:|---|---:|---|---:|
| 400452130192534740 | `none` | `window` | 4.0 | `none`, None | 0.000 | False | 0.000 | True | 0.000 |
| 400452130192534740 | `none` | `window` | 5.0 | `none`, None | 0.000 | False | 0.000 | True | 0.000 |
| 400452130192534740 | `none` | `cusum` | 4.0 | `none`, None | 0.000 | False | 0.000 | True | 0.000 |
| 400452130192534740 | `none` | `cusum` | 5.0 | `none`, None | 0.000 | False | 0.000 | True | 0.000 |
| 3468334523813641489 | `wheel_slip` | `window` | 4.0 | `none`, None | 35.000 | True | 0.000 | False | 65.000 |
| 3468334523813641489 | `wheel_slip` | `window` | 5.0 | `none`, None | 35.000 | True | 0.000 | False | 65.000 |
| 3468334523813641489 | `wheel_slip` | `cusum` | 4.0 | `wheel_slip`, 33.601 | 8.601 | False | 0.000 | True | 8.601 |
| 3468334523813641489 | `wheel_slip` | `cusum` | 5.0 | `wheel_slip`, 33.701 | 8.701 | False | 0.000 | True | 8.701 |
| 5796503993960319288 | `gyro_drift` | `window` | 4.0 | `gyro_drift`, 35.808 | 10.808 | False | 0.000 | True | 10.808 |
| 5796503993960319288 | `gyro_drift` | `window` | 5.0 | `gyro_drift`, 37.508 | 12.508 | False | 0.000 | True | 12.508 |
| 5796503993960319288 | `gyro_drift` | `cusum` | 4.0 | `gyro_drift`, 15.908 | 16.208 | False | 2.400 | False | 56.208 |
| 5796503993960319288 | `gyro_drift` | `cusum` | 5.0 | `gyro_drift`, 16.408 | 16.408 | False | 2.400 | False | 56.408 |
| 2973964453306765698 | `lidar_jump` | `window` | 4.0 | `lidar_jump`, 27.747 | 2.747 | False | 0.000 | True | 2.747 |
| 2973964453306765698 | `lidar_jump` | `window` | 5.0 | `lidar_jump`, 27.747 | 2.747 | False | 0.000 | True | 2.747 |
| 2973964453306765698 | `lidar_jump` | `cusum` | 4.0 | `lidar_jump`, 25.147 | 0.147 | False | 0.000 | True | 0.147 |
| 2973964453306765698 | `lidar_jump` | `cusum` | 5.0 | `lidar_jump`, 25.147 | 0.147 | False | 0.000 | True | 0.147 |

- Chọn trên `tuning`: `{'method': 'cusum', 'h': 4.0}` với `mean_loss = 16.239` (`mean_delay = 6.239 s`, `censored = 0`, `fa/min = 0.600`), so với `window, h=4.0` (`mean_loss = 19.639`, `mean_delay = 12.139 s`, `censored = 1`, `fa/min = 0.000`).

Bảng đối chiếu trên `eval` sau `reveal` (`{'method': 'cusum', 'h': 4.0}`):

| Seed (`eval`) | Chẩn đoán trước reveal | Ground truth sau reveal | `delay` (s) | `delay_censored` | `fa/min` | Đúng | `loss` |
|---:|---|---|---:|---|---:|---|---:|
| 7501493535615454289 | `gyro_drift`, 39.609 s | `gyro_drift`, 21.195 s | 18.415 | False | 0.000 | True | 18.415 |
| 12979339099501320377 | `lidar_jump`, 32.862 s | `lidar_jump`, 32.649 s | 0.213 | False | 0.000 | True | 0.213 |
| 9024174130599300226 | `lidar_jump`, 18.363 s | `lidar_jump`, 18.181 s | 0.182 | False | 0.000 | True | 0.182 |
| 7642461524812836902 | `lidar_jump`, 32.762 s | `lidar_jump`, 32.512 s | 0.250 | False | 0.000 | True | 0.250 |

- Tổng hợp `eval`: độ đúng chẩn đoán `1.000` (4/4), trễ tối đa `18.415 s` (ở `gyro_drift` dạng ramp tăng tuyến tính trong 20 s), trễ trung bình ở 3 seed `lidar_jump` là `0.215 s`, báo giả `0.000` lần/phút.
- Đối chiếu dự đoán ban đầu: Dự đoán đúng ở hai điểm: (1) `cusum` phát hiện sớm hơn hẳn `window` trên `wheel_slip` (8.601 s so với `window` bị `delay_censored = True`, mất hẳn 35 s) và trên `lidar_jump` (0.147 s so với 2.747 s); (2) `window` ít báo giả hơn (`0.000` lần/phút trên toàn bộ tuning). Điểm chưa lường hết là trên `tuning` có seed `gyro_drift` (`5796503993960319288`), mức biến thiên nền của `gyro_residual` trong 10 s đầu nhỏ hơn giai đoạn quay 10–25 s nên `cusum` nổ một báo giả ở 15.908 s (`fa/min = 2.400`), khiến độ trễ sau `onset` còn chậm hơn `window` ở riêng seed đó.

## Giới hạn và tái lập

- Giới hạn của mô phỏng và kết luận:
  - Các kết quả rút ra từ world NumPy 2D (tốc độ robot 0.5 m/s, 6 beacon nhìn thấy có che khuất, 4 người đi bộ 2D có phản xạ tường), tốc độ lỗi được nén lại trong lượt 60 s (`gyro_drift` đạt 0.03 rad/s trong 20 s; `lidar_jump` 0.15 s), không suy trực tiếp thành thông số an toàn cho robot thật.
  - Hai luật dừng trong thí nghiệm B là bản rút gọn cho dạy học; giả định $3\sigma$ một phía của mô hình CV không bao quát hết hành vi đổi hướng phi tuyến hay che khuất cảm biến.
  - Ước lượng offset `estimate_time_offset` chỉ dùng 18 s đầu để tránh lỗi giữa lượt; nếu lỗi xuất hiện sớm hơn 18 s hoặc không có đoạn quay trong 18 s đầu, khả năng nhận dạng $\tau$ sẽ giảm.
  - Sử dụng AI hỗ trợ: dùng trợ lý AI để viết/kiểm thử các hàm TODO, Bonus theo đặc tả trong `solution.py`, chạy các kịch bản CLI theo thứ tự quy định và tổng hợp số liệu từ `results.json`/`results/*.csv`.
- Lệnh tái lập (chạy từ `src/robot/`):
  - `python -m pytest -q tests` (`56 passed, 1 skipped` — test skip là đối chiếu `TRACK4_SIM` tùy chọn).
  - `python verify.py --mssv 2A202604019 --rerun`
- Bằng chứng phần Bonus trong `solution.py`:
  - `ci_heading`: hợp nhất hai góc `179°` và `-179°` cùng phương sai `0.04` qua ranh giới $\pm\pi$ cho `-180.00°` (phương sai `0.0400`, giữ bảo toàn hiệp phương sai không giả định độc lập); với hai phương sai khác nhau (`0.01` và `0.09`), chọn nguồn có phương sai nhỏ hơn (`theta = 0.2000 rad`, `var = 0.0100`).
  - `retrodict`: với `x0 = [0, 1]`, `P0 = diag(0.5, 0.2)`, `F = [[1, 1], [0, 1]]`, `Q = 0.01 I`, `z = [0.2]`, trạng thái cập nhật lại tại thời điểm hiện tại khớp replay tuyến tính `x = [1.1667, 1.0000]`, `diag(P) = [0.2933, 0.2100]`.
  - `cusum_delay`: đo trên `slopes = [0.01, 0.03, 0.05, 0.1]` với `seed=4` (onset 10 s, 10 Hz trong 120 s) cho độ trễ giảm đơn điệu khi độ dốc tăng: `[2.8, 2.8, 2.7, 2.4] s`.

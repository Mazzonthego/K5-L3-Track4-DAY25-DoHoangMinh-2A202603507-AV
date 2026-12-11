# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Do Hoang Minh
- MSSV: 2A202603507
- Repo: https://github.com/Mazzonthego/K5-L3-Track4-DAY25-DoHoangMinh-2A202603507-AV

> Link fork Public dùng để nộp trên LMS.

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng trong AV-SIM. Khi so sánh hay xếp hạng, ghi rõ **metric** (CTE rms, `jerk_max_settled`, `completed`...) và **điều kiện** (tốc độ m/s, trễ s).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Làm phồng lớn giúp đường an toàn hơn nhưng dễ không tìm được đường; đoán 3/3 bãi thành công vì A* có fallback thu nhỏ margin và fillet tự co bán kính khi cung không vừa | 3/3 seed hợp lệ, tới đích, không va chạm; độ cong lớn nhất 0,523 / 0,334 / 0,333 1/m; độ dài 30,8 / 31,1 / 37,2 m | Đúng (phần "3/3 thành công") | Fillet tự co bán kính nên không ô nào bị từ chối; seed đầu có kappa_max 0,523 > 0,40 (vượt ngưỡng cong khuyến nghị) nhưng vẫn hợp lệ theo `check_path` của bãi |
| A | Pure pursuit hỏng trước ở tốc độ cao (30 m/s) và trễ lớn (0,2–0,3 s); quãng v·τ vượt xa khoảng nhìn trước; Stanley bù hướng theo yaw nên phản ứng sớm hơn | Ở 30 m/s: pure pursuit ok tới trễ 0,2 s (CTE rms 0,027 m), off_road ở 0,3 s; Stanley off_road ở trễ 0,2 s (23 và 30 m/s) | Sai một nửa | Pure pursuit chịu trễ tốt hơn Stanley ở tốc độ cao (ngược dự đoán): sai lệch của Stanley đo tại trục trước và nhân hệ số k lớn nên trễ biến nó thành dao động ngược pha (CTE rms 0,36–0,38 m rồi off_road), còn pure pursuit dùng điểm nhìn trước xa (15 m ở 30 m/s) nên trễ chỉ là một phần nhỏ của chu vi nhìn |
| B | k_soft lớn giúp mượt hơn nhưng CTE tăng; chọn ở trễ 0,1 s sẽ giữ 4/4 ở trễ 0 nhưng hỏng 1–2 seed ở trễ 0,2–0,3 s | Chọn k_lat=2,5, k_soft=1,0 (CTE rms trung vị 0,240 trên tuning). Eval: 4/4 ở trễ 0 và 0,1 s; 0/4 ở trễ 0,2 và 0,3 s | Đúng về hướng hỏng ở trễ cao, sai về cách chọn | `tune` chọn theo (số lần hỏng, CTE rms trung vị) nên k_lat lớn (2,5) thắng vì CTE thấp nhất, không phải k_soft lớn như tôi dự đoán |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = 2,8 / tan(0,55) = 2,8 / 0,6131 ≈ 4,54 m, tức độ cong ≈ 0,220 1/m.
- So với bán kính fillet 3 m của `plan_parking` và giới hạn độ cong 0,40 1/m của bãi đỗ: bán kính quay tối thiểu 4,54 m **lớn hơn** bán kính fillet 3 m, nghĩa là xe không thể đi đúng theo cung tròn bán kính 3 m ở góc lái tối đa. Tuy nhiên fillet tự co bán kính khi chân cung không vừa, và bám đường chạy ở 1,5 m/s nên góc lái cần rất nhỏ; kết quả bám đường cho thấy cả 3 bãi vẫn tới đích.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 15982315690005245180 | True | 0,523 | 30,8 | True |
| 722661594122037301 | True | 0,334 | 31,1 | True |
| 8101215432595386892 | True | 0,333 | 37,2 | True |

Nhận xét: 3/3 bãi đỗ thành công (`parking.n_ok = 3`). Độ dài đường 30,8–37,2 m. Seed đầu có độ cong lớn nhất 0,523 1/m vượt ngưỡng khuyến nghị 0,40 nhưng `check_path` của bãi đó vẫn coi là hợp lệ; hai bãi còn lại 0,33–0,33 1/m, dưới ngưỡng.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,028 | ok / 0,027 | off_road / 0,473 |
| Stanley | 15 | ok / 0,048 | ok / 0,048 | ok / 0,048 | off_road / 0,297 |
| Stanley | 23 | ok / 0,069 | ok / 0,069 | off_road / 0,383 | off_road / 0,318 |
| Stanley | 30 | ok / 0,082 | ok / 0,082 | off_road / 0,360 | off_road / 0,375 |

- Luật hỏng trước (nếu có): **Stanley** hỏng ở trễ 0,2 s khi tốc độ ≥ 23 m/s (metric: `completed`, đường trống, seed tuning đầu tiên), còn pure pursuit chỉ hỏng ở trễ 0,3 s ở mọi tốc độ.
- Cơ chế. Quãng xe đi trong thời gian trễ `v·τ` = 30 × 0,3 = 9,0 m (phép tính ở 30 m/s, τ = 0,3 s; tương tự 23 × 0,2 = 4,6 m). Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = max(4; 15) = 15 m ở 30 m/s. Stanley đo sai lệch ở **trục trước** (tâm xe + L/2 về trước), điểm đo này chỉ cách xe ~1,4 m. Vì vậy với pure pursuit, quãng chạy trong trễ (≤ 9 m) vẫn nằm trong phạm vi nhìn trước 15 m nên sai lệch đo được chưa quá cũ; còn Stanley phản ứng theo sai lệch cục bộ tại trục trước — khi lệnh cũ tới, xe đã vượt qua vị trí phát hiện sai lệch, việc sửa sai muộn cộng với phần hồi phục (heading term) tạo dao động ngược pha, CTE rms tăng từ 0,08 lên 0,36 m rồi off_road.
- Độ êm: so bằng `jerk_max_settled`, không bằng `jerk_max`, vì khi có trễ, n bước đầu xe chạy không lái (hàng đợi còn rỗng) rồi lệnh đầu tới như một bước nhảy, nên `jerk_max` của cả lượt luôn ~36–40 m/s³ với mọi luật; bỏ 1 giây đầu (`jerk_max_settled`) mới phản ánh độ êm thật của lượt chạy ổn định.

## 3. Controller cao tốc (TN B)

Ghi ít nhất hai chỉ số ở trễ 0 từ `eval.quality.medians` trong `results.json`. Chép số gốc hoặc làm tròn đến 2 hay 3 chữ số thập phân.

Nếu đã phải chạy lại `tune` sau khi có `eval`, ghi lý do kỹ thuật và lượt chạy tương ứng với số trong báo cáo.

**Chạy lại:** tôi chạy `predict` + toàn bộ thí nghiệm lần đầu với bản TODO 7 chưa hoàn thiện; sau đó sửa một lỗi trong phần tham chiếu ngang của controller (đường đổi làn được đọc theo thời gian, gây bước nhảy ở tham chiếu phía trước khi kế hoạch bắt đầu) và chạy lại `python run_lab.py all --mssv 2A202603507` để tạo lại cả 4 phần kết quả từ đúng `solution.py` hiện hành. Lý do ghi ở đây và trong `results/runs.csv` (mỗi phần chạy 2 lần: park, sweep-delay, tune, eval).

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `tune.csv`): cả 9 ô đều 4/4 hoàn thành nên `tune` chọn theo CTE rms trung vị nhỏ nhất — 0,240 m, thấp nhất trong lưới (k_lat=2,5, k_soft=1,0).
- Seed eval ở trễ 0 (trung vị 4 seed):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,241 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6,2 | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,11 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | (xem `eval.quality.medians`) | | |

- Ở trễ 0,1 / 0,2 / 0,3 s: trễ 0,1 s vẫn 4/4, CTE rms 0,240, `jerk_max_settled` 6,2, lat_acc 1,13. Trễ 0,2 s: **0/4** hoàn thành, CTE rms trung vị 0,994 m, `jerk_max_settled` 235,7 m/s³, lat_acc 49,9 m/s². Trễ 0,3 s: **0/4**, CTE rms 0,808 m, `jerk_max_settled` 255,6, lat_acc 65,4 m/s². Vì sao: đúng cơ chế ở mục 2 — controller bám tham chiếu ngang bằng Stanley với k_lat = 2,5 (hệ số sai lệch lớn); khi lệnh tới chậm 0,2–0,3 s (xe đi thêm 23 × 0,2 ≈ 4,6 m tới 6,9 m), phần hồi quy độ đầu `wrap(yaw_đường − yaw)` và phần sai lệch cộng dồn ngược pha thành dao động lớn dần, xe ra khỏi làn rồi off_road. Ở trễ 0 và 0,1 s, quãng trễ ≤ 2,3 m nhỏ hơn nhiều so với thời gian hệ động học tích tụ nên vòng kín vẫn ổn định.

## 4. Giới hạn

1. **Chỉ là mô phỏng**: mọi số đo từ AV-SIM với mô hình xe đạp động học, không có trượt bánh hay động lực học; không suy ra cho xe thật. Ví dụ, ngưỡng CTE rms ≤ 0,30 m ở trễ 0 chỉ đúng cho mô hình và seed này.
2. **Một seed đường cho TN A**: quét trễ chạy trên đường trống với seed tuning đầu tiên duy nhất, nên kết luận "luật nào hỏng trước" chưa được lặp lại trên các đường khác nhau; chỉ có phần xe khác (TN B) dùng 4 seed riêng.
3. **Controller chỉ được chỉnh trên trễ 0,1 s**: tham số (k_lat, k_soft) chọn từ seed tuning ở trễ 0,1 s rồi dùng cứng ở mọi mức trễ; một bộ tham số chỉnh riêng cho trễ 0,2–0,3 s (ví dụ k_lat nhỏ hơn, hoặc bù trễ bằng dự đoán qua hàng đợi như MPC bonus) có thể giữ xe ổn định ở trễ cao — đây là suy luận, chưa đo trong bài này.

Thảo luận diffusion planner: planner học từ dữ liệu (diffusion) vẫn sinh ra một quỹ đạo/loạt waypoint mà controller phải bám; độ trễ giữa lệnh và thực thi nằm ở **controller và actuator**, không nằm ở planner, nên kết luận TN A (luật lái nào hỏng trước ở trễ nào) không đổi khi thay planner. Tuy nhiên nếu diffusion sinh quỹ đạo mượt hơn (jerk thấp hơn) thì ngưỡng dao động ở trễ lớn có thể đạt muộn hơn chút, nhưng cơ chế hỏng (sửa sai muộn thành dao động) vẫn y nguyên. Trước khi gửi quỹ đạo do diffusion sinh ra cho xe, cần kiểm tra bằng hàm chi phí viết tay: không va chạm, độ cong ≤ ngưỡng, giới hạn jerk — các bất biến này vẫn phải được xác minh bằng kiểm tra hình học độc lập với planner.

## 5. Bonus

Không làm bonus trong phiên này (mpc, safety filter, tier đều chưa chạy).

## Ghi nhận hỗ trợ

- Dùng trợ lý AI (AutoClaw/DSH) để: viết code các khối TODO trong `av_lab/solution.py` theo đúng công thức trong docstring, gỡ lỗi tham chiếu ngang của TODO 7, và viết dàn ý báo cáo. Toàn bộ code nằm trong khối TODO là do AI hỗ trợ viết; tôi đã đọc và đối chiếu từng công thức với docstring (bán kính quay, Stanley tại trục trước, đa thức bậc 5, PID chống bão hoà).
- Tài liệu: README của nhánh AV, `docs/READING.md` (mục diffusion planner), docstring các hàm trong `av_lab/` và `avsim/`.

# Nhánh phụ: Robot

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | A* + làm mượt với l_d = 0,6 m thắng; l_d = 1,0 m dễ va chạm; RRT* không làm mượt đi chậm nhất | Chọn astar_smooth + l_d = 0,3 (không phải 0,6); 5/5 eval, t = 11,9 s, CTE rms 0,037 m | Sai một phần | `choose` chọn tới đích trước rồi thời gian; astar_smooth l_d=0,3 có thời gian 12,8 s (nhanh nhất trong các cặp 5/5) nên thắng; l_d = 1,0 m đúng là va chạm nhiều (A* thô 3/5, A* mượt 2/5), còn RRT* thì 5/5 mọi l_d (không "đi chậm nhất" về tỉ lệ tới đích, chỉ chậm về thời gian lập kế hoạch ~9,3 s/lượt) |
| B | Ranh giới ~ tỉ lệ thuận với W; W=1,6 m cho phép l_d tới ~0,6–0,8 m; l_d nhỏ luôn tới đích | Ranh giới đúng là tăng theo W: W=0,6 chỉ l_d=0,2 tới đích; W=1,6 tới l_d=0,8 (5/5), l_d=1,0 chỉ 3/5 | Đúng về xu hướng | Với W=1,6 m, l_d=0,8 m vẫn 5/5 nhưng l_d=1,0 m rơi còn 3/5 — ranh giới nằm giữa 0,8 và 1,0, khớp khoảng 0,6–0,8 dự đoán với biên độ nhỏ hơn chút |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3,8e-16 m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| = 0,1 ≤ r ≤ l1 + l2 = 0,7` m: đúng 117 (khớp tuyệt đối, simulator báo "đúng ra 117").
- Điểm `(0,5; 0,2)`: r = sqrt(0,25 + 0,04) ≈ 0,5385 m nằm trong vành khuyên nên có **2 nghiệm IK** (khuỷu lên với q2 ≤ 0 và khuỷu xuống với q2 ≥ 0); hai nghiệm khác nhau ở dấu `q2` và `q1` lệch nhau tương ứng.
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m chiếm các ô có tâm cách tâm ô gốc ≤ 0,25 m, tức đĩa bán kính 5 ô: π·5² ≈ 78,5, theo điều kiện di² + dj² ≤ 25 thì **81 ô** (cả ô gốc + 80 ô lân cận trong đĩa).

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/0, 13,1 s | 4/1, 13,5 s | 2/3, 16,2 s | 41,4 | (xem `matrix.csv`) |
| A* + làm mượt | 5/0, 12,8 s | 5/0, 13,2 s | 3/2, 14,4 s | 54,2 | (xem `matrix.csv`) |
| RRT* | 5/0, 12,9 s | 5/0, 13,3 s | 5/0, 14,6 s | 9262,9 | (xem `matrix.csv`) |
| RRT* + làm mượt | 5/0, 12,9 s | 5/0, 13,3 s | 5/0, 14,5 s | 9437,5 | (xem `matrix.csv`) |

- Cặp được chọn trên seed tuning: **astar_smooth, l_d = 0,3 m** (tới đích 5/5 trước, rồi thời gian TB nhỏ nhất 12,8 s). Trên 5 seed eval: tới đích **5/5**, thời gian TB **11,92 s**, CTE rms trung vị **0,0366 m**, khoảng hở nhỏ nhất **0,0874 m**.
- Thời gian lập kế hoạch: A* trung vị 41,4 ms và A* + mượt 54,2 ms, còn RRT* trung vị 9262,9 ms (~9,3 s) — RRT* chậm hơn khoảng **224 lần** về thời gian lập kế hoạch (số node mở rộng nhiều hơn hẳn: A* `n_expanded` hàng trăm, RRT* `n_nodes` hàng nghìn).
- Cơ chế của các lượt va chạm: các cặp l_d = 1,0 m có khoảng hở nhỏ nhất âm (−0,002 đến −0,014 m, tức robot từng đè lên vùng cấm) — điểm nhìn trước 1,0 m cắt khúc cua theo dây cung, đường dây cung đi vào vùng phồng của vật cản; CTE rms các cặp đó cũng lớn (0,19–0,20 m) vì robot lì khỏi đường tham chiếu quanh góc. A* thô tại l_d = 0,6 cũng 1 lượt va chạm (hở = −0,002 m) do góc 90° của đường lưới.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 4 | 0 | 0 | 0 | 0 | 0 | 0,2 | 5/5 |
| 0,8 | 5 | 4 | 2 | 0 | 0 | 0 | 0 | 0,2 | 5/5 |
| 1,0 | 5 | 4 | 2 | 1 | 1 | 0 | 0 | 0,2 | 5/5 |
| 1,2 | 5 | 4 | 5 | 1 | 1 | 1 | 0 | 0,2 | 5/5 |
| 1,4 | 5 | 4 | 5 | 1 | 1 | 1 | 1 | 0,2 | 5/5 |
| 1,6 | 5 | 4 | 5 | 5 | 3 | 1 | 1 | 0,2 | 5/5 |

- Quan hệ gần đúng của ranh giới: `l_d_max ≈ W/2 − 0,2` (bán kính robot) với trừ hao góc hành lang. Dẫn ô cụ thể: W = 1,6 m cho l_d_max ≈ 0,8 − 0,2 ≈ 0,6–0,8 — bảng cho 5/5 tại l_d = 0,8 và 3/5 tại 1,0, khớp; W = 0,6 cho l_d_max ≈ 0,1 — bảng cho 5/5 chỉ tại l_d = 0,2, khớp.
- Giải thích hình học: pure pursuit nhắm tới điểm cách robot `l_d` trên đường tâm. Ở góc hành lang, dây cung từ vị trí robot tới điểm nhìn đó băng qua góc trong; khoảng cách từ điểm giữa dây cung tới tường góc ≈ `W/2 − l_d²/(4·R_góc)`... cách khác: dây cung dài `l_d` trên cung bán kính cong của tâm hành lang lún vào trong góc một lượng `sag ≈ l_d²/(8R)` (R là bán kính cong của đường tâm). Để robot (bán kính 0,2 m) không chạm tường cần `W/2 − sag − 0,2 > 0`. Ví dụ phép tính: với sag ≈ 0,05 m, cần `W > 2(0,2 + 0,05) = 0,5 m` cho l_d nhỏ; với l_d = 1,0 m, sag tăng theo bình phương (khoảng 4 lần) nên cần `W > ~1,1–1,3 m` — khớp bảng (l_d = 1,0 chỉ sống từ W = 1,0–1,2 trở lên).
- Khi nào quan hệ này có thể sai, và kiểm thế nào: khi đổi `v_ref` (ví dụ 0,8 m/s — robot bám chậm hơn nên cắt góc nhiều hơn, ranh giới dịch xuống) hoặc góc hành lang gắt hơn (turn_deg lớn — sag tại góc tăng). Cách kiểm: chạy `run_all.py phase` với `v_ref` khác bằng script riêng (thí nghiệm thêm, ghi rõ trong báo cáo), hoặc bonus `phase --astar` để bám đường A* thay vì tâm.
- `l_d` chọn tăng hay giảm theo `W`, vì sao quy tắc `choose` (tới đích trước, rồi nhanh) cho kết quả đó: trong dữ liệu này `choose` chọn **l_d = 0,2 cho mọi W** vì tới đích 5/5 ở mọi bề rộng và l_d = 0,2 có thời gian 21,3 s là nhanh nhất trong các cặp 5/5; nên quan hệ "l_d chọn tăng theo W" không hiện ra ở cột chọn — nó hiện ở ranh giới (cột l_d_max sống sót) mới tăng theo W. Điều này cho thấy `choose` ưu tiên an toàn-thời gian chứ không ưu tiên l_d lớn (mượt hơn nhưng chậm hơn vì vòng cung dài hơn).

## 4. Giới hạn (nhánh phụ)

1. Chỉ là mô phỏng numpy 2D (robot tròn, không trượt bánh, LiDAR không phản xạ nhiều lần); không suy ra robot thật.
2. Chỉ một tốc độ 0,6 m/s cho cả TN A và TN B; ranh giới ở tốc độ khác chưa đo.
3. Thảo luận diffusion planner: planner học từ dữ liệu vẫn đưa ra một đường/loạt waypoint cho pure pursuit bám; chất lượng đường có thể khác (mượt hơn hoặc sát vật cản hơn) nhưng cơ chế hỏng của controller (cắt góc khi l_d lớn) không đổi vì nó nằm ở controller, không ở planner. Nếu diffusion sinh đường trơn hơn, ranh giới TN B có thể nới ra một chút, nhưng quan hệ l_d–W vẫn do hình học của pure pursuit quyết định.

## 5. Bonus (nhánh phụ)

Không chạy bonus (`noise`, `phase --astar`) trong phiên này.

## So sánh hai nhánh

CTE của hai nhánh phản ứng với điều kiện chạy khác nhau. Ở **AV** (mô phỏng AV-SIM, đường trống, 30 m/s), CTE rms gần như không đổi khi trễ tăng từ 0 đến 0,2 s (0,029 → 0,027 m với pure pursuit) rồi nổ lên 0,473 m kèm off_road ở trễ 0,3 s — điều kiện quyết định là **trễ actuator**, sai số của quá khứ. Ở **Robot** (mô phỏng numpy 2D, không có trễ), CTE rms tăng dần theo khoảng nhìn trước: astar_smooth tại `v_ref` 0,6 m/s có CTE 0,032 m ở `l_d` 0,3 m nhưng 0,189 m ở `l_d` 1,0 m kèm va chạm — điều kiện quyết định là **hình học của điểm nhìn trước so với bề rộng hành lang**. Cả hai đều là "sai lệch của quá khứ" (lệnh trễ / nhìn xa) nhưng cơ chế khác: AV hỏng do dao động ngược pha theo thời gian, Robot hỏng do cắt góc theo không gian.

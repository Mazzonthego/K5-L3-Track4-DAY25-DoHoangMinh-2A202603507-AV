# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Do Hoang Minh
- MSSV: 2A202603507
- Repo: https://github.com/Mazzonthego/K5-L3-Track4-DAY25-DoHoangMinh-2A202603507-AV

> Link fork Public dùng để nộp trên LMS.

Số liệu lấy từ `results.json` và `results/*.csv` do code sinh ra. Phép tính tay ghi rõ công thức. Mọi kết quả là **mô phỏng** trong AV-SIM.

**Quy ước đọc bảng so sánh:** mỗi kết luận luôn nêu 2 thứ — **metric** (đo gì: CTE rms = sai lệch khỏi làn, `jerk_max_settled` = giật lớn nhất sau 1 giây đầu, `completed` = hoàn thành lượt) và **điều kiện** (tốc độ m/s, trễ s).

---

## 0. Dự đoán so với kết quả

### TN C · Đỗ xe — ✅ Đúng

- **Dự đoán:** 3/3 bãi thành công, vì A* có fallback thu nhỏ margin và fillet tự co bán kính.
- **Đo được:** 3/3 hợp lệ, tới đích, không va chạm (chi tiết ở mục 1).

### TN A · Trễ actuator — ⚠️ Sai một nửa

- **Dự đoán:** pure pursuit hỏng trước ở tốc độ cao và trễ lớn; Stanley phản ứng sớm hơn.
- **Đo được:** ngược lại — pure pursuit chỉ hỏng ở trễ 0,3 s; **Stanley hỏng sớm hơn**, ở trễ 0,2 s khi tốc độ ≥ 23 m/s.
- **Vì sao sai:** pure pursuit nhìn trước 15 m (ở 30 m/s), quãng chạy trong trễ ≤ 9 m vẫn nằm trong phạm vi nhìn nên sai lệch chưa cũ. Stanley đo sai lệch ngay tại trục trước (~1,4 m) — khi lệnh cũ tới, xe đã đi qua chỗ phát hiện sai lệch, sửa muộn thành dao động ngược pha.

### TN B · Controller — ⚠️ Đúng một nửa

- **Dự đoán:** trễ cao sẽ hỏng 1–2 seed; k_soft lớn giúp mượt.
- **Đo được:** đúng là hỏng ở trễ cao (0/4 ở cả 0,2 và 0,3 s — nặng hơn dự đoán). Nhưng `tune` chọn **k_lat = 2,5, k_soft = 1,0** (CTE thấp nhất), không phải k_soft lớn như dự đoán.
- **Vì sao:** quy tắc chọn là (số lần hỏng ít nhất, rồi CTE rms trung vị nhỏ nhất) — k_lat lớn thắng vì CTE 0,240 m.

---

## 1. Động học và đỗ xe (TN C)

### Phép tính tay

| Đại lượng | Công thức | Kết quả |
|---|---|---|
| Bán kính quay tối thiểu | R = L / tan(δ_max) = 2,8 / tan(0,55) | **≈ 4,54 m** (độ cong ≈ 0,220 1/m) |

**So sánh với bãi đỗ:** bán kính quay tối thiểu 4,54 m **lớn hơn** bán kính fillet 3 m — xe không thể đi đúng cung tròn 3 m ở góc lái tối đa. Nhưng: fillet tự co bán kính khi chân cung không vừa, và xe bám đường ở 1,5 m/s (góc lái cần rất nhỏ), nên cả 3 bãi vẫn tới đích.

### Kết quả 3 bãi đỗ

| Seed | Hợp lệ | Tới đích | Độ cong lớn nhất (1/m) | Độ dài (m) |
|---|---|---|---|---|
| 15982315690005245180 | ✅ | ✅ | 0,523 ⚠️ | 30,8 |
| 722661594122037301 | ✅ | ✅ | 0,334 | 31,1 |
| 8101215432595386892 | ✅ | ✅ | 0,333 | 37,2 |

**Nhận xét:** 3/3 thành công. Seed đầu có độ cong 0,523 vượt ngưỡng khuyến nghị 0,40 1/m nhưng `check_path` của bãi đó vẫn coi là hợp lệ; hai bãi còn lại dưới ngưỡng.

---

## 2. Trễ actuator (TN A)

Điều kiện: đường trống, seed tuning đầu tiên. Mỗi ô: `completed` / CTE rms (m).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | ❌ off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | ❌ off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,028 | ok / 0,027 | ❌ off_road / 0,473 |
| Stanley | 15 | ok / 0,048 | ok / 0,048 | ok / 0,048 | ❌ off_road / 0,297 |
| Stanley | 23 | ok / 0,069 | ok / 0,069 | ❌ off_road / 0,383 | ❌ off_road / 0,318 |
| Stanley | 30 | ok / 0,082 | ok / 0,082 | ❌ off_road / 0,360 | ❌ off_road / 0,375 |

**Luật hỏng trước:** Stanley — ở trễ 0,2 s với tốc độ ≥ 23 m/s (metric: `completed`). Pure pursuit chỉ hỏng ở trễ 0,3 s, mọi tốc độ.

### Cơ chế: quãng chạy trong trễ so với điểm đo sai lệch

| Đại lượng | Pure pursuit | Stanley |
|---|---|---|
| Đo sai lệch ở đâu? | Điểm nhìn trước, xa 15 m (ở 30 m/s: `l_d = max(4, 0,5·v)`) | Trục trước, chỉ ~1,4 m khỏi tâm xe |
| Quãng chạy trong trễ 0,3 s | 30 × 0,3 = **9,0 m** | 9,0 m |
| So với điểm đo | 9 m < 15 m → sai lệch chưa quá cũ | Lệnh cũ tới khi xe đã qua chỗ phát hiện sai lệch |
| Hệ quả | Ổn định tới trễ 0,2 s | Sửa sai muộn + heading term → dao động ngược pha → CTE tăng 0,08 → 0,36 m → off_road |

*(Phép tính tương tự: 23 m/s × 0,2 s = 4,6 m.)*

### Vì sao so độ êm bằng `jerk_max_settled`, không bằng `jerk_max`

Khi có trễ, n bước đầu xe chạy không lái (hàng đợi còn rỗng), rồi lệnh đầu tới như một bước nhảy → `jerk_max` cả lượt luôn ~36–40 m/s³ với **mọi** luật lái, không phân biệt gì cả. Bỏ 1 giây đầu (`jerk_max_settled`) mới đo được độ êm thật của lượt chạy ổn định.

---

## 3. Controller cao tốc (TN B)

### Lý do chạy lại

Lần đầu chạy thí nghiệm với bản TODO 7 chưa hoàn thiện. Sau đó sửa một lỗi trong tham chiếu ngang (đường đổi làn đọc theo thời gian → gây bước nhảy ở tham chiếu phía trước khi kế hoạch bắt đầu) rồi chạy lại `python run_lab.py all --mssv 2A202603507` để tạo lại cả 4 phần từ đúng `solution.py` hiện hành. Lý do này cũng nằm trong `results/runs.csv` (mỗi phần chạy 2 lần).

### Tham số chọn từ seed tuning (trễ 0,1 s)

| Đại lượng | Giá trị | Lý do |
|---|---|---|
| `k_lat` | **2,5** | Cả 9 ô đều 4/4 hoàn thành → chọn theo CTE rms trung vị nhỏ nhất |
| `k_soft` | **1,0** | CTE 0,240 m, thấp nhất trong lưới (theo `tune.csv`) |

### Kết quả trên 4 seed eval

| Trễ | Hoàn thành | CTE rms (m) | `jerk_max_settled` (m/s³) | Gia tốc ngang (m/s²) |
|---|---|---|---|---|
| **0 s** | **4/4** ✅ | **0,241** ✅ (≤ 0,30) | **6,2** ✅ (≤ 8) | **1,11** ✅ (≤ 3,0) |
| 0,1 s | 4/4 | 0,240 | 6,2 | 1,13 |
| 0,2 s | ❌ 0/4 | 0,994 | 235,7 | 49,9 |
| 0,3 s | ❌ 0/4 | 0,808 | 255,6 | 65,4 |

### Vì sao hỏng ở trễ 0,2–0,3 s

- Controller bám bằng Stanley với k_lat = 2,5 (hệ số sai lệch lớn).
- Trễ 0,2 s → xe đi thêm 23 × 0,2 ≈ 4,6 m; trễ 0,3 s → 6,9 m.
- Lệnh cũ cộng với phần hồi quy độ đầu (`wrap(yaw_đường − yaw)`) cộng dồn ngược pha → dao động lớn dần → xe ra khỏi làn, off_road.
- Ở trễ 0 và 0,1 s: quãng trễ ≤ 2,3 m, nhỏ hơn nhiều so với thời gian hệ tích tụ → vòng kín vẫn ổn định.

---

## 4. Giới hạn

1. **Chỉ là mô phỏng.** Mọi số đo từ AV-SIM với mô hình xe đạp động học — không có trượt bánh hay động lực học. Không suy ra cho xe thật. Ví dụ: ngưỡng CTE rms ≤ 0,30 m chỉ đúng cho mô hình và seed này.
2. **Một seed đường cho TN A.** Quét trễ chỉ chạy trên một đường trống duy nhất (seed tuning đầu tiên) nên kết luận "luật nào hỏng trước" chưa được lặp lại trên các đường khác. Riêng phần xe khác (TN B) dùng 4 seed riêng.
3. **Controller chỉ được chỉnh ở trễ 0,1 s.** Tham số (k_lat, k_soft) chọn từ trễ 0,1 s rồi dùng cứng ở mọi mức trễ. Một bộ chỉnh riêng cho trễ cao (k_lat nhỏ hơn, hoặc bù trễ như MPC bonus) có thể giữ xe ổn định — đây là **suy luận**, chưa đo.

### Thảo luận diffusion planner

- Planner diffusion vẫn sinh ra một quỹ đạo/loạt waypoint cho controller bám. Độ trễ nằm ở **controller và actuator**, không ở planner → kết luận TN A **không đổi** khi thay planner.
- Nếu diffusion sinh quỹ đạo mượt hơn (jerk thấp), ngưỡng dao động ở trễ cao có thể đạt muộn hơn chút, nhưng cơ chế hỏng (sửa sai muộn thành dao động) vẫn y nguyên.
- Quỹ đạo do diffusion sinh ra phải được kiểm tra bằng hàm chi phí viết tay trước khi gửi cho xe: không va chạm, độ cong ≤ ngưỡng, giới hạn jerk — các kiểm tra hình học này độc lập với planner.

## 5. Bonus

Không làm bonus (mpc, safety filter, tier đều chưa chạy).

## Ghi nhận hỗ trợ

- **Trợ lý AI (AutoClaw/DSH):** viết code các khối TODO trong `av_lab/solution.py` theo công thức trong docstring; gỡ lỗi tham chiếu ngang của TODO 7; viết dàn ý báo cáo. Tôi đã đọc và đối chiếu từng công thức với docstring (bán kính quay, Stanley tại trục trước, đa thức bậc 5, PID chống bão hoà).
- **Tài liệu:** README nhánh AV, `docs/READING.md` (diffusion planner), docstring các hàm trong `av_lab/` và `avsim/`.

---

---

# Nhánh phụ: Robot

## 0. Dự đoán so với kết quả

### TN A · Planner × controller — ⚠️ Sai một phần

- **Dự đoán:** A* + làm mượt với l_d = 0,6 m thắng; l_d = 1,0 m dễ va chạm; RRT* đi chậm nhất.
- **Đo được:** cặp thắng là **astar_smooth + l_d = 0,3** (không phải 0,6). Eval: 5/5, t = 11,9 s, CTE rms 0,037 m.
- **Vì sao sai:**
  - `choose` chọn tới đích trước, rồi thời gian → l_d = 0,3 có thời gian 12,8 s, nhanh nhất trong các cặp 5/5.
  - l_d = 1,0 m đúng là va chạm nhiều (A* thô chỉ 3/5, A* mượt 2/5) ✓.
  - RRT* không "đi chậm nhất" về tỉ lệ tới đích (5/5 mọi l_d) — chỉ chậm về **thời gian lập kế hoạch** ~9,3 s/lượt.

### TN B · Ranh giới l_d × W — ✅ Đúng về xu hướng

- **Dự đoán:** ranh giới tăng theo W; W = 1,6 m cho phép l_d tới ~0,6–0,8 m.
- **Đo được:** W = 0,6 chỉ l_d = 0,2 tới đích; W = 1,6 tới được l_d = 0,8 (5/5), l_d = 1,0 rơi còn 3/5. Ranh giới nằm giữa 0,8 và 1,0 — khớp dự đoán.

## 1. Tay máy và lưới chiếm chỗ

| Câu hỏi | Kết quả |
|---|---|
| `arm`: số điểm với tới được | **117/200** (simulator xác nhận "đúng ra 117"), sai số FK lớn nhất 3,8e-16 m |
| Kỳ vọng theo vành khuyên | \|l1 − l2\| = 0,1 ≤ r ≤ l1 + l2 = 0,7 m → đúng 117 |
| Điểm (0,5; 0,2) có mấy nghiệm IK? | r = √(0,25 + 0,04) ≈ 0,5385 m nằm trong vành khuyên → **2 nghiệm** (khuỷu lên: q2 ≤ 0; khuỷu xuống: q2 ≥ 0; hai cặp q1 khác nhau tương ứng) |
| Vật cản điểm sau khi làm phồng chiếm mấy ô? | Đĩa bán kính 5 ô (0,25 m / 0,05 m). Điều kiện: di² + dj² ≤ 25 → **81 ô** (ô gốc + 80 lân cận) |

## 2. Planner × controller (TN A)

Điều kiện: seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: **tới đích/va chạm** (trên 5), thời gian TB của lượt tới đích.

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms) |
|---|---|---|---|---|
| A* | 5/0 · 13,1 s | 4/1 · 13,5 s | 2/3 · 16,2 s | 41,4 |
| A* + làm mượt | **5/0 · 12,8 s** ← chọn | 5/0 · 13,2 s | 3/2 · 14,4 s | 54,2 |
| RRT* | 5/0 · 12,9 s | 5/0 · 13,3 s | 5/0 · 14,6 s | 9 262,9 |
| RRT* + làm mượt | 5/0 · 12,9 s | 5/0 · 13,3 s | 5/0 · 14,5 s | 9 437,5 |

### Số trên 5 seed eval (cặp đã chọn)

| Metric | Giá trị |
|---|---|
| Tới đích | **5/5** |
| Thời gian TB | **11,92 s** |
| CTE rms trung vị | **0,0366 m** |
| Khoảng hở nhỏ nhất | **0,0874 m** |

### So thời gian lập kế hoạch: A* vs RRT*

- A* trung vị **41,4 ms**, RRT* trung vị **9 262,9 ms** (~9,3 s) → RRT* chậm **~224 lần**.
- Lý do: số nút xử lý chênh lệch — A* mở rộng hàng trăm ô (`n_expanded`), RRT* giữ hàng nghìn nút (`n_nodes`).

### Cơ chế các lượt va chạm

- Các cặp l_d = 1,0 m có khoảng hở nhỏ nhất **âm** (−0,002 đến −0,014 m): robot từng đè lên vùng cấm.
- Cơ chế: điểm nhìn trước 1,0 m cắt khúc cua theo **dây cung** — dây đi vào vùng phồng của vật cản quanh góc. CTE rms các cặp này cũng lớn (0,19–0,20 m) vì robot lì khỏi đường tham chiếu.
- A* thô tại l_d = 0,6 cũng có 1 lượt va chạm (hở = −0,002 m) do góc 90° của đường lưới.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Điều kiện: seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích / 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 4 | 0 | 0 | 0 | 0 | 0 | 0,2 | 5/5 |
| 0,8 | 5 | 4 | 2 | 0 | 0 | 0 | 0 | 0,2 | 5/5 |
| 1,0 | 5 | 4 | 2 | 1 | 1 | 0 | 0 | 0,2 | 5/5 |
| 1,2 | 5 | 4 | 5 | 1 | 1 | 1 | 0 | 0,2 | 5/5 |
| 1,4 | 5 | 4 | 5 | 1 | 1 | 1 | 1 | 0,2 | 5/5 |
| 1,6 | 5 | 4 | 5 | 5 | 3 | 1 | 1 | 0,2 | 5/5 |

### Quan hệ gần đúng của ranh giới

**`l_d_max ≈ W/2 − 0,2`** (trừ bán kính robot 0,2 m, trừ hao góc hành lang).

Kiểm bằng bảng:
- W = 1,6 → l_d_max ≈ 0,8 − 0,2 ≈ 0,6–0,8. Bảng: 5/5 tại l_d = 0,8, còn 3/5 tại 1,0 → **khớp**.
- W = 0,6 → l_d_max ≈ 0,3 − 0,2 ≈ 0,1. Bảng: chỉ l_d = 0,2 sống sót → **khớp**.

### Giải thích hình học (có phép tính)

Pure pursuit nhắm tới điểm cách robot `l_d` trên đường tâm. Ở góc hành lang, dây cung dài `l_d` **lún vào trong góc** một lượng:

> sag ≈ l_d² / (8R)  — R là bán kính cong của đường tâm

Điều kiện robot (bán kính 0,2 m) không chạm tường: `W/2 − sag − 0,2 > 0`.

| Thử | sag | W cần | So với bảng |
|---|---|---|---|
| l_d nhỏ (sag ≈ 0,05 m) | 0,05 m | W > 2·(0,2 + 0,05) = **0,5 m** | l_d nhỏ sống từ W = 0,6 ✓ |
| l_d = 1,0 m | tăng ~4 lần (theo bình phương) | W > ~1,1–1,3 m | l_d = 1,0 chỉ sống từ W = 1,0–1,2 ✓ |

### Khi nào quan hệ này có thể sai, và kiểm thế nào

| Trường hợp | Vì sao sai | Cách kiểm |
|---|---|---|
| `v_ref` lớn hơn (vd 0,8 m/s) | Robot bám chậm hơn → cắt góc nhiều hơn → ranh giới dịch xuống | Chạy `run_all.py phase` với `v_ref` khác bằng script riêng (thí nghiệm thêm, ghi rõ) |
| Góc hành lang gắt hơn (turn_deg lớn) | sag tại góc tăng | Tương tự, hoặc bonus `phase --astar` (bám đường A* thay vì tâm) |

### `l_d` chọn tăng hay giảm theo W?

**Trong dữ liệu này: không đổi — chọn l_d = 0,2 cho mọi W.** Vì sao:

- `choose` ưu tiên tới đích 5/5 trước, rồi thời gian → l_d = 0,2 nhanh nhất trong các cặp 5/5 (21,3 s).
- Quan hệ "l_d chọn tăng theo W" không hiện ở cột chọn; nó hiện ở **ranh giới** (cột l_d_max sống sót) — ranh giới mới tăng theo W.
- Kết luận: `choose` ưu tiên an toàn + thời gian, không ưu tiên l_d lớn (mượt hơn nhưng chậm hơn vì vòng cung dài hơn).

## 4. Giới hạn (nhánh phụ)

1. **Chỉ là mô phỏng** numpy 2D — robot tròn, không trượt bánh, LiDAR không phản xạ nhiều lần. Không suy ra robot thật.
2. **Chỉ một tốc độ 0,6 m/s** cho cả TN A và TN B; ranh giới ở tốc độ khác chưa đo.
3. **Thảo luận diffusion planner:** planner học từ dữ liệu vẫn đưa ra một đường cho pure pursuit bám. Chất lượng đường có thể khác (mượt hơn hoặc sát vật cản hơn) nhưng cơ chế hỏng của controller (cắt góc khi l_d lớn) không đổi — nó nằm ở controller, không ở planner. Nếu diffusion sinh đường trơn hơn, ranh giới TN B có thể nới ra chút, nhưng quan hệ l_d–W vẫn do hình học pure pursuit quyết định.

## 5. Bonus (nhánh phụ)

Không chạy bonus (`noise`, `phase --astar`).

## So sánh hai nhánh

Câu hỏi: **CTE thay đổi theo điều kiện chạy như thế nào ở mỗi nhánh?**

| | AV (AV-SIM, đường trống, 30 m/s) | Robot (numpy 2D, v_ref 0,6 m/s) |
|---|---|---|
| Điều kiện quyết định | **Trễ actuator** | **Khoảng nhìn trước l_d** |
| Số đo | CTE rms 0,029 → 0,027 m khi trễ 0 → 0,2 s; **nổ lên 0,473 m + off_road** ở trễ 0,3 s (pure pursuit) | CTE rms 0,032 m ở l_d 0,3 m → **0,189 m kèm va chạm** ở l_d 1,0 m (astar_smooth) |
| Cơ chế hỏng | Dao động **ngược pha theo thời gian** (lệnh trễ) | Cắt góc **theo không gian** (nhìn xa quá so với hành lang) |

Cả hai đều là "sai lệch của quá khứ" (lệnh trễ / nhìn xa), nhưng AV hỏng đột ngột theo thời gian trễ, còn Robot hỏng dần theo độ lớn l_d.

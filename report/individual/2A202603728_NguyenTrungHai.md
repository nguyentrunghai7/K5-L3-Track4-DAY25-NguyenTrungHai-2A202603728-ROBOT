# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Trung Hải
- MSSV: 2A202603728
- Lớp: K5 L3 · Track 4
- Repo: https://github.com/nguyentrunghai7/K5-L3-Track4-DAY25-NguyenTrungHai-2A202603728-ROBOT

Mọi kết quả là mô phỏng numpy 2D, không suy ra cho robot thật. Nguồn số đo: `src/robot/results.json` và `src/robot/results/*.csv`. Tốc độ tham chiếu 0,6 m/s, robot bán kính 0,2 m, bước thời gian 0,05 s. Thời gian TB chỉ tính lượt tới đích; CTE rms trung vị tính các lượt có quỹ đạo, kể cả va chạm. Khoảng hở tính từ mép robot tới vật cản; âm là va chạm.

## 0. Dự đoán so với kết quả

Giữ nguyên văn dự đoán từ results.json, ghi trước hai thí nghiệm. Các dự đoán do AI hỗ trợ xây dựng, không phải bản ghi độc lập trước đó của học viên.

**Dự đoán A**, lúc 2026-12-11T21:17:55+07:00:

> Du doan: astar_smooth voi lookahead 0.3 m se co ti le toi dich cao hon lookahead 1.0 m o v_ref 0.6 m/s; lam muot giam chieu dai nhung goc cat tat sat vat can de bi pure pursuit cat goc. RRT* ton thoi gian hon A* do kiem tra nhieu canh va rewiring.

**Dự đoán B**, lúc 2026-12-11T21:17:57+07:00:

> Du doan: o v_ref 0.6 m/s, lookahead lon cat goc nhieu nen hanh lang hep W 0.6 m can lookahead nho 0.2-0.4 m; W tang thi lookahead lon nhat van toi dich se tang. Ranh gioi gan dung phu thuoc khoang trong W/2 - 0.2 m, nhung gia toc quay huu han va goc cua lam no khong tuyen tinh chinh xac.

- A: đúng với nhận định đã ghi: A* + cắt tắt, look-ahead 0,3 m đạt 5/5 so với 4/5 ở 1,0 m trên tuning. Cấu hình `choose` chọn là RRT* + cắt tắt, 0,3 m: cùng 5/5 nhưng thời gian TB 10,740 s so với 10,780 s của A* + cắt tắt. Chênh 0,040 s trên 5 seed không chứng minh ưu thế phổ quát. RRT* tốn thời gian lập kế hoạch hơn A* trong TN A ở cùng 0,3 m, đúng dự đoán.
- B: đúng về xu hướng trên đường tâm, 0,6 m/s: W = 0,6 m chỉ l_d = 0,2 và 0,4 m đạt 5/5; W = 1,4 m cả 7 giá trị đều đạt 5/5. Đây là quan hệ trên lưới hữu hạn, không phải bảo đảm an toàn.

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, trùng kỳ vọng 117; sai số FK lớn nhất 3.775166431889533e-16 m.
- FK: x = l1 cos(q1) + l2 cos(q1+q2), y = l1 sin(q1) + l2 sin(q1+q2). Với l1 = 0,4 m, l2 = 0,3 m, miền với tới là vành khuyên 0,1 ≤ r ≤ 0,7 m. Đếm trực tiếp trên 200 điểm cho 117 điểm; không thay bằng kỳ vọng theo diện tích.
- IK: c2 = (x²+y²−l1²−l2²)/(2l1l2), q2 = ±acos(c2), q1 = atan2(y,x)−atan2(l2 sin(q2),l1+l2 cos(q2)). Kiểm tra ngoài tầm trước khi kẹp sai số số học c2 rồi chuẩn hóa góc về [−π,π).
- Điểm (0,5; 0,2) m có hai nghiệm (rad): khuỷu trên (0,962026; −1,403348), khuỷu dưới (−0,201013; 1,403348).
- Một ô vật cản điểm làm phồng 0,25 m trên lưới 0,05 m có R = 5 ô. Đếm i²+j² ≤ 25: 11 + 2×9 + 2×9 + 2×9 + 2×7 + 2×1 = **81 ô**, giả sử xa biên lưới. Lưới hit gốc không bị thay đổi. LiDAR chỉ ghi endpoint của tia range < max_range rồi mới làm phồng.

## 2. Planner × controller (TN A)

Đủ 60 lượt tuning = 4 planner × 3 look-ahead × 5 seed, v_ref = 0,6 m/s. Mỗi ô: **tới đích / va chạm (trên 5); thời gian TB (s); khoảng hở nhỏ nhất (m)**. Lập kế hoạch bao gồm cắt tắt nếu có; độ cong là trung vị của độ cong tuyệt đối lớn nhất từng đường.

| Planner | l_d = 0,3 m | l_d = 0,6 m | l_d = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong (1/m, trung vị) |
|---|---|---|---|---|---|
| astar | 5/5 / 0/5; 11.070; 0.050 | 5/5 / 0/5; 11.430; 0.030 | 3/5 / 2/5; 12.400; -0.001 | 12.522 | 14.598 |
| astar_smooth | 5/5 / 0/5; 10.780; 0.047 | 5/5 / 0/5; 11.240; 0.056 | 4/5 / 1/5; 11.950; -0.007 | 28.674 | 3.668 |
| rrtstar | 5/5 / 0/5; 10.870; 0.087 | 5/5 / 0/5; 11.300; 0.099 | 5/5 / 0/5; 12.430; 0.023 | 585.273 | 5.206 |
| rrtstar_smooth | 5/5 / 0/5; 10.740; 0.086 | 5/5 / 0/5; 11.210; 0.098 | 5/5 / 0/5; 12.380; 0.061 | 577.659 | 4.281 |

Chọn trên tuning: **rrtstar_smooth, l_d = 0.3 m**. Trên 5 seed eval: tới đích **5/5**, va chạm 0/5, thời gian TB **13.770 s**, CTE rms trung vị **0.030 m**, khoảng hở nhỏ nhất **0.063 m**. Eval chỉ chạy cấu hình đã chọn.

Ở l_d = 0,3 m trên tuning, A* có trung vị lập kế hoạch 12,522 ms, RRT* 585,273 ms (khoảng 46,7 lần). Trung vị số ô mở rộng A* là 780, số nút RRT* là 947; hai loại số đếm khác ý nghĩa. RRT* kiểm tra đoạn, chọn cha, nối lại cây trong 1500 lần lấy mẫu; A* dùng heuristic octile trên lưới. Thời gian đồng hồ phụ thuộc máy và tải nền; chênh lệch 585,273 và 577,659 ms giữa hai lượt RRT* không chứng minh thêm cắt tắt làm tính toán nhanh hơn.

Cơ chế va chạm: A* l_d = 1,0 m có CTE rms trung vị 0,170 m và 2/5 va chạm trên tuning, so với 0,034 m và 0/5 ở 0,3 m. Pure pursuit nhắm điểm xa nên cắt phía trong góc; lưới làm phồng chỉ bảo vệ đường tham chiếu. Biên dự phòng danh nghĩa 0,25−0,20 = 0,05 m: lệch vào vật cản trên 5 cm có thể vượt biên, tùy hướng sai lệch và khoảng hở thực tế. CTE rms không đồng nhất với sai lệch cực đại hướng vào tường.

Lượt hỏng seed 10948235878401006896, A* + cắt tắt, l_d = 1,0 m có khoảng hở −0,007129 m dù độ cong đường tối đa chỉ 0,407101 1/m. Đường ít cong không tự bảo đảm quỹ đạo bám an toàn. Tại v = 0,6 m/s, w_max = 2 rad/s, R_min theo lệnh = v/w = 0,3 m, tương ứng độ cong 3,333 1/m. Độ cong trung vị lớn nhất của A* là 14,598 1/m, vượt mức này nếu giữ tốc độ. Controller giảm tốc khi kẹp w; giới hạn gia tốc góc 6 rad/s² khiến quay không tức thời.

## 3. Khoảng nhìn trước × bề rộng hành lang (TN B)

Đủ 210 lượt tuning = 6 bề rộng × 7 look-ahead × 5 seed, đường tham chiếu là tâm hành lang, v_ref = 0,6 m/s. Mỗi ô là số lượt tới đích trên 5. Eval gồm 30 lượt dùng đúng look-ahead chọn theo từng bề rộng.

| W (m) / l_d (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | l_d chọn (m) | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0.6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0.4 | 5/5 |
| 0.8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0.6 | 5/5 |
| 1.0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0.8 | 5/5 |
| 1.2 | 5 | 5 | 5 | 5 | 5 | 2 | 0 | 1.0 | 5/5 |
| 1.4 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1.2 | 5/5 |
| 1.6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1.2 | 5/5 |

Quan hệ thực nghiệm: W từ 0,6 tới 1,2 m cho l_d lớn nhất đạt 5/5 trên tuning lần lượt 0,4; 0,6; 0,8; 1,0 m, khớp **l_d,max ≈ W−0,2 m** trên lưới đã thử. Ở W = 1,4 và 1,6 m, mọi l_d tới 1,4 m đều đạt 5/5 nên chưa tìm thấy biên trên; công thức W−0,2 m chỉ là gợi ý thận trọng ở đây. Ô W = 1,0 m, l_d = 1,0 m (1/5) và W = 1,2 m, l_d = 1,2 m (2/5) cho thấy ảnh hưởng hình dạng từng seed.

Hình học minh họa: góc 90°, giả sử một cung tròn tiếp tuyến với hai đoạn tâm, mục tiêu đối xứng qua góc và cách robot L ≈ l_d. Alpha = 45°, R = L/(2 sin alpha) = L/√2. Giữa cung, độ lệch khỏi đoạn tâm gần nhất là e ≈ R(1−1/√2) = 0,2071 L. Điều kiện gần đúng: e + 0,2 ≤ W/2. Với W = 0,6 m, biên cho tâm là 0,1 m: l_d = 0,4 m cho e ≈ 0,0828 m, dư 0,0172 m; l_d = 0,6 m cho e ≈ 0,1243 m, vượt biên. Phù hợp xu hướng 5/5 so với 0/5 trong bảng. Đây không phải dự đoán chính xác quỹ đạo vì mục tiêu đổi mỗi bước, góc thực 60–110° và có giới hạn gia tốc.

`choose` ưu tiên số lượt tới đích, rồi thời gian TB lượt thành công, không tối thiểu CTE hay tối đa l_d. l_d chọn tăng 0,4 tới 1,2 m rồi giữ ở W = 1,6 m. W = 1,4 và 1,6 m chọn 1,2 m dù 1,4 m cũng đạt 5/5. Eval W = 0,6 m, l_d = 0,4 m có CTE rms trung vị 0,028 m và khoảng hở 0,014 m; W = 1,4 m, l_d = 1,2 m có 0,154 m và 0,081 m. Hai cấu hình khác nhau nên không tách riêng ảnh hưởng W khỏi l_d.

Quan hệ có thể sai khi đổi đường tham chiếu: bonus A* đã kiểm trực tiếp bên dưới. Tốc độ 0,8 m/s hoặc góc 120° cũng có thể thay biên vì giới hạn quay và hình học khác. Cách kiểm thêm: script riêng gọi phase_map cùng seed tuning, v_ref = 0,8 m/s, giữ nguyên lưới bắt buộc, so số lượt tới đích, CTE và khoảng hở từng ô. Thử nghiệm đổi tốc độ này chưa chạy.

## 4. Giới hạn

1. Chỉ là mô phỏng numpy 2D: robot tròn, unicycle 20 Hz có giới hạn gia tốc; không có trượt bánh hay sai số định vị. Va chạm kiểm sau mỗi bước, không phải chứng nhận liên tục trên robot thật.
2. Kết luận chính chỉ ở v_ref = 0,6 m/s; tốc độ thực giảm tại cua và gần đích. Có 5 seed tuning và 5 seed eval, nên 5/5 không đồng nghĩa xác suất thành công 100% trên mọi bản đồ.
3. Prior, lưới 0,05 m và góc 60–110° giới hạn kết luận. Bonus LiDAR coi vùng chưa thấy là trống, chỉ tích lũy hit, chưa có ray clearing/log-odds; hit nhiễu có thể bít đường. Xóa đĩa quanh đầu/đích bị chặn là quy tắc lab, không phải giải pháp an toàn thực tế.

Thảo luận diffusion planner: mô hình học vẫn sinh waypoint/quỹ đạo cho controller bám. Cơ chế cắt góc, giới hạn quay vẫn tồn tại nhưng các số TN A/B có thể đổi theo độ cong, khoảng hở và phân bố đường mới. Cần kiểm đường trên bản đồ đã làm phồng, độ cong, khoảng hở và tính khả thi theo vận tốc/gia tốc, rồi đánh giá vòng kín trên seed chưa dùng để chọn. Không mặc định diffusion loại bỏ lỗi bám hoặc kế thừa nguyên ranh giới đo được.

## 5. Bonus

### LiDAR tự dựng bản đồ và lập lại kế hoạch

Robot bắt đầu với lưới trống, 180 tia mỗi quét, tích lũy hit, làm phồng 0,25 m, lập A* lại mỗi 1 s. Pure pursuit l_d = 0,6 m, v_ref = 0,6 m/s, timeout 90 s, RNG riêng để tái lập.

| Nhiễu chuẩn (m) | Tới đích | Va chạm | Thời gian TB (s) | Khoảng hở nhỏ nhất (m) |
|---|---|---|---|---|
| 0.0 | 5/5 | 0/5 | 11.360 | 0.053 |
| 0.02 | 5/5 | 0/5 | 11.360 | 0.053 |
| 0.05 | 5/5 | 0/5 | 11.360 | 0.050 |
| 0.1 | 5/5 | 0/5 | 11.340 | 0.076 |

Cùng 5 seed tuning, l_d = 0,6 m, v_ref = 0,6 m/s: prior A* đạt 5/5, thời gian TB 11,430 s, khoảng hở 0,030 m; LiDAR không nhiễu đạt 5/5, 11,360 s, 0,053 m. So sánh thay cả nguồn bản đồ lẫn cơ chế replanning, không quy chênh lệch chỉ cho LiDAR. Nhiễu 0,1 m chưa gây lỗi trên 5 seed; không kết luận nhiễu cải thiện an toàn.

**Không có lượt hỏng trong 20 lượt quét nhiễu**, nên không thể phân tích một lượt hỏng LiDAR có thật theo rubric. Không chỉnh code hay chọn thêm seed để tạo lỗi theo ý muốn. Lượt biên hẹp nhất: seed 11576012495809775282, noise_std = 0,05 m, status = goal, min_clearance = 0,050167 m, n_replans = 10, map_hits = 815, thời gian 9,250 s. Đây là lượt thành công. Nguy cơ ngoài mẫu: hit nhiễu tích lũy chặn giả hoặc vùng chưa thấy còn trống. Tiêu chí bonus phân tích lượt hỏng LiDAR có thể chưa đủ bằng chứng để nhận trọn điểm.

### Đường A* thay tâm hành lang

Cùng 5 seed tuning, v_ref = 0,6 m/s; mỗi ô số lượt tới đích / 5:

| W (m) / l_d (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 |
|---|---|---|---|---|---|---|---|
| 0.6 | 5 | 0 | 0 | 0 | 0 | 0 | 0 |
| 0.8 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 1.0 | 5 | 2 | 0 | 0 | 0 | 0 | 0 |
| 1.2 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 1.4 | 5 | 3 | 1 | 0 | 0 | 0 | 0 |
| 1.6 | 5 | 4 | 1 | 0 | 0 | 0 | 0 |

W = 0,6 m, l_d = 0,4 m: đường tâm 5/5, A* 0/5 với 5 va chạm, khoảng hở nhỏ nhất −0,020244 m. Với A*, chỉ l_d = 0,2 m đạt 5/5 ở mọi W đã thử. W = 1,6 m, l_d = 0,4 m vẫn chỉ 4/5 so với 5/5 đường tâm. Giả thuyết: A* tối thiểu chiều dài nên bám gần góc trong của lưới làm phồng; pure pursuit cắt thêm góc và giảm biên an toàn. Số đo xác nhận ranh giới đổi; cần xem quỹ đạo để xác nhận đầy đủ cơ chế từng lượt.

### Biểu đồ

![Số lượt tới đích theo W và look-ahead](../../src/robot/figures/phase.png)

Nguồn `results/phase.csv`, split tuning; hai panel cùng thang màu 0–5, cùng v_ref = 0,6 m/s. Tái tạo từ src/robot bằng `python figures/plot.py`, cần matplotlib tùy chọn; không cần matplotlib để chạy thuật toán hay verify. PNG dưới 500 KB.

## 6. Giải thích code khi bảo vệ

- TODO 1–2: FK cộng vector khâu; IK dùng định luật cos. LiDAR đổi endpoint sang hệ thế giới theo yaw, làm phồng bằng đĩa Euclid. Xử lý sai số số thực ở đúng biên ô trước khi floor.
- TODO 3: A* dùng heap g+h, octile admissible trên 8 hướng; cấm chéo nếu một trong hai ô bên bị chặn. Truy parent từ đích về đầu, None khi không nối được.
- TODO 4: RRT* chỉ dùng rng, tiến tối đa step, chọn cha chi phí thấp qua cạnh trống, rewiring giảm chi phí và truyền delta xuống mọi hậu duệ. Cạnh dương ngăn rewiring tổ tiên qua hậu duệ tạo chu trình. Tiếp tục đủ n_iter sau lần chạm đích; cuối cùng chọn nút nối đích có tổng chi phí thấp nhất.
- TODO 5: cắt tắt hai waypoint khi đoạn trống, giữ hai đầu; không bảo đảm liên tục độ cong. Menger k = 2 cross(ab,bc)/(|ab||bc||ac|), có dấu trái/phải.
- TODO 6: idx chỉ tiến trong cửa sổ đường dài tối đa 2l_d, tránh nhảy sang đoạn quay lại gần chính nó. Nhắm điểm đầu cách robot ít nhất l_d, mục tiêu phía sau thì quay tại chỗ; kẹp w và giảm v cùng tỉ lệ để giữ bán kính quay.
- TODO 7: gọi unicycle_step mỗi bước, giảm tốc gần đích, dừng goal/collision/timeout; không gán pose trực tiếp để bỏ qua giới hạn mô phỏng.

## 7. Quy trình và tái lập

Windows, Python 3.11.9, numpy 2.4.6, pytest 9.2.0. `.venv` tại gốc repo, được gitignore. Chỉ sửa solution.py và thêm script/ảnh biểu đồ, báo cáo, kết quả sinh tự động; giữ nguyên simulator, experiments, run_all, verify, test.

Hai predict ghi trước thí nghiệm; chạy một lần `run_all.py all --astar --noise --mssv 2A202603728`. Giữ results/runs.csv, không sửa solution sau khi có kết quả, không dùng eval để chọn. verify --rerun chỉ đối chiếu, không ghi đè kết quả hay dự đoán.

Từ src/robot:

```powershell
..\..\.venv\Scripts\python.exe -m pytest -q
..\..\.venv\Scripts\python.exe verify.py --rerun
```

Kết quả kiểm tra cuối: `python -m pytest -q` đạt **17/17 test**, gồm bonus; `python verify.py --rerun` đạt **50/50 mục PASS**, không có FAIL. Các lần đối chiếu không thay đổi file kết quả thí nghiệm.

## Ghi nhận hỗ trợ

Dùng OpenAI Codex đọc/phân tích đề, triển khai TODO/bonus Robot, chạy kiểm thử/thí nghiệm, ghi dự đoán trước thí nghiệm, tạo biểu đồ và soạn báo cáo từ kết quả. Tham khảo tài liệu sẵn trong repo: README, RULES, RUBRIC, SUBMISSION, world.py, experiments.py, tests, docs/READING.md. Học viên cần tự đọc và giải thích code khi bảo vệ, đối chiếu phạm vi dùng AI theo thông báo Key Coach. Không khẳng định đã thảo luận nhóm hay thực hiện thử nghiệm ngoài các lệnh được ghi.

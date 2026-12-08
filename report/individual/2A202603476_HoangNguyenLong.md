# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Hoàng Nguyên Long  ·  MSSV: 2A202603476  ·  Ngày: 08/12/2026

Số liệu lấy từ `results.json`, `results/*.csv`, `results/ground_choice.json` và các tệp kết quả Bonus A (`results/depth_hf.json`, `results/depth_hf_metric.json`, `results/tum_hf.json`).

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh (`lsq_depth`): `xyz_median_m` = 0.1503 m, `xyz_p95_m` = 0.6909 m (predictor `noisy`, 69.870 pixel hợp lệ, `roundtrip_max_error_m` = 0.0 m).

- **Sai số 3D tối đa của 95% điểm:** Với 95% số điểm 3D tái tạo từ ảnh depth của predictor `noisy` sau căn chỉnh, sai số Euclid so với vị trí thật không vượt quá **0.6909 m** (~69,1 cm), trong khi sai số trung vị là **0.1503 m** (~15,0 cm). Đuôi `p95` lớn hơn trung vị hơn 4,5 lần và quan trọng hơn nhiều cho an toàn robot vì va chạm thường xảy ra tại nhóm 5% điểm sai lệch lớn nhất (chủ yếu ở vùng xa hoặc rìa ảnh nơi độ dài tia $\|( (u-c_x)/f_x, (v-c_y)/f_y, 1 )\|$ lớn hơn 1).
- **Vì sao phải nhân median scaling khi chấm:** Predictor `noisy` có độ sâu bị lệch thang đo toàn cục (×0.8) kèm nhiễu 5%. Ở hàng `none`, sai số bị chi phối hoàn toàn bởi lệch tỉ lệ (`AbsRel = 0.2000`, `RMSE = 1.1610 m`, `δ1 = 0.4993`). Khi nhân với `scale = median(gt)/median(pred) = 1.2671`, sai số lệch tỉ lệ toàn cục bị triệt tiêu và chỉ số phản ánh đúng chất lượng hình học tương đối của dự đoán (`AbsRel` giảm xuống `0.0419`, `RMSE` còn `0.2994 m`, `δ1` đạt `1.0000`).
- **Vì sao số sau median scaling không phải độ chính xác khi chạy thật:** Median scaling cần biết **toàn bộ ground-truth depth (`gt`)** của khung hình để tính `scale`, điều không tồn tại khi robot vận hành thực tế. Nếu không có cảm biến phụ trợ (LiDAR/ToF/stereo) hoặc đã hiệu chuẩn thang đo trước, độ chính xác thực tế khi chạy độc lập chính là hàng `none` (`AbsRel = 0.2000`, sai khoảng 20% khoảng cách).

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

- **Vì sao `lsq_disparity` tốt hơn hẳn:** Predictor `relative` (tương tự MiDaS / Depth Anything V2 bản relative) xuất ra **inverse depth (disparity)** dạng $d_{\text{pred}} = a / z + b$ với hệ số tỉ lệ $a$ và độ dời $b$ chưa biết (vì mô hình được huấn luyện bằng hàm mất mát bất biến affine trên disparity). Khi đảo ngược $1/d_{\text{pred}}$ sang không gian depth, phép biến đổi $z = 1 / (s \cdot d_{\text{pred}} + t)$ là **phi tuyến** theo $1/d_{\text{pred}}$ nên không thể biểu diễn bằng nhân tỉ lệ (`median`, `AbsRel = 0.1222`) hay phép biến đổi tuyến tính trên depth (`lsq_depth`, `AbsRel = 0.0786`). Chỉ khi hồi quy bình phương tối thiểu trực tiếp trong không gian disparity ($s \cdot d_{\text{pred}} + t \approx 1 / z_{\text{gt}}$, tìm được `scale = 0.3297`, `shift = -0.0635`) rồi mới nghịch đảo về depth thì sai số hệ thống mới bị loại bỏ hoàn toàn (`AbsRel = 0.0397`, `RMSE = 0.2804 m`, `δ1 = 1.0000`, `xyz_p95_m = 0.6856 m`).
- **Mô hình metric cần căn chỉnh thế nào:** Mô hình metric đã dự đoán trực tiếp theo đơn vị mét nên **không** cần khớp trong không gian disparity. Khi đánh giá cần báo cáo hàng `none` (phản ánh độ chính xác dùng được ngay khi không có GT); nếu mô hình chỉ bị lệch thang đo cố định do khác tiêu cự/miền dữ liệu, chỉ cần `median` scaling hoặc căn chỉnh tuyến tính đơn giản theo depth bằng vài điểm neo thật.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, trung bình trên seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98% | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54% | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76% | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88% | 0.0399 | 0.6944 |

- **Mật độ thấp nhất chấp nhận được:** Trên dữ liệu mô phỏng này, ngay cả ở mật độ thấp nhất là **mỗi 24 hàng, mỗi 2 cột (1.88% pixel, khoảng 1.440 điểm neo)**, `AbsRel` chỉ tăng `0.0002` (`0.0397` → `0.0399`) và `xyz_p95_m` gần như không đổi (`0.6929` → `0.6944 m`). Do chỉ cần ước lượng 2 tham số toàn cục `(s, t)` và nhiễu giả lập độc lập theo pixel, mức **1.88% pixel** đã hoàn toàn chấp nhận được.
- **Vì sao kết luận có thể không giữ trên dữ liệu thật:** Trên robot thật, tia LiDAR không phân bố đều mà tập trung theo dải góc dọc hẹp (chủ yếu ở mặt đường và vùng ngang), lệch thời gian đồng bộ/hiệu chuẩn ngoại tham số giữa LiDAR–camera gây nhiễu tương quan mạnh tại mép vật, đồng thời sai số của mô hình depth đơn ảnh thực tế không còn tuyến tính đồng nhất trên toàn khung hình (méo cục bộ ở nền/vật thể). Vì vậy trên dữ liệu thật cần mật độ neo cao hơn và cần bộ lọc ngoại lai (như RANSAC) khi khớp `(s, t)`.

## 3. Ngưỡng mặt đường

Số liệu trung bình trên 5 seed tuning (`0–4`) từ `results/sweep.csv` (với cùng `threshold`, các chỉ số tách mặt đường không phụ thuộc `eps`):

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.10 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.20 | 0.9957 | 0.0759 | 0.5866 |
| 0.30 | 0.9999 | 0.1291 | 0.9798 |

- **Nhận xét đánh đổi:** Khi tăng `threshold` từ `0.10 m` lên `0.30 m`, mặt phẳng RANSAC bao trùm tốt hơn độ cong nhẹ và độ gồ ghề của mặt đường nên `ground_recall` tăng từ `0.9665` lên `0.9999` (giảm mạnh các cụm điểm mặt đường sót lại gây false positive). Tuy nhiên, đánh đổi trực tiếp là các điểm sát mặt đất bị "ăn" vào lớp mặt đường: `object_points_lost` tăng gần 5 lần (`0.0270` → `0.1291`), đặc biệt **`low_obstacle_points_lost` tăng vọt từ `0.2286` lên `0.9798`** vì các vật cản thấp chỉ cao `0.20–0.35 m`, nên ngưỡng `0.30 m` xóa gần như toàn bộ (98%) điểm của chúng.
- **Ngưỡng chấp nhận được cho robot phải tránh vật thấp:** Ngưỡng **`0.15 m`** (hoặc tối đa **`0.20 m`** nếu ưu tiên giảm báo động giả từ mặt đường cong) là vùng chấp nhận được. Cụ thể, ở `0.15 m`, `ground_recall` đã đạt `0.9883` trong khi vẫn giữ lại hơn 56% điểm vật cản thấp (`low_obstacle_points_lost = 0.4390`); ở `0.20 m`, `ground_recall` đạt `0.9957` và vẫn còn hơn 41% điểm vật cản thấp (`0.5866`). Tuyệt đối **không chọn `0.30 m`** dù F1 cao nhất vì robot gần như "mù" trước vật cản thấp.

## 4. DBSCAN và box

- **Vì sao số box mỗi khung lớn hơn nhiều so với số box nhãn:** Ở cấu hình mặc định trên seed 5–9 (`threshold = 0.15, eps = 0.6`), pipeline sinh trung bình **38.2 box/khung** so với chỉ **9.2 box nhãn/khung** (khiến precision chỉ đạt `0.1937` dù recall đạt `0.8043`). Nguyên nhân chính gồm: (1) cảnh chứa nhiều vật thể **không có nhãn** nhưng vẫn có điểm LiDAR như cột, tường dài và vật cản thấp — tất cả đều tạo thành cụm và bị tính là false positive; (2) phần điểm mặt đường còn sót lại do mặt đường cong (`1 - ground_recall ≈ 1.0–3.3%`) tạo thêm nhiều cụm nhỏ giả; (3) các vật thể lớn như tường hoặc xe ở xa có thể bị tách thành nhiều cụm con.
- **Khi nào DBSCAN gộp hai vật hoặc tách một vật:**
  - **Gộp hai vật (under-segmentation):** Xảy ra khi `eps` quá lớn so với khoảng cách giữa hai vật đứng gần nhau (ví dụ người đi bộ đứng gần ô tô, hoặc hai xe đỗ sát nhau), hoặc khi điểm mặt đường chưa tách hết làm "cầu nối" nối hai vật thể thành một thành phần liên thông.
  - **Tách một vật (over-segmentation):** Xảy ra khi `eps` quá nhỏ (ví dụ `eps = 0.4 m` trên seed 0–4 làm recall tụt xuống `0.6316` so với `0.7105–0.7368` ở `eps = 0.6–0.8 m`) so với khoảng cách giữa các vòng tia LiDAR trên bề mặt vật ở xa, hoặc khi vật thể bị che khuất một phần ở giữa.
- **Cách thay đổi `eps` theo khoảng cách:** Mật độ điểm LiDAR giảm theo khoảng cách $r$ (khoảng cách ngang giữa hai tia kề nhau tỉ lệ tuyến tính với $r$: $\Delta s \approx r \cdot \Delta\theta$, với $\Delta\theta = 0.4^\circ$ thì ở $r = 30\text{ m}$ khoảng cách góc đã là $\approx 0.21\text{ m}$, và khoảng cách dọc giữa các vòng tia còn lớn hơn). Vì vậy không nên dùng một `eps` hằng số cố định; **`eps(r)` nên tăng dần theo khoảng cách $r$** (ví dụ `eps(r) = eps_0 + k * r`, chẳng hạn nhỏ ~`0.35–0.45 m` ở vùng gần `< 10 m` để không gộp người/xe gần nhau, và tăng lên ~`0.8–1.2 m` ở vùng xa `25–40 m` để không làm đứt gãy vật thể thưa điểm).

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

*(Cấu hình `numDisparities = 32, blockSize = 7` được chọn trên seed tuning `0–4` với độ phủ `0.8922 >= 0.8`, `xyz_p95_m = 0.6845 m` nhỏ nhất, `AbsRel = 0.0435`, tương ứng độ sâu tối thiểu đo được $z_{\min} = f \cdot B / 32 = 207.85 \times 0.12 / 32 = 0.7794\text{ m}$.)*

| TUM (8 khung thật) | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1455 / 0.1416 m | 0.0917 / 0.0537 m | 0.0718 / 0.0329 m |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 m | 0.0811 / 0.1179 m | 0.0639 / 0.0718 m |

- **Vì sao ảnh không kết cấu hỏng với SGBM:** Stereo SGBM so khớp khối pixel (block matching) dọc theo hàng ảnh để tìm độ lệch disparity. Trên các bề mặt màu phẳng không có kết cấu, mọi cửa sổ lân cận đều có cường độ sáng giống hệt nhau nên chi phí so khớp bị mơ hồ (không có cực tiểu rõ rệt), dẫn đến bộ lọc `uniquenessRatio` loại bỏ nhiều pixel (độ phủ tụt từ `0.8935` xuống `0.7721`) hoặc ghép sai sang vị trí khác làm disparity sai lệch nặng (`AbsRel` tăng gần 7 lần lên `0.2884`, `xyz_p95_m` vọt từ `0.6708 m` lên `4.7306 m`).
- **Vì sao RMSE và `xyz_p95` xếp hạng `nearest`/`linear` ngược nhau trên TUM, và robot nên tin chỉ số nào:**
  - Trên các bề mặt trơn liên tục (bàn, tường), nội suy `linear` khớp độ dốc tốt hơn nhiều so với bậc thang của `nearest`, nên `RMSE` và `xyz_median_m` của `linear` luôn thấp hơn (`RMSE`: `0.0639` vs `0.0718 m` ở 10%).
  - Ngược lại, tại **mép vật thể (depth discontinuities)** nơi độ sâu nhảy bậc giữa tiền cảnh và hậu cảnh, `linear` nội suy bắc cầu qua khoảng không tạo ra các **điểm "bay" (flying pixels)** nằm lơ lửng giữa hai vật thể; các điểm sai rất lớn này kéo đuôi phân vị thứ 95 (`xyz_p95_m`) của `linear` cao **gấp ~2 lần** `nearest` ở mọi mật độ (`0.2621` vs `0.1416 m` ở 1%; `0.1179` vs `0.0537 m` ở 5%; `0.0718` vs `0.0329 m` ở 10%).
  - **Robot nên tin `xyz_p95_m` (và ưu tiên bảo toàn biên như `nearest` hoặc lọc mép)** hơn `RMSE`, vì điểm "bay" trong không gian trống làm bản đồ vật cản xuất hiện chướng ngại vật ảo (phanh gấp/kẹt đường) hoặc làm mờ ranh giới vật thật gây va chạm.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.20 | 0.8 | 0.3558 | 0.8043 | 0.4933 | 0.6321 |

*(Tham chiếu thêm: cấu hình có F1 cao nhất trên seed 0–4 là `threshold = 0.30, eps = 0.8` đạt F1 `0.5045` trên seed 0–4 và `0.6116` trên seed 5–9, nhưng `low_obstacle_points_lost` lên tới `0.9798` trên seed 0–4 và `0.9237` trên seed 5–9. Kết quả đối chiếu cho cấu hình tự chọn `threshold = 0.20, eps = 0.8` được lưu tại `results/ground_choice.json`.)*

- **Lý do chọn (`threshold = 0.20`, `eps = 0.8`):**
  - Quan sát trên tập tuning (seed `0–4`), nếu chỉ tối đa hóa F1 thì sẽ chọn `threshold = 0.30, eps = 0.8` (F1 `0.5045`), nhưng thiết lập này xóa gần như toàn bộ điểm vật cản thấp (`low_obstacle_points_lost = 0.9798`), không an toàn cho robot vận hành.
  - Chọn **`threshold = 0.20, eps = 0.8`** trên seed `0–4` đạt recall cao nhất bằng với ngưỡng `0.30` (`R = 0.7368`), `mean_iou = 0.4779`, `ground_recall = 0.9957`, giảm mạnh số box giả (`26.0` box/khung so với `41.8` ở mặc định) và tăng F1 từ `0.2186` lên `0.3333`, trong khi vẫn giữ lại được hơn 41% điểm vật cản thấp (`low_obstacle_points_lost = 0.5866`).
  - Khi đánh giá độc lập trên tập giữ lại (seed `5–9`), cấu hình này giữ nguyên `recall = 0.8043`, nâng `precision` từ `0.1937` lên `0.3558` và `F1` từ `0.3122` lên **`0.4933`** (`mean_iou = 0.4911`, giảm từ `38.2` xuống `20.8` box/khung), đồng thời tránh được việc mất 92,4% điểm vật cản thấp như ở `threshold = 0.30`.
- **Rủi ro khi chuyển sang dữ liệu thật (KITTI / VinFast):**
  1. **Mặt đường thật không phẳng toàn cục:** Đường thật có dốc thay đổi, vỉa hè, gờ giảm tốc và giao lộ nghiêng. Một mặt phẳng RANSAC duy nhất trên toàn bộ khung 40 m sẽ gán nhầm lề đường/dốc là vật cản hoặc ngược lại xóa mất người/vật thấp ở vùng lõm (cần các phương pháp tách mặt đường phân vùng như Patchwork++).
  2. **Box thẳng trục (axis-aligned) và thiếu phân loại:** `cluster_boxes` tạo box `yaw = 0` nên bao lỏng các ô tô xoay góc (làm giảm mạnh BEV IoU), đồng thời DBSCAN không phân biệt được ô tô/người với tường, cây, cột hay hàng rào — dẫn đến nhiều false positive khi triển khai thực tế nếu không có bước lọc hình học hoặc detector học sâu.

## Bonus (nếu làm)

**Bonus A — Đánh giá mô hình Depth Anything V2 (Relative và Metric Indoor) trên ảnh MuJoCo và ảnh thật TUM RGB-D.**

### A1. So sánh trên ảnh MuJoCo (seed 0, `results/depth_hf.json` và `results/depth_hf_metric.json`)

| Mô hình | Căn chỉnh | AbsRel | RMSE (m) | δ1 | xyz_median (m) | xyz_p95 (m) |
|---|---|---|---|---|---|---|
| `Depth-Anything-V2-Small-hf` (relative) | none | 1.0694 | 13.0733 | 0.0416 | — | — |
| `Depth-Anything-V2-Small-hf` (relative) | median | 2.3099 | 34.4841 | 0.2754 | — | — |
| `Depth-Anything-V2-Small-hf` (relative) | lsq_depth | 0.7322 | 2.7266 | 0.2227 | — | — |
| `Depth-Anything-V2-Small-hf` (relative) | **lsq_disparity** | **0.0661** | **0.4379** | **0.9979** | **0.2911** | **0.9946** |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` (metric) | **none** | **0.2489** | **1.0621** | **0.4346** | — | — |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` (metric) | median | 0.1267 | 1.1110 | 0.7056 | — | — |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` (metric) | lsq_depth | 0.1394 | 0.6602 | 0.8833 | 0.6137 | 1.1020 |
| `Depth-Anything-V2-Metric-Indoor-Small-hf` (metric) | lsq_disparity | 0.1625 | 1.2787 | 0.6777 | — | — |

- **Giải thích khác biệt so với predictor giả lập và giữa 2 mô hình:**
  1. Với bản **relative**, khi chưa căn đúng không gian (`none`, `median`, `lsq_depth`), sai số cực lớn (`AbsRel` từ `0.7322` tới `2.3099`, `median` thậm chí tệ hơn `none` vì độ dời `shift` chưa biết trên disparity bị phóng đại khi nghịch đảo). Sau khi căn `lsq_disparity`, mô hình đạt `AbsRel = 0.0661`, `δ1 = 0.9979`, `xyz_p95 = 0.9946 m` — rất ấn tượng trên ảnh render màu phẳng, dù vẫn cao hơn predictor giả lập `relative` (`AbsRel = 0.0397`, `xyz_p95 = 0.6856 m`) vì mô hình học sâu có sai số cấu trúc thật do khoảng cách miền (domain gap) giữa ảnh thực tế lúc huấn luyện và ảnh MuJoCo không kết cấu.
  2. Với bản **Metric-Indoor**, ưu điểm lớn nhất là **dùng được ngay không cần GT** ở hàng `none` (`AbsRel = 0.2489`, `RMSE = 1.0621 m`, tốt hơn hẳn bản relative chưa căn chỉnh `AbsRel = 1.0694`). Khi căn bằng `median` (`scale = 0.7532`), `AbsRel` giảm còn `0.1267` (tốt hơn `lsq_disparity` `0.1625`), đúng với lý thuyết rằng mô hình metric không nên căn trong disparity. Tuy nhiên trên cảnh MuJoCo tổng hợp này, bản metric có độ lệch hệ thống lớn hơn bản relative đã căn (`lsq_depth` `AbsRel = 0.1394` vs `0.0661`) vì đầu ra metric phụ thuộc mạnh vào kích thước vật thể quen thuộc trong ảnh phòng thật (như cửa, bàn ghế), trong khi cảnh MuJoCo chỉ gồm khối hình học cơ bản màu phẳng.

### A2. Căn chỉnh Depth Anything V2 bằng điểm depth thưa trên ảnh thật TUM (`results/tum_hf.json`)

| Tỉ lệ điểm neo | Phương pháp | AbsRel | RMSE (m) | δ1 | xyz_median (m) | xyz_p95 (m) |
|---|---|---|---|---|---|---|
| 1 % | nearest | 0.0281 | 0.1455 | 0.9790 | 0.0118 | 0.1416 |
| 1 % | linear | 0.0302 | 0.1268 | 0.9726 | 0.0066 | 0.2621 |
| 1 % | **hf_sparse_aligned** | **0.0399** | **0.1328** | **0.9838** | **0.0286** | **0.2806** |
| 5 % | nearest | 0.0126 | 0.0917 | 0.9918 | 0.0051 | 0.0537 |
| 5 % | linear | 0.0146 | 0.0811 | 0.9897 | 0.0029 | 0.1179 |
| 5 % | **hf_sparse_aligned** | **0.0399** | **0.1336** | **0.9826** | **0.0282** | **0.2826** |
| 10 % | nearest | 0.0088 | 0.0718 | 0.9949 | 0.0036 | 0.0329 |
| 10 % | linear | 0.0102 | 0.0639 | 0.9937 | 0.0023 | 0.0718 |
| 10 % | **hf_sparse_aligned** | **0.0399** | **0.1346** | **0.9820** | **0.0278** | **0.2868** |

- **Nhận xét:**
  - `hf_sparse_aligned` gần như **bất biến theo mật độ điểm neo** (`AbsRel ≈ 0.0399`, `RMSE ≈ 0.1328–0.1346 m`, `xyz_p95 ≈ 0.2806–0.2868 m` ở cả 1%, 5% và 10%), vì chỉ 1% pixel (~570 điểm) đã dư để ước lượng chính xác 2 tham số toàn cục `(s, t)` — sai số còn lại là sai số nội tại của mô hình đơn ảnh.
  - Ở mật độ rất thưa (**1%**), `hf_sparse_aligned` đạt `δ1 = 0.9838` cao hơn cả `nearest` (`0.9790`) và `linear` (`0.9726`), và có `RMSE` (`0.1328 m`) thấp hơn `nearest` (`0.1455 m`), cho thấy giá trị của tri thức hình học học sâu khi phép đo depth rất thưa.
  - Khi mật độ tăng lên **5%–10%**, nội suy trực tiếp (`nearest` / `linear`) tận dụng được dữ liệu đo cục bộ dày đặc nên cải thiện nhanh chóng (`nearest` đạt `AbsRel = 0.0088`, `xyz_p95 = 0.0329 m` ở 10%), vượt xa căn chỉnh affine toàn cục của Depth Anything V2.

## Dùng AI

Tôi đã sử dụng trợ lý AI (Antigravity) để rà soát cấu trúc đề bài, hỗ trợ hoàn thiện và kiểm tra logic toán học cho các hàm TODO 1–9 trong `src/robot/perc3d/`, tổng hợp số liệu từ các tệp `results.json` / `results/*.csv` và rà soát diễn đạt báo cáo. Tôi đã tự chạy toàn bộ test, thí nghiệm bắt buộc, thí nghiệm Bonus A và hiểu rõ cơ chế của từng dòng code cũng như ý nghĩa các số đo trong báo cáo.

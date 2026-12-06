# ADR-035: KISS-ICP là baseline thứ ba của PF-04 (chỉ LiDAR, chỉ để đánh giá, công cụ chạy tay)

- Trạng thái: đề xuất
- Ngày: 2026-12-06
- Liên quan: ADR-010 (baseline so sánh, định dạng TUM), ADR-003 (`eval/` không link core), ADR-032 (extra cài vào thư mục riêng)
- Bổ sung cho ADR-010, mục "Baseline so sánh": thêm KISS-ICP bên cạnh FAST-LIO2 và LIO-SAM.

## Bối cảnh

PF-04 (`docs/Test_CI_CD.md`) so hệ của dự án với các hệ khác trên cùng dữ liệu, ghi bảng kết quả, không chặn merge, chạy tay. ADR-010 chọn FAST-LIO2 và LIO-SAM, chạy trong container riêng; đến nay chưa baseline nào được nối vào, và chưa có bộ chuyển UrbanNav (`tools/convert_urbannav.py`).

Chủ dự án quyết định thêm KISS-ICP (Vizzo và cộng sự, RA-L 2023, <https://github.com/PRBonn/kiss-icp>, giấy phép MIT). KISS-ICP là odometry chỉ dùng LiDAR: ICP point-to-point lên bản đồ voxel cục bộ, deskew theo vận tốc hằng, ngưỡng thích nghi. Không có IMU, bánh xe, GNSS hay loop closure. Nó có gói Python trên PyPI (bánh xe dựng sẵn, không cần ROS), nên chạy được ngay trên bag MCAP đã bridge, khác với FAST-LIO2 và LIO-SAM vốn cần ROS 1 hoặc nhánh ROS 2 trong container.

## Quyết định

1. **Chỉ để đánh giá.** KISS-ICP không vào `core/`, `ros2_node/`, `bench/` hay `eval/`. Wrapper là `tools/kiss_icp_baseline.py` (công cụ trong `tools/` như `loop_eval.py`, vì nó đọc bag chứ không chỉ file TUM). Gói được ghim `kiss-icp==1.3.0` trong extra tuỳ chọn `baseline` của `pyproject.toml`; trên máy dev cài vào một thư mục riêng (`pip install --target`, như ADR-032), vì gói kéo numpy 2.
2. **Không vào CI mặc định.** `ci.yml` cài `.[dev,eval]`, không cài `baseline`. Test của wrapper (`tests/python/test_kiss_icp_baseline.py`: đổi khung, thời điểm cuối scan, ghi TUM) không import `kiss_icp`, nên chạy trong CI hiện có. Bản thân KISS-ICP chạy tay, như PF-04.
3. **Cùng dữ liệu, cùng thước đo.** Đầu vào là bag đã bridge (bộ topic chuẩn, ADR-011 mục 6): cloud `/lidar/points` (khung `l`, trường `t`) và `/tf_static`. Điểm không hữu hạn bị bỏ. ATE do `mss_eval.ate.align` (căn chỉnh SE(3) không scale, ghép stamp trong 2,5 ms); RPE10, RPE50 là RPE tịnh tiến của trình khám phá (`mss_explorer.metrics.rpe_t`) trên cùng các cặp đã căn. Không dùng ATE/RPE riêng của KISS-ICP.
4. **Khung và thời gian.** KISS-ICP trả `T_l0_lk`; wrapper ghi `T_w_b(k) = T_b_l · T_l0_lk · T_b_l⁻¹` (`w` là thân tại scan đầu), với `T_b_l` lấy từ `/tf_static` của bag (hình học của dữ liệu, như bridge dùng). Không đổi khung thì cánh tay đòn LiDAR (0,51 m trên robot mô phỏng) làm sai số không bị phép khớp SE(3) loại bỏ. KISS-ICP 1.3.0 deskew mọi điểm về điểm cuối của scan, nên pose k mang stamp `header.stamp + max(t)` trên các điểm đã đưa vào: thời điểm cuối scan, cùng khoá mà `mss_bench` dùng cho `est.tum`. Stamp giữ int64 ns.
5. **Tham số.** Mặc định của KISS-ICP (`max_range` 100 m, voxel = `max_range / 100` = 1 m, deskew bật), trừ `min_range` 0,5 m bằng `preprocess.min_range_m` của `config/default.yaml` (loại điểm trên thân robot). Mọi giá trị đã dùng được ghi vào `kiss_icp.json`. Kết quả với tham số khác được báo cùng, không thay mặc định để "thắng".
6. **Mọi bảng PF-04 ghi rõ** "KISS-ICP: odometry chỉ LiDAR, không IMU, không loop closure" và so với cả cấu hình gần nhất của hệ ta (LiDAR + IMU, tắt bánh xe, GNSS, loop) lẫn cấu hình tham chiếu của kịch bản.

## Phương án đã cân nhắc

| Phương án | Điểm cộng | Vì sao không chọn |
| --- | --- | --- |
| Node ROS 2 của KISS-ICP trong container | Giống cách chạy FAST-LIO2/LIO-SAM | Cần ảnh ROS 2 riêng và phát lại bag theo thời gian thực; kết quả phụ thuộc tốc độ phát; gói Python cho cùng thuật toán |
| `kiss_icp_pipeline --dataloader rosbag` có sẵn | Không cần wrapper | Stamp lấy từ log time của bag, không phải `header.stamp`; TUM in 4 chữ số thập phân; pose ở khung LiDAR, không phải thân |
| Đưa KISS-ICP vào job CI riêng | Tự động | PF-04 vốn chạy tay, dữ liệu (bản ghi Gazebo, UrbanNav) không nằm trong CI; thêm thời gian CI không đổi được quyết định nào |

## Hệ quả

- PF-04 có một baseline chạy được ngay trên mọi bản ghi mô phỏng, khoảng 5 ms mỗi scan trên máy bàn (một luồng Python gọi lõi C++ của KISS-ICP).
- Số của KISS-ICP chỉ so được trên cùng bag và cùng `gt.tum`; hệ ta còn có IMU (và tuỳ cấu hình bánh xe, loop), nên khoảng cách đo được là của cả hệ, không phải của riêng scan matching.
- UrbanNav vẫn cần `tools/convert_urbannav.py` (ADR-010) trước khi PF-04 chạy được trên dữ liệu thật; FAST-LIO2 và LIO-SAM vẫn chưa được nối.

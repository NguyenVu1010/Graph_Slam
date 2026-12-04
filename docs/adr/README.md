# Architecture Decision Records

Mỗi ADR ghi một quyết định kỹ thuật: bối cảnh, lựa chọn, phương án đã loại và hệ quả. Một file một quyết định, đánh số tăng dần, viết theo `000-template.md`. Khi đổi ý, viết ADR mới thay thế ADR cũ và đổi trạng thái của ADR cũ thành "thay thế bởi ADR-xxx", không sửa nội dung cũ.

Bắt buộc có ADR trước khi: thêm phụ thuộc, đổi build system, đổi quy ước khung toạ độ hoặc nhiễu, thêm module mới, hoặc đi ngược một ADR đã chấp nhận (xem `CONTRIBUTING.md`).

## Danh mục

| ADR | Quyết định | Trạng thái |
| --- | --- | --- |
| [001](001-language.md) | Ngôn ngữ: C++17 cho lõi, Python cho công cụ và đánh giá | Đề xuất |
| [002](002-build-and-docker.md) | Build: CMake + colcon, Docker đa kiến trúc amd64/arm64 | Đề xuất |
| [003](003-layered-architecture.md) | Kiến trúc phân lớp: lõi C++ không phụ thuộc ROS, adapter ROS 2 mỏng | Đề xuất |
| [004](004-estimator-loosely-coupled-isam2.md) | Estimator: LiDAR factor loosely coupled trong iSAM2 cho giai đoạn 1 | Đề xuất |
| [005](005-threading-and-realtime.md) | Mô hình luồng và thời gian thực | Đề xuất |
| [006](006-math-libraries.md) | Thư viện toán và tối ưu: Eigen, Sophus, GTSAM 4.2 | Đề xuất |
| [007](007-voxel-hash-map.md) | Cấu trúc bản đồ: voxel hash map | Đề xuất |
| [008](008-yaml-config.md) | Cấu hình: YAML là nguồn tham số duy nhất | Đề xuất |
| [009](009-testing-and-ci.md) | Kiểm thử và CI: GoogleTest, test Jacobian bằng sai phân, regression ATE | Đề xuất |
| [010](010-data-and-evaluation.md) | Dữ liệu và đánh giá: rosbag2 MCAP, quỹ đạo định dạng TUM, evo | Đề xuất |
| [011](011-simulation.md) | Mô phỏng: Gazebo Harmonic + ROS 2 Jazzy, mô hình nhiễu và báo cáo nhiễu | Đề xuất |
| [012](012-fpga-time-sync.md) | Đồng bộ thời gian phần cứng bằng FPGA (chờ thông tin phần cứng) | Đề xuất |
| [013](013-build-layout.md) | Bố cục build cụ thể: target theo module, GTSAM chỉ trong backend, option CMake | Chấp nhận |
| [014](014-bench-dataset-format.md) | Định dạng dữ liệu cho bench: nhị phân phẳng `mssdata` chuyển từ bag MCAP | Chấp nhận |
| [015](015-imu-factor-custom-preintegration.md) | IMU vào graph bằng factor preintegration 9x9 tự viết (thay câu `CombinedImuFactor` của ADR-004), loop dùng kernel Cauchy | Chấp nhận |
| [016](016-map-correction-after-loop-closure.md) | Sửa bản đồ sau loop closure: kho keyframe là nguồn sự thật, `VoxelMap` là cache dựng lại được (`clear()`, khoá `map.window_keyframes`…) | Chấp nhận |
| [017](017-single-thread-estimator-data-flow.md) | Luồng dữ liệu estimator đơn luồng: `EstimatorCore` sau hàng đợi, cắt IMU bằng mẫu nội suy, chuyển trước mẫu IMU phủ cuối scan, chỉ keyframe vào bản đồ | Đề xuất |
| [018](018-backend-determinism-tbb.md) | `deterministic: true` giới hạn TBB của backend về một luồng (`BackendConfig::single_thread`, `tbb::global_control` giữ đến hết tiến trình) | Đề xuất |
| [019](019-gnss-frame-variable.md) | `T_e_w` là một biến của graph dùng chung cho mọi factor GNSS (`backend.gnss_frame_variable`, prior nghiêng chặt), thay cho `T_e_w` cố định trong từng factor | Đề xuất |
| [020](020-static-gravity-direction-factor.md) | Hướng trọng lực của cửa sổ tĩnh vào keyframe 0: factor chỉ hướng (`backend.static_gravity_factor`, nhiễu x2), cổng đứng yên (bật); kiểm tra nhất quán innovation đã đánh giá và tắt, `InitState` thêm thống kê cửa sổ | Đề xuất |
| [021](021-relative-factor-decoupled.md) | Factor tương đối LiDAR và loop mặc định `decoupled` (`backend.relative_factor`): phần dư tịnh tiến và quay tách riêng, đúng chart của hiệp phương sai scan matching; `between`, `se3_exact` giữ để so sánh | Đề xuất |
| [022](022-gnss-prealign-fixes.md) | Fix GNSS nhận trước khi căn chỉnh (cả fix tĩnh của cửa sổ khởi tạo IMU, vào keyframe 0) thành factor trên keyframe gần nhất sau khi căn chỉnh (`gnss.attach_prealign_fixes`, mặc định tắt) | Đề xuất |
| [023](023-gnss-yaw-from-track.md) | Yaw của `T_e_w` từ hướng vết GNSS so với hướng thân xe (`gnss.align_yaw_from_track`, mặc định tắt), chiều chạy từ dấu tốc độ bánh xe, cổng rẽ 45°, kẹp dưới phương sai fix; căn chỉnh khi sigma yaw ≤ 3°, vết ≥ 5 m, độ nhất quán ≥ 0,5. Bổ sung 2b: sigma ≤ 6°, đoạn rẽ lấy hướng từ đường đi của bánh xe (theo `T_b_o`), đối chiếu bánh xe với GNSS, vết tối thiểu 3 m khi mọi đoạn có bánh xe | Đề xuất |
| [024](024-ros2-interface.md) | Giao diện ROS 2 của `mss_node`: 4 topic vào (tên là tham số ROS, QoS best effort), `/mss/odometry`, `/mss/path`, TF `map → base_link` không có `odom`, `/mss/map` 1 Hz transient local; executor một luồng, timer gọi `run_once()`; stamp không tăng thì bỏ và đếm | Đề xuất |
| [025](025-gnss-aligner-yaw-sigma.md) | `GnssAligner` báo sigma yaw dự đoán (từ hiệp phương sai fix khai báo, phía w coi là đúng) và, với `gnss.align_check_yaw_sigma` (mặc định bật từ G13), chờ đến khi sigma ≤ `gnss.align_yaw_max_sigma_deg`; sigma không vào prior của `E` | Đề xuất |
| [026](026-loop-closure.md) | Loop closure: ứng viên theo bán kính trên pose đã tối ưu, yaw từ Scan Context (cục bộ, không tìm toàn cục), xác minh ICP point-to-plane trên submap với cổng hiệu chỉnh, độ khớp trên điểm cấu trúc và suy biến, hiệp phương sai Hessian có sàn, factor tương đối bọc Cauchy, chạy đơn luồng lúc keyframe (`loop_closure.enabled`, mặc định tắt) | Đề xuất |
| [027](027-imu-level-start.md) | Khởi tạo IMU "đứng bằng" (`imu.init_level_start`, mặc định tắt): roll, pitch ban đầu bằng 0 và độ lệch của cửa sổ tĩnh là bias gia tốc, thay cho nghiêng `b / g` mà đường thẳng không sửa được | Đề xuất |
| [028](028-robust-loop-selection.md) | Chọn loop bền vững: PCM (nhất quán từng cặp qua odometry, max clique) ở front-end loop, gỡ factor loop khỏi iSAM2 khi nó mất nhất quán (`Graph::remove_loop_factor`), Cauchy giữ làm lớp cuối; không dùng GNC hay switchable constraints; cổng Mahalanobis tuyệt đối thành tuỳ chọn tắt (`loop_closure.pcm_enabled`, `graph_covariance_gate`) | Đề xuất |
| [029](029-handheld-sim-variant.md) | Biến thể mô phỏng cầm tay (backlog L1): không bánh xe, đường đi ngang bằng pure-pursuit cộng dao động bước (nhấp nhô đứng, lắc ngang, roll, pitch, yaw theo nhịp bước, giá trị dáng đi của thân người); là cấu hình, không phải nhánh mã; model Gazebo bằng `VelocityControl` để bước sau | Đề xuất |
| [030](030-loop-closure-large-drift.md) | Loop closure với trôi cỡ mét: loop được PCM chọn vào graph không có kernel Cauchy chỉ khi có một loop bạn ở nơi khác (ứng viên và truy vấn cách nhau từ 5 m) với hiệu chỉnh trong 2 % quãng đường (`loop_closure.kernel_release`); ứng viên gần nhất trong bán kính xếp theo Scan Context có giới hạn và chỉ khi nơi khác biệt, thêm hạt giống ICP tại nơi ứng viên (`loop_closure.place_search`); cổng 6 m chỉ ở overlay E-07; cả hai cờ mặc định tắt; sửa đổi ADR-026 và ADR-028 | Đề xuất |
| [031](031-teleop-live-graph-view.md) | Lái tay trong Gazebo và xem SLAM trực tiếp: `Estimator::graph_snapshot` (chỉ thêm; mọi keyframe có ước lượng, loop với trạng thái trong graph / bỏ kernel / bị PCM gỡ), `mss_node` sau cờ `viz.enabled` (mặc định tắt) phát marker keyframe, loop, đường keyframe đã tối ưu, chữ số đếm và có `/mss/save`, `/mss/pause` (dừng cả thế giới Gazebo qua `gz service`); gói `mss_teleop` (launch, tay cầm, bàn phím, RViz) dùng lại kịch bản E-07W / E-07; lệnh `gz` chạy không chặn executor, trả lời trì hoãn; `/mss/save` chỉ chạy lại thế giới chính nó đã dừng, trạng thái từ đồng hồ mô phỏng (`/mss/paused`); phụ thuộc `visualization_msgs`, `std_srvs`, `std_msgs` (`mss_ros2`), `joy`, `teleop_twist_joy`, `teleop_twist_keyboard` (`mss_teleop`, ảnh sim), `rviz2` (ảnh sim), `rosgraph_msgs` (test) | Đề xuất |
| [032](032-sensor-impact-explorer-ui.md) | Trình khám phá ảnh hưởng cảm biến: chạy lại offline một bản ghi sạch với factor GNSS, odom, loop bật tắt, nhiễu cảm biến nhân bội số (IMU từ 1×, bridge cộng thêm) và sự cố có thời gian; lõi `tools/mss_explorer` (spec, runner có cache, CLI) không phụ thuộc giao diện; giao diện Streamlit + Plotly là extra tuỳ chọn `explorer`, chỉ localhost | Đề xuất |
| [033](033-estimator-threads.md) | Luồng của `Estimator` (front-end, backend, loop) khi `deterministic: false`: hàng đợi SPSC không khoá, bản đồ front-end là snapshot bất biến trong bộ đệm cố định, hiệu chỉnh `T_corr` tại biên scan, ghim nhân và `SCHED_FIFO` tuỳ chọn; chế độ tất định giữ nguyên `v1.0.0` từng bit; sửa phần hàng đợi và mutex `map_` của ADR-005 | Đề xuất |
| [034](034-mcu-2d-slam.md) | SLAM 2D SE(2) cho MCU một nhân không OS trong `mcu2d/`: LiDAR 2D (RPLIDAR A1/A2), gyro z, bánh xe tuỳ chọn; ISR + superloop, backend chia lát; không heap, không exception; build host và firmware; MCU chốt bằng bổ sung trước khi port | Đề xuất |
| [035](035-wheel-odom-lidar-gate.md) | Cổng chi-square 3 bậc tự do (x, y, yaw của khung odometry) giữa delta bánh xe và chuyển động tương đối LiDAR của cùng cặp keyframe, ở front-end, thay cho kernel robust trên factor odometry; không kiểm tra khi LiDAR suy biến (`wheel_odom.gate_enabled`, mặc định tắt) | Đề xuất |
| [036](036-wheel-auto-disable.md) | Tự tắt bánh xe đến hết lượt chạy khi bộ căn chỉnh yaw từ vết GNSS thấy vết GNSS và quãng đường bánh xe lệch nhau N chunk liên tiếp: backend bỏ factor bánh xe, bỏ số đọc odometer, dựng lại bộ căn chỉnh, log một lần, đếm trong `Stats` (`wheel_odom.auto_disable_mismatch_chunks`, mặc định 0 = không bao giờ) | Đề xuất |

Trạng thái: Đề xuất → Chấp nhận → Thay thế. ADR-013 ghi lại bố cục đã scaffold và đang chạy trong CI, nên ở trạng thái chấp nhận; ADR-001 đến 004 cần duyệt lại để chuyển sang chấp nhận (việc còn mở trong `docs/spec.md`).

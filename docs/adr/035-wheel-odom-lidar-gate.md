# ADR-035: Cổng chi-square giữa odometry bánh xe và chuyển động tương đối LiDAR thay cho kernel robust trên factor odometry

- Trạng thái: đề xuất
- Liên quan: ADR-003 (chỉ `backend` dùng GTSAM), ADR-015 và ADR-028 (kernel Cauchy cho loop), ADR-005 và ADR-033 (luồng, tất định), `docs/derivations/wheel_odom.md` mục 7

## Bối cảnh

Factor odometry bánh xe (O-01) vào graph với hiệp phương sai tích phân từ sigma tốc độ theo từng mẫu. Giữa hai keyframe, sigma vị trí chỉ cỡ mm. Khi bánh xe trượt (bánh quay mà thân xe không đi tương ứng), độ lệch dễ lên tới hàng chục sigma, nên factor kéo graph đi theo bánh xe. Trên hộp tổng hợp (LiDAR + bánh xe, không GNSS), cho tốc độ bánh đọc gấp đôi trong 4 s thì ATE tăng từ 0,0054 m lên 0,72 m.

Hai hướng đã xét:

1. **Kernel robust (Huber hoặc Cauchy) trên factor odometry trong `backend`.** Kernel chỉ giảm trọng số. Huber vẫn kéo tuyến tính theo độ lệch. Cauchy giảm mạnh hơn, nhưng iSAM2 chỉ tính lại trọng số khi tuyến tính hoá lại, và kernel không cho biết factor nào bị bỏ qua. Muốn chọn kernel thì phải đổi `backend::Graph::add_odom_factor` hoặc `BackendConfig`, tức là đổi header giao diện.
2. **Cổng chi-square trước khi thêm factor.** So delta bánh xe với chuyển động tương đối LiDAR của cùng cặp keyframe, dùng tổng hiệp phương sai của hai bên. Delta không qua cổng thì không vào graph.

## Quyết định

1. Chọn hướng 2. Cổng chạy ở front-end pipeline (`EstimatorCore::add_keyframe`). Hàm tính là `odom::odom_lidar_chi2` trong `core/odom` (header mới `mss/odom/odom_gate.hpp`), không có GTSAM. `backend` không đổi.
2. Phần dư là `r = Log(Z^-1 L)`, với `S = Sigma_lidar + Ad(E^-1) Sigma_odom Ad(E^-1)^T`. Cả hai được chuyển sang khung odometry `o`, chỉ giữ phần phẳng `[x, y, yaw]` (3 bậc tự do), vì hiệp phương sai bánh xe suy biến ngoài mặt phẳng. Độ lệch thời gian giữa delta và keyframe cộng thêm `(v dt)^2` vào x, y và `(omega dt)^2` vào yaw.
3. Delta có `chi2 > wheel_odom.gate_chi2` (mặc định 16,266, phân vị 0,999 với 3 bậc tự do) thì không được thêm. Nó được đếm trong `Stats::n_odom_gated`, và log cảnh báo một lần mỗi lần chạy.
4. Không kiểm tra (factor vào như trước) khi LiDAR của keyframe có hướng suy biến (`degeneracy.enabled`), khi `S` không xác định dương, hoặc khi đầu vào không hữu hạn. Cổng cần một LiDAR quan sát được chuyển động. Ở hành lang suy biến, bánh xe là thứ bắc cầu, nên không được loại nó bằng một LiDAR mù.
5. Cờ `wheel_odom.gate_enabled` mặc định tắt. Khi tắt, mọi delta đúng thời gian đều vào graph như trước, và chế độ tất định giữ nguyên từng bit.

## Hệ quả

- Hộp tổng hợp, 4 s trượt ở 2x (`WheelRobust.SlipGateKeepsAteOfCleanRun`): ATE 0,7234 m khi tắt, 0,0052 m khi bật (7 delta bị loại). Không trượt: 0 delta bị loại và ATE giống hệt nhau (0,0054 m).
- Chi phí mỗi keyframe là vài phép 6x6 và một phân tích Cholesky 3x3. Không cấp phát, không chạy theo điểm hay theo mẫu IMU.
- Cổng tin vào hiệp phương sai LiDAR của front-end. Nếu hiệp phương sai đó quá tự tin thì cổng sẽ loại delta đúng. Cần đo tỉ lệ `n_odom_gated` trên dữ liệu thật trước khi bật mặc định.
- Trượt khi LiDAR suy biến (hành lang) không được phát hiện ở đây. Muốn phát hiện thì cần một nguồn khác, ví dụ so vết GNSS với quãng đường bánh xe.

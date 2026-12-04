# ADR-036: Tự tắt bánh xe khi vết GNSS và quãng đường bánh xe lệch nhau kéo dài

- Trạng thái: đề xuất
- Liên quan: ADR-023 (yaw từ vết GNSS, đối chiếu bánh xe với GNSS), ADR-033 (luồng backend), ADR-035 (cổng odometry/LiDAR), `docs/derivations/wheel_odom.md` mục 8, `docs/derivations/gnss.md` mục 5.1

## Bối cảnh

Bộ căn chỉnh yaw từ vết GNSS (`gnss.align_yaw_from_track`) so vết GNSS với quãng đường bánh xe ở mỗi chunk và đếm số lần lệch (`Stats::n_gnss_wheel_mismatch`). Nếu odometer đọc sai tỉ lệ 2x thì chunk nào cũng lệch: bộ căn chỉnh không bao giờ căn được, GNSS không vào graph, còn factor bánh xe kéo graph suốt lượt chạy. Trên hộp tổng hợp với 40 s chạy, ATE là 2,94 m và yaw sai tới 108°. Bộ đếm chỉ báo lỗi, không làm gì để sửa.

Có ba điều cần chọn:

1. **Quyết định ở đâu.** Chuỗi lệch nằm trong bộ căn chỉnh, mà bộ căn chỉnh lại thuộc `GnssFusion` ở backend. Front-end gửi factor bánh xe và số đọc odometer qua hàng đợi, nên nếu front-end tự quyết thì phải có trạng thái chung giữa hai luồng.
2. **"Không bánh xe" gồm những gì.** Bỏ factor bánh xe, bỏ số đọc odometer đưa vào bộ căn chỉnh, hay cả hai.
3. **Có bật lại hay không.**

## Quyết định

1. `GnssTrackYawAligner::wheel_mismatch_streak()` (chỉ thêm vào header) đếm số lần kiểm tra liên tiếp có lệch. Một lần kiểm tra khớp đưa nó về 0.
2. `KeyframeBackend` quyết định sau mỗi fix. Khi chuỗi lệch đạt `wheel_odom.auto_disable_mismatch_chunks = N` (N > 0), bánh xe tắt cho đến hết lượt chạy:
   - Bộ căn chỉnh vết được dựng lại rỗng (`GnssFusion::drop_wheel`). Các bộ đếm của nó vẫn được cộng vào tổng.
   - Các fix sau đó vào bộ căn chỉnh không kèm số đọc bánh xe.
   - Factor bánh xe mà front-end vẫn gửi thì backend bỏ, đếm trong `Stats::n_odom_dropped_disabled`. `n_odom_factors` chỉ đếm factor thật sự vào graph.
   - Log một cảnh báo, và `Stats::n_wheel_auto_disabled = 1`.

   Mọi việc diễn ra trong luồng backend, theo thứ tự tin nhắn, nên chế độ tất định không đổi. Front-end không cần biết.
3. Không bật lại. Lỗi tỉ lệ thì không tự hết. Muốn bật lại thì cần một phép thử nhất quán riêng, và cần một ADR khác.
4. Chỉ có tác dụng khi bật `gnss.enabled` và `gnss.align_yaw_from_track`. Mặc định `0` là không bao giờ tắt, đúng hành vi trước đây.

## Hệ quả

- Hộp tổng hợp với odometer 2x và N = 3 (`WheelRobust.AutoDisableWrongOdometerScale`): bánh xe tắt sau 3 chunk (6 s). GNSS căn chỉnh được (92 factor). ATE giảm từ 2,94 m xuống 2,48 m, yaw sai lớn nhất giảm từ 108° xuống 15°. ATE vẫn cao vì các ước lượng phát ra trước khi tắt vẫn được tính. Với tỉ lệ đúng thì không tắt, và kết quả giống hệt khi cờ tắt.
- Bánh xe trượt từng đợt ngắn, xen giữa các chunk khớp, sẽ không làm nó tắt, vì chuỗi lệch về 0 sau mỗi lần khớp. Các đợt đó do cổng ADR-035 lo, ở nơi LiDAR quan sát được chuyển động.
- Không có GNSS hoặc không dùng bộ căn chỉnh vết thì không phát hiện được gì.

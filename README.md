# X500 — 6 bài động lực học và 3 bài cảm biến bằng block Simulink

MATLAB/Simulink R2024a. Có **9 file `.slx` độc lập và 4 file `.m` ở thư mục chính**. Phương trình động lực học và cảm biến nằm trong các block của từng mô hình.

## Ba bài cảm biến mới — 07, 08, 09

| File | Nội dung | Tần số mặc định |
|---|---|---|
| `X500_07_IMU.slx` | Gia tốc kế, gyroscope, từ kế; biến đổi NED → thân, bias, nhiễu trắng, giới hạn đo | 200 Hz |
| `X500_08_GPS.slx` | Vị trí/vận tốc NED, sai số tương quan, độ trễ, tọa độ LLA xấp xỉ | 5 Hz |
| `X500_09_Barometer.slx` | Độ cao → áp suất → cảm biến → độ cao đo; bias và hai loại nhiễu | 50 Hz |

Mở từng `.slx`, bấm **Run**, rồi mở khối **Scope màu xanh lá**. Tín hiệu thật và tham số đã được lưu trong Model Workspace, không cần chạy script khởi tạo.

Chạy cả ba bài, xuất đồ thị và kiểm tra:

```matlab
cd('D:\Do_an2\Matlab\x500_clean')
run_x500_sensors
```

Kết quả nằm trong **`results/sensors/`**: ba bộ `.mat`, `.png`, `.fig`, bảng `sensor_metrics.csv` và `sensor_checks.csv`. Đọc **[docs/CAM_BIEN.md](docs/CAM_BIEN.md)** để xem phương trình, tham số, quy ước dấu và cách thay đổi thí nghiệm.

Ba bài này phát lại một chuyển động thật từ mô hình 6-DOF, chưa đưa số đo vào bộ điều khiển. Tham số sai số cảm biến là giả định để khảo sát, chưa được nhận dạng từ phần cứng. `run_all_x500` vẫn chạy sáu bài động lực học; `run_x500_sensors` chạy ba bài cảm biến.

## Chạy để có kết quả

Trong Command Window:

```matlab
cd('D:\Do_an2\Matlab\x500_clean')
run_all_x500
```

Lệnh này chạy **31 kịch bản** trên 6 mô hình, kiểm tra kết quả và mở 6 cửa sổ đồ thị. Kết quả được lưu trong `results/`.

Chạy riêng một bài, ví dụ bài 3:

```matlab
run_all_x500(3)
```

Chỉ mở lại đồ thị đã có, không chạy lại mô phỏng:

```matlab
plot_x500_results       % cả 6 bài
plot_x500_results(6)    % riêng mô hình tổng thể
```

**Chạy trực tiếp bằng giao diện:** mở một file `.slx`, bấm **Run**, rồi mở khối `Scope_*`. Với bài 3–6, phần lớn Scope nằm trong các subsystem màu xanh lá `Results_*`. Mỗi `.slx` đã lưu sẵn tham số trong **Model Workspace**, không cần chạy file khởi tạo trước. Có thể mở `X500_Clean.prj` để quản lý toàn bộ project.

## Sáu mô hình

| Bài | File | Phương trình PDF | Kịch bản khi dùng `run_all_x500` |
|---|---|---|---|
| 1 | `X500_01_Motor_Propeller.slx` | (1.4), (1.5), (1.20) | Bước ga 0 → 0,6; đặc tính RPM–lực đẩy, RPM–mômen, ga–RPM; đáp ứng bậc nhất |
| 2 | `X500_02_Control_Allocation.slx` | (1.18) | Cùng tốc độ; riêng roll; riêng pitch; riêng yaw |
| 3 | `X500_03_Position_Dynamics.slx` | (1.2), (1.7), (1.9)–(1.11) | Hover; tăng/giảm lực nâng 10%; nghiêng pitch/roll 10°; rơi tự do không cản |
| 4 | `X500_04_Attitude_Dynamics.slx` | (1.3), (1.6), (1.8), (1.12) | Mômen roll/pitch/yaw; tăng gấp đôi Jxx |
| 5 | `X500_05_Aerodynamics_Gyro.slx` | (1.6), (1.21)–(1.25) | Có/không lực cản; gió hằng/gió bước/gió sin; có/không cản quay; có/không gyro |
| 6 | `X500_06_Full_6DOF.slx` | (1.13), kết hợp các mô hình trên | Hover; tăng ga chung; ga vi sai roll/pitch/yaw; gió giật; lệch vị trí ban đầu |

**Khi mở từng `.slx` và bấm Run**, mặc định lần lượt là: bài 1 bước ga; bài 2 vi sai roll; bài 3 hover; bài 4 mômen roll; bài 5 gió hằng 3 m/s và một thí nghiệm gyro riêng; bài 6 hover. Chạy toàn bộ so sánh bằng lệnh ở trên.

Trong bài 5, phần tịnh tiến giữ thân nằm ngang; phần quay là một thí nghiệm riêng. Hai phần dùng để khảo sát ảnh hưởng từng thành phần. Bài 6 mới ghép đầy đủ chuyển động tịnh tiến và quay.

## Output ở đâu?

- `results/exercise_01.png` … `exercise_06.png`: đồ thị kết quả mô phỏng.
- `results/exercise_01.fig` … `exercise_06.fig`: figure MATLAB để zoom, đọc giá trị và chỉnh hình.
- `results/exercise_01.mat` … `exercise_06.mat`: tất cả tín hiệu theo thời gian, tham số và cấu hình từng kịch bản.
- `results/summary_all.csv`: tổng hợp 31 kịch bản; `NaN` nghĩa là đại lượng không áp dụng cho bài đó.
- `results/checks_01.csv` … `checks_06.csv`: sai số so với các kiểm tra vật lý/giải tích và ngưỡng chấp nhận.
- `docs/model_01.png` … `model_06.png`: hình sơ đồ chính của từng bài.

Ví dụ lấy dữ liệu hover của bài 6:

```matlab
S = load('results/exercise_06.mat');
S.runs(1).name                         % hover
t = S.runs(1).out.position.Time;
p = S.runs(1).out.position.Data;        % Nx3: x, y, z (NED)
plot(t,-p(:,3)); grid on               % độ cao h = -z
```

Các tên tín hiệu chính: `position`, `velocity`, `acceleration`, `body_velocity`, `euler`, `rates`, `angular_accel`, `drag_force`, `gyro`, `damping`, `wind`, `rotors`, `allocation`, `throttle`. Mỗi bài chỉ có các tín hiệu liên quan. `euler` lưu bằng radian; Scope góc và đồ thị đổi sang độ.

Bài 6 còn xuất `states12` theo thứ tự:

```text
[x_NED y_NED z_NED u_body v_body w_body phi theta psi p_rate q_rate r_rate]
```

Vận tốc trong bộ trạng thái này là **hệ thân**, đúng dạng (1.13). Vận tốc hệ đất được lưu riêng ở `velocity`. Ngoài 12 trạng thái vật rắn, mô hình còn tích phân 4 trạng thái tốc độ động cơ.

## Tham số và cách thay đổi

`x500_params.m` giữ bộ ước lượng từ project X500 trước: khối lượng, quán tính, chiều dài tay đòn, Ct, Cm, CR, omega_b, Tm, Jm, Cd. `Cdm = [0;0;0]` là giá trị nền do chưa có dữ liệu nhận dạng.

- Sửa `x500_params.m`, rồi chạy `run_all_x500`: giá trị mới được áp dụng bằng `SimulationInput` cho các lần chạy; không thay đổi giá trị đã lưu trong `.slx`.
- Muốn thay đổi mặc định khi bấm Run trực tiếp: vào **Model Explorer → Model Workspace** của mô hình, sửa biến và lưu `.slx`.
- Kịch bản đầu vào và thời gian dừng nằm trong hàm `scenarios` của `run_all_x500.m`. Đây là cấu hình thử nghiệm, không phải phương trình động lực học.
- `plot_x500_results.m` chỉ đọc kết quả và vẽ hình.

Các thông số dẫn xuất `omega_hover`, `sigma_hover` được tính lại khi chạy `x500_params`. Nếu sửa trực tiếp Model Workspace, cần cập nhật các biến dẫn xuất và điều kiện đầu tương ứng.

## Kết quả kiểm tra đã thực hiện

31 kịch bản đã chạy; 22 kiểm tra vật lý/giải tích đạt ngưỡng. Các trường hợp tiêu biểu:

| Trường hợp | Kết quả |
|---|---|
| Hover với m = 2 kg, g = 9,8 m/s² | Tổng lực 19,6 N; khoảng 6099,6 RPM/rotor; ga khoảng 0,5661 |
| Hover lý tưởng bài 6 trong 5 s | Không trôi vị trí trong phép tính này |
| Rơi tự do không cản sau 1 s | z = 4,9 m; vz = 9,8 m/s, chiều dương xuống |
| Bài 3: tăng lực nâng 10%, từ t = 1 đến 3 s | Tăng độ cao khoảng 1,9104 m |
| Mômen roll 0,002 N·m từ t = 1 đến 3 s | Roll khoảng 11,618°; tăng Jxx gấp đôi còn khoảng 5,809° |
| Bài 5: gió hằng 3 m/s trong 5 s, không điều khiển | Trôi x khoảng 3,286 m |
| Bài 6: gió bước 3 m/s tại t = 1 s | Trôi x khoảng 2,2248 m tại t = 5 s |
| Bài 6: lệch vị trí đầu [1; −0,5; 0,3] m | Giữ nguyên độ lệch khi chỉ cấp ga hover |

Các kết quả này kiểm tra việc triển khai phương trình, **chưa phải xác nhận mô hình bằng thử nghiệm bay**.

## Quy ước cần biết

- Hệ đất NED: x Bắc, y Đông, z xuống; độ cao `h = -z`. Hệ thân FRD: x trước, y phải, z xuống.
- Bốn động cơ theo hình 3(b) PDF: 1 trước-trái, 2 trước-phải, 3 sau-phải, 4 sau-trái.
- Đây là bộ bài mô phỏng **động lực học hở vòng**. Hover là cân bằng lực và mômen. Không có bộ điều khiển bám hoặc hồi phục vị trí trong PDF này.
- `sigma = 0` vẫn cho tốc độ nền `omega_b` theo đường đặc tính động cơ đã armed. Mô hình không thêm logic disarm.
- Giữ góc pitch cách xa ±90° vì dùng phương trình Euler (1.8)/(1.13).
- Dấu cản được chọn để tiêu tán năng lượng; `Cdm = 0,003` trong một kịch bản chỉ là giá trị minh họa độ nhạy.

Xem [phương trình, đơn vị và ánh xạ block](docs/PHUONG_TRINH.md) để đọc chi tiết, gồm các chỗ không nhất quán về dấu trong PDF.

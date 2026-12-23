# X500 — ba bài mô phỏng cảm biến IMU, GPS và barometer

## 1. Chạy file nào, xem kết quả ở đâu?

Mở `X500_07_IMU.slx`, `X500_08_GPS.slx` hoặc `X500_09_Barometer.slx`, bấm Run. Các Scope màu xanh lá đặt ngay ở sơ đồ chính. Cổng 1 của Scope so sánh là tín hiệu thật; cổng 2 là số đo. Mọi đầu ra đều lưu vào đối tượng `out` khi chạy bằng giao diện.

Chạy `run_x500_sensors` để mô phỏng cả ba file, xuất đồ thị và thực hiện các kiểm tra. Chạy `run_x500_sensors(false)` nếu chỉ muốn lưu kết quả, không mở cửa sổ Figure. Chạy `run_x500_sensors(true,true)` để tạo lại chuyển động từ bài 6 bằng tham số trong `x500_params.m` rồi truyền vào ba bài cảm biến bằng SimulationInput. Lựa chọn này không ghi lại dữ liệu mặc định bên trong các file SLX.

Kết quả tại `results/sensors/`:

- `X500_07_IMU_results.png/.fig/.mat`: gia tốc kế, gyroscope, từ kế; tín hiệu thật, đo, sai số.
- `X500_08_GPS_results.png/.fig/.mat`: vị trí và vận tốc; các trục N, E, D.
- `X500_09_Barometer_results.png/.fig/.mat`: áp suất và độ cao.
- `sensor_checks.csv`: các kiểm tra vật lý, thuật toán và số học.
- `sensor_metrics.csv`: trung bình sai số, độ lệch chuẩn và RMSE từng trục; không phải thông số độ chính xác đã chứng nhận.
- `truth_6dof.mat`: nguồn chuyển động mặc định; `truth_refreshed.mat` xuất hiện khi chọn tạo lại chuyển động.

Mỗi SLX lưu dữ liệu và tham số ngay trong Model Workspace nên có thể chạy riêng mà không phụ thuộc các file MAT. Các mô hình dùng block chuẩn Simulink; kiểm tra đối chiếu trong script dùng thêm `imuSensor` và `ned2lla`, đã có trên máy này.

## 2. Nguồn tín hiệu thật và phạm vi mô phỏng

Dữ liệu mặc định lấy từ một lần chạy mới `X500_06_Full_6DOF` trong 10 s: tốc độ ban đầu theo thân `[1;0.5;0]` m/s, tư thế ban đầu bằng 0, rotor khởi tạo ở hover. Tại t=1 s, ga chung tăng 0.01, đồng thời thêm vi sai yaw `[0.0006;-0.0006;0.0006;-0.0006]`. Điểm cuối của dữ liệu này xấp xỉ N=8.343 m, E=4.540 m, D=-8.595 m. Đây là đáp ứng vòng hở trong không gian tự do, không phải bay bám quỹ đạo.

From Workspace phát lại các chuỗi thời gian có thật từ mô hình: `truth_acceleration`, `truth_euler`, `truth_rates`, `truth_position`, `truth_velocity`. Không tạo ra dữ liệu GPS/IMU bằng cách lấy một đường sóng bất kỳ rồi gọi đó là đáp ứng drone.

Cảm biến đặt tại trọng tâm, các trục cảm biến trùng trục thân FRD (Forward, Right, Down). Hệ dẫn đường là NED (North, East, Down). Gọi R là ma trận từ thân sang NED, theo thứ tự Rz(yaw) Ry(pitch) Rx(roll). Ba mô hình hiện độc lập, chưa có bộ lọc AHRS/EKF hoặc phản hồi điều khiển.

## 3. Bài 07 — IMU

### 3.1. Phần lý tưởng

Các đầu vào là gia tốc động học trong NED, góc Euler và tốc độ góc **trong thân**. Gia tốc đầu vào có giá trị 0 khi hover và `[0;0;g]` khi rơi tự do.

Theo quy ước đầu ra của `imuSensor` MathWorks:

\[
a_{IMU,ideal}=R^T(g^n-a^n),\qquad
\omega_{IMU,ideal}=\omega^b,\qquad
B_{IMU,ideal}=R^T B^n.
\]

`MathWorks_g_minus_a` trừ gia tốc NED khỏi vector trọng trường. Hai bộ `Accel_Rtranspose_x/y/z` và `Mag_Rtranspose_x/y/z` triển khai từng thành phần của phép nhân Rᵀ bằng Fcn đại số. Mux ghép vector 3 chiều. Trong mỗi Fcn, u(1:3) là vector NED và u(4:6) là roll, pitch, yaw. Double-click để đọc biểu thức đầy đủ.

Khi level hover: accelerometer lý tưởng = `[0;0;+g]`. Khi rơi tự do: bằng `[0;0;0]`. Nếu tài liệu khác định nghĩa lực riêng là f=Rᵀ(a-g), nó có dấu đối với quy ước đang dùng; phải đổi dấu trước khi ghép bộ ước lượng dùng định nghĩa đó. Không cộng hoặc trừ trọng trường lần thứ hai.

Gyro nhận trực tiếp p,q,r từ mô hình 6-DOF vì chúng đã ở hệ thân. Không dùng đạo hàm Euler thay thế p,q,r. Block IMU đóng gói của MathWorks có đầu vào tốc độ góc trong hệ dẫn đường, còn subsystem tự dựng này có đầu vào thân; đây là khác biệt giao diện có chủ ý.

### 3.2. Sai số đo

Mỗi kênh có chuỗi `ZeroOrderHold → Sum → Saturation` và hai nhánh Constant bias, Random Number:

\[
y[k]=\mathrm{clip}(y_{ideal}(kT_s)+b+\sigma n[k]),\qquad n[k]\sim N(0,I).
\]

Zero Order Hold biểu diễn lấy mẫu. Random Number dùng **Variance=σ²** theo từng trục, seed riêng để lặp lại thí nghiệm. σ ở đây là độ lệch chuẩn mỗi mẫu, không phải noise density trên căn Hz. Nếu đổi tần số lấy mẫu và muốn mô phỏng cùng một cảm biến vật lý, phải tính lại σ từ mật độ nhiễu và băng thông/lọc thực tế.

| Nhóm | Bias [x y z] | σ mỗi mẫu | Giới hạn đo |
|---|---|---|---|
| Accelerometer | [0.03 -0.02 0.04] m/s² | [0.03 0.03 0.03] m/s² | ±16×9.8 m/s² |
| Gyroscope | [0.001 -0.0015 0.002] rad/s | [0.002 0.002 0.002] rad/s | ±2000°/s |
| Magnetometer | [0.3 -0.2 0.1] µT | [0.1 0.1 0.1] µT | ±1200 µT |

Cả ba kênh lấy mẫu 200 Hz để dễ khảo sát. Từ trường giả định `[27.555;-2.4169;-16.0849]` µT là giá trị minh họa, **không được tính từ vị trí GPS giả định của bài 08**. Khi mô phỏng vị trí địa lý thực cần thay bằng từ trường phù hợp. Chưa mô hình hóa nhiệt độ, lệch trục, soft iron, nhiễu rung hay bias instability IMU.

## 4. Bài 08 — GPS

### 4.1. Mô hình đầu ra vị trí và vận tốc

Đây là mô hình sai số số đo GPS trong hệ NED; không mô phỏng sóng RF, chòm vệ tinh hoặc giải pseudorange. Mặc định Ts=0.2 s (5 Hz).

\[
e_p[k]=\rho e_p[k-1]+\sigma_p\sqrt{1-\rho^2}\,n_p[k],
\quad \rho=\exp(-T_s/\tau),\quad \tau=2\ \mathrm{s}.
\]

Ở trạng thái xác lập, độ lệch chuẩn của e_p là σ_p. Unit Delay giữ sai số cũ; Gain nhân ρ; Random Number tạo innovation có phương sai σ²(1-ρ²); Sum cộng chúng lại. Trạng thái nhiễu ban đầu bằng 0 nên vài giây đầu là giai đoạn quá độ, không dùng ngay để ước lượng thống kê xác lập.

\[
\tilde p[k]=p[k]+b_p+e_p[k],\qquad
\tilde v[k]=v[k]+b_v+e_v[k].
\]

Vận tốc dùng cùng cấu trúc nhưng ρ_v=0 nên là nhiễu trắng. Tham số minh họa: b_p=[0.3;-0.2;0.5] m; σ_p=[0.8;0.8;1.5] m; b_v=0; σ_v=[0.05;0.05;0.08] m/s.

### 4.2. Độ trễ và so sánh đúng thời điểm

Hai block `Position_latency_1_sample`, `Velocity_latency_1_sample` làm số đo xuất ra chậm một chu kỳ, tức 0.2 s. Hai nhánh truth dùng cùng độ trễ để Error thể hiện sai số đo thay vì lẫn cả sai số do lệch thời gian. Các biến `position_current`, `velocity_current` vẫn lưu giá trị hiện tại để bạn tự so sánh ảnh hưởng độ trễ.

`gps_measurement_time=t-Ts_gps`; `gps_valid=false` tại t=0 và true từ t=0.2 s. Mẫu đầu là giá trị khởi tạo `[0;0;0]` m và `[1;0.5;0]` m/s, không phải một GPS fix. Khi đưa vào EKF cần dùng cờ valid và timestamp. Nếu đổi Ts, độ trễ cũng thay đổi theo. Chưa có mất fix, sai số đa đường thay đổi theo môi trường hoặc outlier.

### 4.3. Tọa độ địa lý

Subsystem `Local_NED_to_LLA` dùng xấp xỉ tiếp tuyến địa phương:

\[
\varphi=\varphi_0+\frac{N}{R_M+h_0},\quad
\lambda=\lambda_0+\frac{E}{(R_N+h_0)\cos\varphi_0},\quad h=h_0-D.
\]

Các góc trong biểu thức trên là radian; Fcn đổi ra độ tại đầu ra. R_M và R_N tính theo ellipsoid WGS84 tại vĩ độ tham chiếu. Mốc minh họa là [10.762622°,106.660172°,100 m], không phải đo vị trí hiện tại của người dùng. Chỉ dùng xấp xỉ này ở phạm vi nhỏ của bài thử; script có đối chiếu với `ned2lla(...,'ellipsoid')`. Với quãng đường lớn cần dùng phép đổi tọa độ đầy đủ.

GPS báo độ cao ellipsoid, barometer suy độ cao áp suất. Ví dụ này giả định độ chênh geoid bằng 0 để dùng chung h_reference=100 m; ngoài thực tế phải quy về cùng mốc trước khi hợp nhất.

## 5. Bài 09 — barometer

MATLAB R2024a chưa có block Barometer được giới thiệu từ R2025a. Bài này tự dựng phần biến đổi khí quyển và sai số đo bằng block chuẩn.

Từ D của mô hình NED, độ cao h=h_reference-D. Với khí quyển chuẩn có gradient nhiệt độ L dương:

\[
T(h)=T_0-Lh,\quad
P(h)=P_0\left(1-\frac{Lh}{T_0}\right)^{g_0/(R_aL)}.
\]

Biểu thức thu được từ dP/dh=-ρ_air g₀, phương trình khí lý tưởng ρ_air=P/(R_a T), rồi tích phân với T=T₀-Lh. `Atmosphere_lapse_rate_P_of_h` tính P(h).

P₀=101325 Pa, T₀=288.15 K, L=0.0065 K/m, R_a=287.05 J/(kg·K), g₀=9.80665 m/s². Đây là tham số khí quyển chuẩn; g_sensor=9.8 của bài 07 được giữ tương thích với tham số động lực học X500.

\[
P_m[k]=\mathrm{clip}\{P[k]+b_P+w[k]+c[k]\},
\quad c[k]=\rho_b c[k-1]+\sigma_c\sqrt{1-\rho_b^2}\,n[k].
\]

Bias b_P=8 Pa; nhiễu trắng có σ_w=1.2 Pa; nhiễu tương quan có σ_c=2 Pa ở xác lập và τ=5 s; lấy mẫu 50 Hz. Áp suất giới hạn 30000–110000 Pa là giả định dải đo minh họa. Bộ noise được lấy cảm hứng từ cấu trúc bias + white + correlated noise của tài liệu MathWorks, nhưng được tham số hóa trực tiếp bằng σ mỗi mẫu và σ xác lập; không coi các con số này là tham số NoiseDensity/BiasInstability tương đương nguyên xi của block chính hãng.

`Pressure_altitude_inverse` giải ngược phương trình trên:

\[
h_m=\frac{T_0}{L}\left[1-\left(\frac{P_m}{P_0}\right)^{R_aL/g_0}\right].
\]

Áp suất tăng thì độ cao suy ra giảm. Vì thế bias +8 Pa tạo sai số độ cao âm. `Height_relative_launch` trừ h_reference để đổi sang độ cao tương đối. Phép trừ này không tự khử bias cảm biến.

Mô hình khí quyển dùng cho vùng thấp trong tầng đối lưu; chưa mô phỏng thời tiết, nhiệt độ thực, dòng khí cánh quạt hay động học ống dẫn áp suất. Cảm biến đo áp suất, độ cao là đại lượng được suy ra theo mô hình khí quyển giả định.

## 6. Thay đổi tham số và tái sử dụng

Trong Simulink mở Model Explorer → Model Workspace. Các tham số đều có tên: `accel_sigma`, `gyro_bias`, `gps_pos_sigma`, `baro_bias`, `Ts_imu`, `Ts_gps`, `Ts_baro`, v.v. Đặt `noise_enable=0` để bỏ nhiễu, `bias_enable=0` để bỏ bias. Các thay đổi lưu trong một file không tự cập nhật hai file còn lại.

Để thử mà không ghi đè model:

```matlab
mdl = 'X500_09_Barometer';
in = Simulink.SimulationInput(mdl);
in = in.setVariable('baro_bias',20,'Workspace',mdl);
out = sim(in);
plot(out.altitude_error.Time,out.altitude_error.Data)
```

Khi thay `Ts_gps` hoặc `Ts_baro`, tính lại ρ=exp(-Ts/τ) nếu muốn giữ nguyên thời gian tương quan. Dữ liệu mặc định chỉ dài 10 s; nếu muốn mô phỏng lâu hơn cần cung cấp chuỗi truth đủ dài, tránh vô tình giữ giá trị cuối.

Để nối trực tiếp vào một bản mô hình 6-DOF có cảm biến: thay các From Workspace bằng tín hiệu trạng thái tương ứng, giữ phép biến đổi hệ tọa độ, bổ sung Rate Transition khi cần ghép nhiều tốc độ lấy mẫu. Không lấy gia tốc trong hệ thân của động lực học đưa thẳng vào cổng `a_NED`. Sau đó mới nối số đo vào AHRS/EKF rồi bộ điều khiển.

## 7. Tài liệu nguồn

- IMU Sensor Fusion with Simulink: https://www.mathworks.com/help/nav/ug/imu-sensor-fusion-with-simulink.html
- IMU block, đặc biệt phần Algorithms và quy ước dấu: https://www.mathworks.com/help/nav/ref/imu.html
- imuSensor: https://www.mathworks.com/help/nav/ref/imusensor-system-object.html
- GPS block: https://www.mathworks.com/help/nav/ref/gps.html
- Barometer và cấu trúc nhiễu: https://www.mathworks.com/help/uav/ref/barometer.html

Đây là các mô hình học tập minh bạch bằng block, có kiểm chứng số học; chưa phải mô hình đã hiệu chuẩn cho một mã cảm biến cụ thể trên X500.

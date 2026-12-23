# Phương trình và cách dựng block

Nguồn: `D:\Do_an2\MathModelDocEn (1).pdf`, trang 5–13. Số phương trình dưới đây theo PDF. Bộ tham số được lấy từ `D:\Do_an2\Matlab\x500\x500_parameters.m`; toàn bộ sáu mô hình được dựng mới.

## 1. Bộ tham số ước lượng

| Biến | Giá trị | Đơn vị / ý nghĩa |
|---|---:|---|
| m | 2 | kg, tổng khối lượng |
| g | 9,8 | m/s² |
| Jxx, Jyy | 0,01973 | kg·m² |
| Jzz | 0,03404 | kg·m² |
| d | 0,25 | m, từ tâm đến rotor; không phải khoảng cách hai rotor đối diện |
| Ct | 1,201 × 10⁻⁵ | N/(rad/s)² |
| Cm | 1,606 × 10⁻⁷ | N·m/(rad/s)² |
| CR | 772,75 | rad/s trên một đơn vị ga |
| omega_b | 201,26 | rad/s, hệ số chặn khi động cơ đã armed |
| Tm | 0,0099 | s, hằng số thời gian động cơ |
| Jm | 7,86 × 10⁻⁵ | kg·m², quán tính rotor và cánh quạt |
| Cd | 0,08122 | N/(m/s)², áp dụng từng trục thân |
| Cdm | [0; 0; 0] | N·m/(rad/s)²; chưa nhận dạng, đặt bằng 0 |

Giá trị `Cdm = [0,003; 0,003; 0,003]` trong bài 5 chỉ dùng khảo sát ảnh hưởng cản quay, không được coi là thông số đã đo của X500. Không sử dụng gain bộ điều khiển từ project cũ.

## 2. Động cơ và cánh quạt — bài 1, bài 6

Với tốc độ rotor \(\omega_i\geq0\):

\[
T_i=C_t\omega_i^2\quad(1.4),\qquad
M_i=C_m\omega_i^2\quad(1.5).
\]

Viết (1.20) trong miền thời gian:

\[
\omega_{ss,i}=C_R\sigma_i+\omega_b,\qquad
\dot\omega_i=\frac{\omega_{ss,i}-\omega_i}{T_m}.
\]

Chuỗi block: `Saturation` giới hạn ga → `Gain CR` → cộng `omega_b` → trừ tốc độ hiện tại → `Gain 1/Tm` → `Integrator`. Tốc độ được đưa qua `Product` để bình phương, sau đó qua hai `Gain Ct`, `Gain Cm`. Khối `Rotor_RPM` dùng hệ số \(30/\pi\).

Trong bài 1 có thêm nhánh tĩnh riêng: quét ga 0→1 trong 2 s, tính trực tiếp tốc độ xác lập và hai đường đặc tính. Nhánh này không phải đáp ứng quá độ. Ga 0 vẫn tương ứng `omega_b` theo giả thiết đã armed.

## 3. Phân bổ lực Quad-X — bài 2, bài 6

Đặt \(a=dC_t/\sqrt2\). Phương trình (1.18):

\[
\begin{bmatrix}f\\\tau_x\\\tau_y\\\tau_z\end{bmatrix}
=\begin{bmatrix}
C_t&C_t&C_t&C_t\\
a&-a&-a&a\\
a&a&-a&-a\\
C_m&-C_m&C_m&-C_m
\end{bmatrix}
\begin{bmatrix}\omega_1^2\\\omega_2^2\\\omega_3^2\\\omega_4^2\end{bmatrix}.
\]

Dùng một block `Product` bình phương vector tốc độ, sau đó **bốn Gain ma trận riêng** để đọc rõ từng hàng lực/mômen. Mỗi Gain có tên `f_total_Eq_1_18`, `tau_roll_Eq_1_18`, `tau_pitch_Eq_1_18`, `tau_yaw_Eq_1_18`.

Bài 2 thay đổi **bình phương** tốc độ theo các mẫu `[1 -1 -1 1]`, `[1 1 -1 -1]`, `[1 -1 1 -1]`; nhờ vậy các phép thử roll/pitch/yaw không làm thay đổi tổng lực nâng. Trong bài 6, đầu vào là **ga**, nên mômen và lực nâng được tính lại qua động cơ phi tuyến; tổng lực có thể đổi nhẹ khi cấp ga vi sai.

## 4. Tịnh tiến — bài 3, bài 5, bài 6

Ma trận \(R=R_b^e\) theo (1.2), với \(c_\phi=\cos\phi\), \(s_\phi=\sin\phi\), tương tự cho theta và psi:

\[
R=\begin{bmatrix}
c_\theta c_\psi & c_\psi s_\theta s_\phi-s_\psi c_\phi & c_\psi s_\theta c_\phi+s_\psi s_\phi\\
c_\theta s_\psi & s_\psi s_\theta s_\phi+c_\psi c_\phi & s_\psi s_\theta c_\phi-c_\psi s_\phi\\
-s_\theta & s_\phi c_\theta & c_\phi c_\theta
\end{bmatrix}.
\]

Các block `Wind_to_body_*`, `Gravity_to_body_*`, `Velocity_to_NED_*`, `Force_to_NED_*` triển khai từng thành phần của phép nhân ma trận bằng block `Fcn` đại số gốc của Simulink. Double-click block để đọc biểu thức. Không có MATLAB Function hay Interpreted MATLAB Function trong vòng tính đạo hàm.

\[
\dot p^e=v^e=Rv^b \qquad(1.7)
\]

\[
T^b=[0,0,-f]^T,\quad
F^e=m[0,0,g]^T+R(T^b+F_d^b) \qquad(1.10)
\]

\[
a^e=\dot v^e=F^e/m \qquad(1.9)
\]

Biến vận tốc được tích phân trong hệ thân:

\[
\dot v^b=-\omega^b\times v^b+R^T[0,0,g]^T+(T^b+F_d^b)/m \qquad(1.11).
\]

`Cross_x/y/z` tách rõ tích có hướng; `dv_body_Eq_1_11` cộng ba thành phần; `v_body_Eq_1_11` tích phân vận tốc; `p_NED_Eq_1_7` tích phân vị trí. Nhánh gia tốc đầu ra tính trực tiếp (1.9), không lấy đạo hàm số của dữ liệu.

Ở bài 3, góc Euler là hằng số được đặt trước và tốc độ góc bằng 0. Ở bài 6, góc Euler và tốc độ góc đến từ subsystem động lực học quay. Vì vậy bài 6 có liên kết đầy đủ giữa chuyển động quay và tịnh tiến.

## 5. Quay và động học Euler — bài 4, bài 5, bài 6

\[
J=\operatorname{diag}(J_{xx},J_{yy},J_{zz})\quad(1.3)
\]

\[
\dot\omega^b=J^{-1}\left[\tau+G_a+M_d-\omega^b\times(J\omega^b)\right]\quad(1.12).
\]

Các thành phần của \(\omega\times J\omega\) là:

\[
[(J_{zz}-J_{yy})qr,\;(J_{xx}-J_{zz})rp,\;(J_{yy}-J_{xx})pq]^T.
\]

Chúng nằm trong `Cross_J_x/y/z`. `Net_torque_Eq_1_12` cộng mômen điều khiển, gyro, cản quay và trừ thành phần liên kết quán tính; `J_inverse_Eq_1_3` chia theo từng quán tính; `omega_body_Eq_1_12` tích phân tốc độ góc.

Phương trình (1.8) được tách thành ba block:

\[
\dot\phi=p+\sin\phi\tan\theta\,q+\cos\phi\tan\theta\,r,
\]
\[
\dot\theta=\cos\phi\,q-\sin\phi\,r,
\]
\[
\dot\psi=(\sin\phi\,q+\cos\phi\,r)/\cos\theta.
\]

Đây là `phi_dot_Eq_1_8`, `theta_dot_Eq_1_8`, `psi_dot_Eq_1_8`; sau `Mux` là bộ tích phân góc Euler. Không kẹp góc để che lỗi; các kịch bản được giữ cách xa điểm kỳ dị pitch ±90°.

## 6. Gyro — phương trình (1.6)

Đặt \(s=-\omega_1+\omega_2-\omega_3+\omega_4\), theo đúng dấu luân phiên trong PDF:

\[
G_a=[-J_mqs,\;J_mps,\;0]^T.
\]

`Signed_rotor_sum_Eq_1_6` → tách p/q → `Product` → `Gain ±Jm` → ghép vector. `gyro_enable` chỉ bật/tắt thành phần này để so sánh. Với bốn rotor cùng tốc độ, s = 0 nên gyro bằng 0; muốn quan sát phải có mất cân bằng tổng mômen động lượng và tốc độ góc thân khác 0.

Gyro lý tưởng thỏa \(\omega^T G_a=0\), không tự thêm hoặc tiêu hao động năng quay. Bộ kiểm tra có xác nhận tính chất này.

## 7. Gió và lực cản — (1.21)–(1.25)

Gió tổng được tạo bằng ba nguồn block:

\[
w^e=w_{const}^e+w_{gust}^e+w_{sin}^e \quad\text{(các thành phần của (1.22))}.
\]

Gió sin là nhiễu xác định để khảo sát, không phải mô hình nhiễu loạn khí quyển ngẫu nhiên đã hiệu chuẩn.

Project chọn vận tốc tương đối theo mô tả bằng lời trong PDF:

\[
v_{rel}^b=v^b-R^Tw^e=[u,v,w]^T.
\]

Với Cd và Cdm là **độ lớn không âm**, dùng:

\[
F_d^b=-C_d(v_{rel}^b\odot|v_{rel}^b|),\qquad
M_d=-C_{dm}\odot(\omega^b\odot|\omega^b|).
\]

Dấu cần nêu rõ: biểu thức in ở (1.21) dùng `-v_body + R^T wind`, trong khi phần diễn giải nói vận tốc xe trừ vận tốc gió; (1.25) in dấu cộng trước hệ số cản. Vì vậy project thống nhất dùng **xe trừ gió và dấu trừ trước hệ số cản dương**. Điều này bảo đảm lực/mômen cản tiêu tán năng lượng, thay vì gia tốc xe theo hướng chuyển động khi không có gió.

Chuỗi block là `Sum` → `Abs` → `Product` → `Gain -Cd` hoặc `-Cdm`. Đây là giả thiết cản bậc hai độc lập từng trục, không phải mô hình khí động đầy đủ phụ thuộc góc tấn.

Ở bài 5, (1.24) có thêm các đầu ra:

\[
V_a=\sqrt{u^2+v^2+w^2},\quad
\alpha=\arcsin(-w/V_a),\quad\beta=\arcsin(v/V_a).
\]

PDF in biểu thức arcsin của alpha với dấu âm nhưng biểu thức arctan kế tiếp không cùng dấu; project chọn **biểu thức arcsin đầu tiên**. Mẫu số có sàn 10⁻⁹ m/s và đối số được giới hạn [-1,1]. Tại vận tốc bằng 0, hai góc được trả về 0 theo quy ước số học, không mang ý nghĩa khí động xác định. Hai góc chỉ phục vụ quan sát; không dùng để suy ra hệ số khí động chưa có dữ liệu.

## 8. Mô hình đầy đủ và tích phân

Bài 6 ghép các phương trình trên theo **dạng Euler (1.13)**, không gọi bài 1–5 bằng Model Reference. Mỗi `.slx` có bản block riêng để mở độc lập và học từng phần.

Luồng chính: bốn ga → động cơ (4 trạng thái) → phân bổ lực/mômen → hệ quay và hệ tịnh tiến liên kết → 12 trạng thái vật rắn. Gió đi vào vận tốc tương đối; gyro đi vào tổng mômen.

Dùng solver RK4 `ode4`, bước 0,001 s cho bài 2–6, bước 0,0001 s cho bài 1 để phân giải hằng số thời gian 9,9 ms. Các bảng kiểm tra ghi ngưỡng sai số cụ thể; phép thử động cơ và mômen bước có sai số nhỏ ở thời điểm chuyển mức do bước tích phân hữu hạn.

Sáu bài động lực học chưa bao gồm tiếp xúc mặt đất, khí động cánh quạt nâng cao, biến thiên pin, bộ ước lượng hoặc bộ điều khiển. Ba bài 07–09 bổ sung mô phỏng cảm biến và nhiễu đo độc lập, dùng dữ liệu của bài 6; xem `CAM_BIEN.md`. Các vị trí là độ dời trong không gian tự do; z dương không tự động dừng bởi mặt đất.

Hover được khởi tạo tại cân bằng:

\[
\omega_h=\sqrt{mg/(4C_t)},\qquad
\sigma_h=(\omega_h-\omega_b)/C_R.
\]

Điều này là một **nghiệm cân bằng**. Nếu đặt lệch vị trí ban đầu mà không có bộ điều khiển, lực hover không tạo thông tin để quay về vị trí gốc; phép thử `offset_no_recovery` thể hiện đúng điều đó.

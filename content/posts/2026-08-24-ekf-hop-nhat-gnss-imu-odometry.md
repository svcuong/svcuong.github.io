---
title: Hợp nhất GNSS, IMU và odometry bằng EKF cho robot mặt đất – mô hình hóa, khả quan sát và kiểm định tính nhất quán
summary: Xây dựng bộ lọc Kalman mở rộng cho phương tiện mặt đất từ mô hình động học, phân tích khả quan sát của bias con quay, xử lý đo bất đồng bộ và kiểm định tính nhất quán bằng NEES/NIS, kèm cấu hình robot_localization trên ROS 2.
tags: EKF, Sensor fusion, GNSS/INS, UGV, ROS 2
---

Định vị là tầng nền của mọi phương tiện tự hành: bộ lập quỹ đạo và bộ điều khiển chỉ tốt bằng ước lượng trạng thái mà chúng nhận được. Với robot mặt đất (UGV), ba nguồn đo phổ biến nhất bổ trợ nhau một cách tự nhiên. **GNSS** cho vị trí tuyệt đối nhưng tần số thấp (1–10 Hz), nhiễu đa đường và có thể mất tín hiệu. **IMU** cho vận tốc góc và gia tốc ở tần số cao (100–400 Hz) nhưng trôi theo thời gian. **Odometry bánh xe** cho vận tốc tịnh tiến tốt khi bánh bám, nhưng sai khi trượt. Bài này trình bày cách hợp nhất ba nguồn bằng bộ lọc Kalman mở rộng (EKF), tập trung vào ba vấn đề thường bị bỏ qua trong thực tế: mô hình nhiễu, khả quan sát và kiểm định tính nhất quán.

## 1. Mô hình trạng thái

Với robot di chuyển trên mặt phẳng, ta chọn vector trạng thái

$$
\mathbf{x} = \begin{bmatrix} p_x & p_y & \psi & v & b_g \end{bmatrix}^\top ,
$$

trong đó $(p_x, p_y)$ là vị trí trong hệ ENU cục bộ, $\psi$ là góc hướng, $v$ là vận tốc dọc thân xe và $b_g$ là bias của con quay trục $z$. Con quay được dùng như **đầu vào** của mô hình quá trình thay vì như một phép đo, cách làm quen thuộc trong INS: $u = \omega_m$. Mô hình liên tục là

$$
\dot p_x = v\cos\psi,\quad \dot p_y = v\sin\psi,\quad \dot\psi = \omega_m - b_g - n_g,\quad \dot v = n_a,\quad \dot b_g = n_b ,
$$

với $n_g$ là nhiễu trắng của con quay, $n_a$ mô tả gia tốc chưa biết (mô hình vận tốc bước ngẫu nhiên) và $n_b$ là bước ngẫu nhiên của bias. Rời rạc hóa Euler với chu kỳ $\Delta t$ cho $\mathbf{x}_{k+1} = f(\mathbf{x}_k, u_k)$ và ma trận Jacobian

$$
F_k = \frac{\partial f}{\partial \mathbf{x}} =
\begin{bmatrix}
1 & 0 & -v\sin\psi\,\Delta t & \cos\psi\,\Delta t & 0\\
0 & 1 & v\cos\psi\,\Delta t & \sin\psi\,\Delta t & 0\\
0 & 0 & 1 & 0 & -\Delta t\\
0 & 0 & 0 & 1 & 0\\
0 & 0 & 0 & 0 & 1
\end{bmatrix}.
$$

### Nhiễu quá trình lấy từ đâu?

Sai lầm phổ biến nhất là chỉnh $Q$ bằng cảm tính. Với IMU, các tham số nên lấy từ **phương sai Allan**: mật độ phổ nhiễu góc ngẫu nhiên (ARW, đơn vị $\mathrm{rad}/\sqrt{\mathrm{s}}$) cho $\sigma_g$, và hệ số bước ngẫu nhiên tốc độ (RRW) cho $\sigma_b$. Khi đó ma trận nhiễu rời rạc xấp xỉ

$$
Q_k \approx G\,Q_c\,G^\top \Delta t, \qquad Q_c = \mathrm{diag}(\sigma_g^2,\ \sigma_a^2,\ \sigma_b^2),
$$

với $G$ ánh xạ các nguồn nhiễu vào các thành phần $(\psi, v, b_g)$. Chỉ riêng $\sigma_a$ là tham số "thiết kế" thật sự, phản ánh mức cơ động của xe.

## 2. Mô hình đo

**GNSS.** Sau khi chiếu kinh độ/vĩ độ sang ENU quanh một điểm gốc, phép đo là $\mathbf{z}_{gps} = [p_x, p_y]^\top + \mathbf{n}$ nên $H_{gps} = [I_2\ \ 0_{2\times3}]$. Nếu anten đặt lệch tâm xe một đoạn $\mathbf{l}$ (lever arm), mô hình đo phải là $\mathbf{p} + R(\psi)\mathbf{l}$; bỏ qua chi tiết này gây sai số tỉ lệ với vận tốc quay. Hiệp phương sai $R_{gps}$ nên lấy từ chỉ số độ chính xác mà máy thu báo (HDOP hoặc ma trận hiệp phương sai trong bản tin NMEA/UBX), không cố định.

**Odometry bánh xe.** Phép đo vận tốc dọc $z_{odo} = v + n_{odo}$, $H_{odo} = [0\ 0\ 0\ 1\ 0]$.

**Ràng buộc phi holonom (NHC).** Xe bánh không trượt ngang nên vận tốc ngang bằng không. Ta đưa ràng buộc này vào như một *phép đo giả* $z = 0$ với phương sai nhỏ. Trong mô hình 2D ở trên ràng buộc đã ngầm có trong động học; với mô hình 3D có vận tốc ba trục, NHC là nguồn thông tin quan trọng giúp ổn định góc hướng.

## 3. Khả quan sát: khi nào bias con quay ước lượng được?

Một bộ lọc chạy "đúng code" vẫn có thể cho kết quả vô nghĩa nếu trạng thái không khả quan sát. Xét ma trận khả quan sát cục bộ $\mathcal{O} = [H^\top,\ (HF)^\top,\ (HF^2)^\top, \dots]^\top$ của hệ tuyến tính hóa. Khi robot **đứng yên** ($v = 0$), các cột của $F$ ứng với $\psi$ có hệ số $v\sin\psi$, $v\cos\psi$ bằng không: GNSS không cung cấp thông tin về góc hướng, và $\psi$ cùng $b_g$ chỉ được ràng buộc qua tích phân con quay. Hệ quả:

- Góc hướng **không khả quan sát** khi đứng yên chỉ với GNSS đơn anten. Muốn có hướng ban đầu cần xe chuyển động, hoặc GNSS hai anten, hoặc từ kế.
- Khi xe đi thẳng đều, $b_g$ khả quan sát yếu: sai số bias làm hướng trôi, kéo theo vị trí lệch dần, và GNSS "nhìn thấy" độ lệch này sau một khoảng thời gian. Khi xe quay vòng, thông tin về bias mạnh lên rõ rệt.
- Khi đứng yên, có thể dùng **cập nhật vận tốc không** (ZUPT) và **cập nhật tốc độ góc không** (ZARU): $\omega_m - b_g = 0$ là phép đo trực tiếp của bias. Đây là cách rẻ nhất để giữ bias hội tụ.

Thực tế, nên theo dõi các giá trị riêng của $P$ theo thời gian: thành phần nào có phương sai không giảm trong một kịch bản chuyển động cho biết trạng thái đó không được kích thích đủ.

## 4. Những chi tiết làm nên khác biệt

1. **Chuẩn hóa góc trong phần dư.** Phần dư hướng $z_\psi - \hat\psi$ phải được đưa về $(-\pi, \pi]$, nếu không bộ lọc sẽ "nhảy" khi hướng đi qua $\pm\pi$.
2. **Dạng Joseph** cho cập nhật hiệp phương sai, $P^+ = (I-KH)P^-(I-KH)^\top + KRK^\top$, giữ $P$ đối xứng và xác định dương trước sai số làm tròn.
3. **Đo bất đồng bộ.** Mỗi cảm biến đến ở một thời điểm khác. Bộ lọc dự đoán tới đúng tem thời gian của phép đo rồi mới cập nhật. Với phép đo đến trễ (GNSS thường trễ 50–200 ms), giữ một bộ đệm trạng thái và cập nhật lại từ thời điểm đo.
4. **Loại phép đo ngoại lai bằng cổng $\chi^2$.** Với phần dư $\boldsymbol\nu$ và hiệp phương sai phần dư $S = HP^-H^\top + R$, khoảng cách Mahalanobis bình phương $d^2 = \boldsymbol\nu^\top S^{-1}\boldsymbol\nu$ tuân theo phân phối $\chi^2_m$ nếu mô hình đúng. Bỏ phép đo khi $d^2$ vượt ngưỡng, chẳng hạn phân vị 99% của $\chi^2_2$ là 9,21 với GNSS 2 chiều. Đây là phòng tuyến chính chống lại nhiễu đa đường.

## 5. Kiểm định tính nhất quán: NEES và NIS

Một bộ lọc **nhất quán** khi hiệp phương sai nó báo cáo khớp với sai số thực. Bar-Shalom và cộng sự đưa ra hai phép kiểm:

$$
\epsilon_k = \tilde{\mathbf{x}}_k^\top P_k^{-1}\tilde{\mathbf{x}}_k \quad\text{(NEES)}, \qquad
\eta_k = \boldsymbol\nu_k^\top S_k^{-1}\boldsymbol\nu_k \quad\text{(NIS)} .
$$

NEES cần trạng thái thật $\mathbf{x}$ nên chỉ dùng được trong mô phỏng; NIS dùng được cả với dữ liệu thật. Với $N$ lần chạy Monte Carlo, trung bình $\bar\epsilon_k$ nhân $N$ tuân theo $\chi^2_{Nn}$; ta kiểm tra $\bar\epsilon_k$ có nằm trong khoảng tin cậy 95% quanh $n$ (số chiều trạng thái) hay không. Diễn giải:

- $\bar\epsilon$ **lớn hơn** cận trên: bộ lọc quá tự tin. Thường do $Q$ quá nhỏ hoặc mô hình thiếu một nguồn sai số (bias, lever arm, trễ thời gian).
- $\bar\epsilon$ **nhỏ hơn** cận dưới: bộ lọc quá thận trọng, phản ứng chậm và loại bỏ nhầm thông tin tốt.

Đây là cách khách quan để chỉnh $Q$ và $R$, thay cho việc "nhìn đồ thị thấy mượt".

## 6. Cài đặt tối giản bằng Python

Đoạn mã dưới đây cài đặt bước dự đoán và cập nhật có cổng $\chi^2$. Nó đủ để chạy Monte Carlo trên quỹ đạo mô phỏng và vẽ NEES/NIS.

```python
import numpy as np
from scipy.stats import chi2

def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi

def predict(x, P, omega_m, dt, q):
    px, py, psi, v, bg = x
    x = np.array([px + v*np.cos(psi)*dt, py + v*np.sin(psi)*dt,
                  wrap(psi + (omega_m - bg)*dt), v, bg])
    F = np.eye(5)
    F[0, 2], F[0, 3] = -v*np.sin(psi)*dt, np.cos(psi)*dt
    F[1, 2], F[1, 3] = v*np.cos(psi)*dt, np.sin(psi)*dt
    F[2, 4] = -dt
    G = np.zeros((5, 3)); G[2, 0] = -1; G[3, 1] = 1; G[4, 2] = 1
    Q = G @ np.diag(q) @ G.T * dt
    return x, F @ P @ F.T + Q

def update(x, P, z, H, R, gate=0.99):
    nu = z - H @ x
    S = H @ P @ H.T + R
    nis = float(nu @ np.linalg.solve(S, nu))
    if nis > chi2.ppf(gate, df=len(z)):
        return x, P, nis, False          # reject outlier
    K = P @ H.T @ np.linalg.inv(S)
    I_KH = np.eye(len(x)) - K @ H
    x = x + K @ nu
    x[2] = wrap(x[2])
    P = I_KH @ P @ I_KH.T + K @ R @ K.T  # Joseph form
    return x, P, nis, True

H_gps = np.hstack([np.eye(2), np.zeros((2, 3))])
H_odo = np.array([[0, 0, 0, 1, 0.]])
```

## 7. Triển khai trên ROS 2: robot_localization

Trên ROS 2, gói `robot_localization` (Moore & Stouch, 2014) cài sẵn EKF/UKF 15 trạng thái. Kiến trúc chuẩn gồm hai bộ lọc: một EKF trong khung `odom` chỉ hợp nhất odometry và IMU để có ước lượng liên tục, mượt cho bộ điều khiển; một EKF trong khung `map` hợp nhất thêm GNSS (qua `navsat_transform_node`) để có vị trí tuyệt đối, chấp nhận nhảy nhỏ. Trích đoạn cấu hình EKF thứ hai:

```yaml
ekf_filter_node_map:
  ros__parameters:
    frequency: 50.0
    two_d_mode: true
    world_frame: map
    odom0: /wheel/odometry
    # x y z | roll pitch yaw | vx vy vz | vroll vpitch vyaw | ax ay az
    odom0_config: [false, false, false,  false, false, false,
                   true,  true,  false,  false, false, true,
                   false, false, false]
    imu0: /imu/data
    imu0_config: [false, false, false,  false, false, false,
                  false, false, false,  false, false, true,
                  true,  false, false]
    imu0_remove_gravitational_acceleration: true
    odom1: /odometry/gps          # output of navsat_transform_node
    odom1_config: [true,  true,  false,  false, false, false,
                   false, false, false,  false, false, false,
                   false, false, false]
    odom1_pose_rejection_threshold: 3.0   # Mahalanobis distance gate
```

Lưu ý `odom0_config` dùng $v_y$ của odometry (bằng 0 với xe vi sai): đó chính là ràng buộc phi holonom ở mục 2.

## 8. Kiểm chứng trong mô phỏng

Gazebo cung cấp sẵn cảm biến IMU và NavSat với nhiễu Gauss cấu hình được, nên có thể dựng toàn bộ chuỗi trên mà không cần phần cứng. Quy trình kiểm chứng nên gồm: (i) chạy nhiều lần với hạt giống nhiễu khác nhau để tính NEES trung bình; (ii) cố ý cắt GNSS trong 30–60 s để đo tốc độ trôi khi chỉ còn IMU và odometry; (iii) thêm phép đo GNSS ngoại lai để kiểm tra cổng $\chi^2$; (iv) cho xe đứng yên lâu để kiểm tra ZUPT/ZARU giữ được bias. Chỉ khi bộ lọc vượt qua các phép thử này trong mô phỏng mới nên đưa lên xe thật, nơi không có "trạng thái thật" để đối chiếu.

## Kết luận

EKF cho GNSS/IMU/odometry không khó về thuật toán, nhưng khó ở chỗ **mô hình hóa trung thực**: nhiễu lấy từ đặc tính cảm biến, các hiệu ứng hình học như lever arm, thời gian trễ, và hiểu trạng thái nào thực sự khả quan sát trong từng kiểu chuyển động. NEES/NIS biến việc chỉnh bộ lọc từ nghệ thuật thành phép kiểm thống kê. Ở bài sau, tôi sẽ mở rộng sang định vị bằng LiDAR, nơi phép đo không còn là vị trí mà là cả một đám mây điểm.

## Tài liệu tham khảo

1. Y. Bar-Shalom, X. R. Li, T. Kirubarajan. *Estimation with Applications to Tracking and Navigation*. Wiley, 2001.
2. S. Thrun, W. Burgard, D. Fox. *Probabilistic Robotics*. MIT Press, 2005.
3. P. D. Groves. *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*, 2nd ed. Artech House, 2013.
4. J. Solà. "Quaternion kinematics for the error-state Kalman filter." arXiv:1711.02508, 2017.
5. T. Moore, D. Stouch. "A generalized extended Kalman filter implementation for the Robot Operating System." *Intelligent Autonomous Systems 13*, 2014.
6. N. El-Sheimy, H. Hou, X. Niu. "Analysis and modeling of inertial sensors using Allan variance." *IEEE Trans. Instrumentation and Measurement*, 57(1), 2008.

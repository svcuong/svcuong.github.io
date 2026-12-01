---
title: Định vị bằng LiDAR cho phương tiện tự hành – từ đăng ký đám mây điểm đến LiDAR–inertial odometry
summary: Phân tích các bài toán cốt lõi của định vị bằng LiDAR – ICP điểm–mặt phẳng, NDT, bù méo chuyển động, suy biến hình học – và cách ghép chặt với IMU bằng bộ lọc lặp hoặc đồ thị nhân tố, kèm cấu hình cảm biến LiDAR trong Gazebo để kiểm chứng.
tags: LiDAR, SLAM, Localization, Factor graph, Gazebo
---

Khi GNSS bị che khuất – trong rừng, giữa các tòa nhà cao, trong hầm – LiDAR trở thành cảm biến định vị chủ lực của phương tiện tự hành. Khác với GNSS, LiDAR không đo vị trí mà đo **hình học của môi trường**: mỗi lần quét là hàng chục nghìn điểm. Vị trí được suy ra bằng cách tìm phép biến đổi khớp lần quét hiện tại với lần quét trước hoặc với bản đồ. Bài này đi qua các khối xây dựng của định vị bằng LiDAR và giải thích vì sao các hệ thống hiện đại đều ghép chặt LiDAR với IMU.

## 1. Đăng ký đám mây điểm

Cho hai tập điểm $\mathcal{P} = \{\mathbf{p}_i\}$ (lần quét hiện tại) và $\mathcal{Q}$ (lần quét trước hoặc bản đồ), ta tìm phép biến đổi cứng $T = (R, \mathbf{t}) \in SE(3)$ sao cho $T\mathcal{P}$ khớp với $\mathcal{Q}$.

### ICP điểm–điểm

Thuật toán ICP (Besl & McKay, 1992) lặp hai bước: ghép mỗi điểm với điểm gần nhất $\mathbf{q}_i$, rồi giải

$$
\min_{R,\mathbf{t}} \sum_i \lVert R\mathbf{p}_i + \mathbf{t} - \mathbf{q}_i \rVert^2 .
$$

Bài toán con này có nghiệm đóng qua phân tích SVD của ma trận hiệp phương sai chéo giữa hai tập điểm đã trừ trọng tâm (Arun và cộng sự, 1987). ICP điểm–điểm hội tụ chậm trên bề mặt phẳng vì điểm gần nhất hiếm khi là điểm tương ứng thật.

### ICP điểm–mặt phẳng

Thay vì khoảng cách tới điểm, ta dùng khoảng cách tới mặt phẳng tiếp tuyến tại $\mathbf{q}_i$ với pháp tuyến $\mathbf{n}_i$:

$$
\min_{R,\mathbf{t}} \sum_i \left( \mathbf{n}_i^\top (R\mathbf{p}_i + \mathbf{t} - \mathbf{q}_i) \right)^2 .
$$

Tuyến tính hóa với góc nhỏ, $R \approx I + [\boldsymbol\theta]_\times$, mỗi cặp điểm cho một phương trình tuyến tính theo $\boldsymbol\xi = [\boldsymbol\theta^\top, \mathbf{t}^\top]^\top$:

$$
\underbrace{\begin{bmatrix} (\mathbf{p}_i \times \mathbf{n}_i)^\top & \mathbf{n}_i^\top \end{bmatrix}}_{\mathbf{a}_i^\top} \boldsymbol\xi = \mathbf{n}_i^\top(\mathbf{q}_i - \mathbf{p}_i) .
$$

Xếp chồng các phương trình và giải bình phương tối thiểu $A^\top A\,\boldsymbol\xi = A^\top \mathbf{b}$ cho một bước Gauss–Newton. Dạng này hội tụ nhanh hơn nhiều trong môi trường nhân tạo và là nền tảng của LOAM, FAST-LIO.

```python
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

def point_to_plane_step(P, Q, Nq, tree, max_dist=1.0):
    """One Gauss-Newton step of point-to-plane ICP. P: (n,3) source, Q/Nq: target points/normals."""
    d, idx = tree.query(P, distance_upper_bound=max_dist)
    ok = np.isfinite(d)
    p, q, n = P[ok], Q[idx[ok]], Nq[idx[ok]]
    A = np.hstack([np.cross(p, n), n])          # (m,6)
    b = np.einsum("ij,ij->i", n, q - p)         # (m,)
    xi = np.linalg.solve(A.T @ A, A.T @ b)
    R = Rotation.from_rotvec(xi[:3]).as_matrix()
    return R, xi[3:], A.T @ A                   # also return the Hessian approximation

# usage: tree = cKDTree(Q); iterate P = (R @ P.T).T + t until the update is small
```

### NDT

Phép biến đổi phân bố chuẩn (NDT, Biber & Straßer 2003; Magnusson 2009) chia bản đồ thành lưới voxel, mỗi voxel được mô tả bằng một phân bố Gauss $\mathcal{N}(\boldsymbol\mu_j, \Sigma_j)$. Hàm mục tiêu là tổng log-likelihood của các điểm đã biến đổi. NDT không cần tìm điểm gần nhất, bộ nhớ gọn hơn đám mây điểm gốc, và là lựa chọn phổ biến cho **định vị trên bản đồ có trước**, ví dụ trong Autoware.

## 2. Ba nguồn sai số đặc thù của LiDAR

**Méo do chuyển động.** LiDAR cơ học quay 10–20 vòng mỗi giây; trong một vòng quét, xe đã di chuyển. Ở 15 m/s và 10 Hz, xe đi 1,5 m trong một lần quét: nếu coi mọi điểm cùng một thời điểm, đám mây điểm bị "kéo xiên". Cần **bù méo (deskew)**: nội suy tư thế theo tem thời gian của từng điểm, tốt nhất bằng tích phân IMU tần số cao.

**Suy biến hình học.** Trong hành lang dài hoặc đường hầm, các điểm không ràng buộc chuyển động dọc trục hành lang. Zhang, Kaess và Singh (2016) chỉ ra có thể phát hiện điều này qua **giá trị riêng nhỏ nhất** của ma trận $A^\top A$ ở trên: hướng của vector riêng tương ứng là hướng không quan sát được. Thay vì để bộ giải trôi tự do theo hướng đó, ta chỉ cập nhật trong không gian con khả quan sát và để IMU hoặc odometry chịu trách nhiệm hướng còn lại.

**Môi trường động.** Xe, người di chuyển tạo ra các tương ứng sai. Các kỹ thuật phổ biến: hàm mất mát bền vững (Huber, Cauchy) trong bình phương tối thiểu, loại điểm có phần dư lớn, hoặc dùng phân đoạn ngữ nghĩa để bỏ các lớp động.

## 3. Ghép lỏng và ghép chặt với IMU

Trong **ghép lỏng**, LiDAR odometry chạy độc lập và xuất ra tư thế, rồi tư thế này được đưa vào EKF như một phép đo cùng với IMU. Cách này đơn giản nhưng không khai thác được IMU khi LiDAR suy biến, và hiệp phương sai của tư thế LiDAR thường không được ước lượng đúng.

Trong **ghép chặt**, phần dư điểm–mặt phẳng được dùng *trực tiếp* như phép đo của bộ ước lượng chung, cùng với IMU. Có hai trường phái:

- **Bộ lọc Kalman lặp (IEKF).** FAST-LIO/FAST-LIO2 (Xu và cộng sự, 2021–2022) dự đoán bằng IMU, rồi lặp bước cập nhật với hàng nghìn phần dư điểm–mặt phẳng. Mẹo tính toán then chốt là dùng dạng độ lợi Kalman có độ phức tạp theo số chiều trạng thái, không theo số phép đo, giúp chạy thời gian thực trên máy tính nhúng.
- **Tối ưu hóa đồ thị nhân tố.** LIO-SAM (Shan và cộng sự, 2020) xây đồ thị gồm các nút tư thế và các nhân tố: nhân tố **tiền tích phân IMU** (Forster và cộng sự, 2017) giữa hai khung khóa, nhân tố LiDAR odometry, nhân tố GNSS khi có, và nhân tố **đóng vòng lặp**. Ước lượng MAP là

$$
\mathcal{X}^* = \arg\min_{\mathcal{X}} \sum_{k} \lVert \mathbf{r}_k(\mathcal{X}) \rVert^2_{\Sigma_k} ,
$$

được giải gia tăng bằng iSAM2 (Kaess và cộng sự, 2012). Đồ thị nhân tố có ưu thế rõ khi cần hợp nhất nhiều nguồn và sửa lại quá khứ khi phát hiện đóng vòng lặp – điều bộ lọc không làm được.

Một điểm tinh tế: tiền tích phân IMU cho phép tính sẵn chuyển động tương đối giữa hai khung khóa **độc lập với điểm tuyến tính hóa**, kèm Jacobian theo bias. Khi bias được cập nhật, phép đo IMU chỉ cần hiệu chỉnh bậc nhất thay vì tích phân lại từ đầu.

## 4. Đánh giá: ATE và RPE

Hai thước đo chuẩn (Sturm và cộng sự, 2012) là **sai số quỹ đạo tuyệt đối** (ATE) – RMSE vị trí sau khi căn chỉnh quỹ đạo ước lượng với quỹ đạo thật bằng một phép biến đổi cứng – và **sai số tư thế tương đối** (RPE) – sai số chuyển động tương đối trên các đoạn có độ dài cố định, phản ánh tốc độ trôi. Công cụ `evo` (Grupp, 2017) tính cả hai từ file quỹ đạo định dạng TUM hoặc KITTI. Báo cáo RPE theo phần trăm quãng đường như trên bộ dữ liệu KITTI giúp so sánh công bằng giữa các phương pháp.

## 5. Kiểm chứng trên Gazebo

Gazebo (bản Harmonic trở đi) có cảm biến `gpu_lidar` mô phỏng LiDAR nhiều tia trên GPU. Đoạn SDF dưới đây mô tả một LiDAR 16 tia, 10 Hz, gắn trên thân xe:

```xml
<sensor name="lidar" type="gpu_lidar">
  <pose>0 0 0.4 0 0 0</pose>
  <topic>lidar</topic>
  <update_rate>10</update_rate>
  <lidar>
    <scan>
      <horizontal>
        <samples>1800</samples>
        <resolution>1</resolution>
        <min_angle>-3.14159</min_angle>
        <max_angle>3.14159</max_angle>
      </horizontal>
      <vertical>
        <samples>16</samples>
        <resolution>1</resolution>
        <min_angle>-0.2618</min_angle>
        <max_angle>0.2618</max_angle>
      </vertical>
    </scan>
    <range>
      <min>0.5</min>
      <max>100.0</max>
      <resolution>0.01</resolution>
    </range>
    <noise>
      <type>gaussian</type>
      <mean>0.0</mean>
      <stddev>0.02</stddev>
    </noise>
  </lidar>
  <always_on>1</always_on>
  <visualize>true</visualize>
</sensor>
```

Thế giới mô phỏng cần plugin `gz-sim-sensors-system` (với `render_engine` là `ogre2`) và cầu nối `ros_gz_bridge` để đưa đám mây điểm sang ROS 2. Lưu ý một hạn chế quan trọng: cảm biến mô phỏng trả về toàn bộ lần quét **tại một thời điểm**, nên không tái hiện được méo do chuyển động. Muốn kiểm tra khâu bù méo phải tự gán tem thời gian cho từng điểm theo góc phương vị và biến dạng đám mây điểm theo quỹ đạo thật, hoặc dùng dữ liệu thật.

Các kịch bản kiểm chứng nên có: hành lang dài không đặc trưng (kiểm tra phát hiện suy biến), vòng kín lớn (kiểm tra đóng vòng lặp), và môi trường có vật thể di động (kiểm tra độ bền).

## Kết luận

Định vị bằng LiDAR là bài toán tối ưu hóa hình học, và độ chính xác của nó bị giới hạn bởi ba yếu tố ít liên quan đến bản thân thuật toán đăng ký: méo do chuyển động, suy biến hình học và môi trường động. Cả ba đều được giải quyết tốt nhất khi LiDAR được ghép chặt với IMU – qua bộ lọc lặp khi cần tốc độ, qua đồ thị nhân tố khi cần hợp nhất nhiều nguồn và đóng vòng lặp. Bài tiếp theo sẽ chuyển từ "robot đang ở đâu" sang "robot nên đi thế nào": bài toán lập quỹ đạo.

## Tài liệu tham khảo

1. P. J. Besl, N. D. McKay. "A method for registration of 3-D shapes." *IEEE TPAMI*, 14(2), 1992.
2. K. S. Arun, T. S. Huang, S. D. Blostein. "Least-squares fitting of two 3-D point sets." *IEEE TPAMI*, 9(5), 1987.
3. P. Biber, W. Straßer. "The normal distributions transform: a new approach to laser scan matching." *IEEE/RSJ IROS*, 2003.
4. J. Zhang, S. Singh. "LOAM: Lidar odometry and mapping in real-time." *Robotics: Science and Systems*, 2014.
5. J. Zhang, M. Kaess, S. Singh. "On degeneracy of optimization-based state estimation problems." *IEEE ICRA*, 2016.
6. C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza. "On-manifold preintegration for real-time visual–inertial odometry." *IEEE Trans. Robotics*, 33(1), 2017.
7. T. Shan và cộng sự. "LIO-SAM: Tightly-coupled lidar inertial odometry via smoothing and mapping." *IEEE/RSJ IROS*, 2020.
8. W. Xu, F. Zhang. "FAST-LIO: A fast, robust LiDAR-inertial odometry package by tightly-coupled iterated Kalman filter." *IEEE RA-L*, 6(2), 2021.
9. M. Kaess và cộng sự. "iSAM2: Incremental smoothing and mapping using the Bayes tree." *IJRR*, 31(2), 2012.
10. J. Sturm và cộng sự. "A benchmark for the evaluation of RGB-D SLAM systems." *IEEE/RSJ IROS*, 2012.

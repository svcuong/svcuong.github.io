---
title: Điều khiển dự báo mô hình phi tuyến (NMPC) bám quỹ đạo cho xe tự hành mặt đất và kiểm chứng trên ROS 2 – Gazebo
summary: Xây dựng NMPC bám quỹ đạo cho UGV từ mô hình động học, bàn về ổn định, thời gian thực (RTI, acados), bù trễ và hướng MPC học từ dữ liệu; kèm mã CasADi và kiến trúc nút điều khiển ROS 2 chạy với Gazebo.
tags: MPC, Intelligent control, UGV, ROS 2, Gazebo
---

Sau khi có quỹ đạo tham chiếu, robot cần một bộ điều khiển bám theo nó. Các bộ điều khiển hình học như Pure Pursuit hay Stanley đơn giản và bền, nhưng chúng không "nhìn trước" được khúc cua và không xử lý được ràng buộc một cách tường minh. **Điều khiển dự báo mô hình** (MPC) giải lặp lại một bài toán tối ưu trên cửa sổ thời gian hữu hạn, áp dụng đầu vào đầu tiên rồi dịch cửa sổ. Nhờ vậy MPC xử lý tự nhiên giới hạn góc lái, gia tốc, vận tốc, và cân bằng giữa sai số bám với độ êm. Bài này trình bày NMPC cho UGV từ mô hình đến triển khai trên ROS 2 và Gazebo.

## 1. Mô hình dự báo

Với vận tốc thấp và trung bình, **mô hình xe đạp động học** đủ chính xác cho xe Ackermann:

$$
\dot x = v\cos\theta,\quad \dot y = v\sin\theta,\quad \dot\theta = \frac{v}{L}\tan\delta,\quad \dot v = a .
$$

Kong và cộng sự (2015) so sánh mô hình động học với mô hình động lực học (có lốp) và chỉ ra rằng mô hình động học dùng được cho MPC khi gia tốc ngang còn nhỏ; ở gia tốc ngang lớn, lực lốp bão hòa và cần mô hình động lực học. Với robot vi sai, mô hình xe một bánh (unicycle) với đầu vào $(v, \omega)$ thay cho $(a, \delta)$.

Trên nền đất mềm, bánh xe **trượt**: vận tốc thực khác vận tốc lệnh. Có thể mở rộng mô hình bằng các hệ số trượt $\dot x = (1-s)\,v\cos\theta$ và ước lượng $s$ trực tuyến, hoặc học phần dư như mục 5.

### Sai số trong hệ tọa độ Frenet

Bám quỹ đạo thường được biểu diễn trong hệ Frenet gắn với đường tham chiếu: $s$ là hoành độ cong dọc đường, $e_y$ là sai số ngang, $e_\theta = \theta - \theta_r(s)$ là sai số hướng. Với độ cong tham chiếu $\kappa(s)$:

$$
\dot s = \frac{v\cos e_\theta}{1 - \kappa e_y},\qquad \dot e_y = v\sin e_\theta,\qquad \dot e_\theta = \frac{v}{L}\tan\delta - \kappa\,\dot s .
$$

Biểu diễn này làm hàm mục tiêu đơn giản (phạt trực tiếp $e_y$, $e_\theta$) và tách được bài toán *theo dõi đường* (path following) khỏi *bám thời gian* (trajectory tracking).

## 2. Bài toán NMPC

Tại mỗi chu kỳ, với trạng thái ước lượng $\hat{\mathbf{x}}$, ta giải

$$
\begin{aligned}
\min_{\mathbf{u}_{0:N-1}}\quad & \sum_{k=0}^{N-1} \left( \lVert \mathbf{x}_k - \mathbf{x}^{ref}_k \rVert_Q^2 + \lVert \mathbf{u}_k \rVert_R^2 + \lVert \Delta\mathbf{u}_k \rVert_{R_\Delta}^2 \right) + \lVert \mathbf{x}_N - \mathbf{x}^{ref}_N \rVert_{P}^2 \\
\text{s.t.}\quad & \mathbf{x}_0 = \hat{\mathbf{x}},\quad \mathbf{x}_{k+1} = f_d(\mathbf{x}_k, \mathbf{u}_k),\\
& \mathbf{u}_{\min} \le \mathbf{u}_k \le \mathbf{u}_{\max},\quad \lvert \Delta\delta_k \rvert \le \dot\delta_{\max}\Delta t .
\end{aligned}
$$

Số hạng $\Delta\mathbf{u}$ phạt thay đổi đầu vào, đồng thời giới hạn tốc độ đánh lái – một ràng buộc vật lý của cơ cấu lái thường bị quên. Với đường cong gấp, nên thêm ràng buộc gia tốc ngang $v^2\kappa \le a_{y,\max}$ để MPC tự giảm tốc trước khúc cua.

**Ổn định.** Lý thuyết MPC (Rawlings, Mayne, Diehl 2017) đảm bảo ổn định khi chi phí cuối $P$ là hàm Lyapunov điều khiển và có tập cuối bất biến. Trong thực tế, chọn tầm dự báo đủ dài – bao trùm ít nhất một khúc cua điển hình ở vận tốc khai thác – và lấy $P$ từ nghiệm phương trình Riccati của hệ tuyến tính hóa quanh quỹ đạo thẳng là cách làm phổ biến và hiệu quả.

## 3. Thời gian thực

Giải NLP đầy đủ đến hội tụ ở mỗi chu kỳ thường quá chậm cho 20–50 Hz trên máy tính nhúng. Các kỹ thuật chính:

- **Khởi tạo nóng:** dùng nghiệm chu kỳ trước dịch đi một bước làm điểm khởi đầu.
- **Lặp thời gian thực (RTI)** (Diehl và cộng sự, 2005): mỗi chu kỳ chỉ làm **một** bước SQP, chia thành pha chuẩn bị (tuyến tính hóa, có thể làm trước khi có phép đo mới) và pha phản hồi (giải QP rất nhanh khi phép đo đến). Do nghiệm thay đổi ít giữa hai chu kỳ, một bước SQP thường đủ.
- **Phần mềm chuyên dụng:** acados (Verschueren và cộng sự, 2022) sinh mã C với bộ giải QP có cấu trúc (HPIPM), đạt chu kỳ dưới mili giây cho bài toán cỡ xe tự hành. CasADi phù hợp để thử nghiệm nhanh như trong bài này.

**Bù trễ.** Hệ thống thật có trễ: ước lượng trạng thái trễ vài chục mili giây, cơ cấu lái phản hồi chậm. Cách đơn giản và hiệu quả: trước khi giải, tích phân mô hình từ $\hat{\mathbf{x}}$ tới thời điểm lệnh sẽ có hiệu lực bằng chính các đầu vào đã gửi trước đó. Bỏ qua trễ là nguyên nhân phổ biến nhất khiến MPC dao động khi chuyển từ mô phỏng sang xe thật.

## 4. Cài đặt với CasADi

Đoạn mã sau dựng NMPC cho robot vi sai (unicycle) bằng `casadi.Opti`, dùng lại một đối tượng bài toán và chỉ thay tham số mỗi chu kỳ:

```python
import casadi as ca
import numpy as np

class UnicycleNMPC:
    def __init__(self, N=20, dt=0.1, v_max=1.5, w_max=1.5):
        self.N, self.dt = N, dt
        opti = ca.Opti()
        X = opti.variable(3, N + 1)            # x, y, theta
        U = opti.variable(2, N)                # v, omega
        x0 = opti.parameter(3)
        ref = opti.parameter(3, N + 1)
        Q, R, Rd = np.diag([10, 10, 2]), np.diag([0.5, 0.5]), np.diag([1, 5])

        cost = 0
        for k in range(N):
            v, w, th = U[0, k], U[1, k], X[2, k]
            opti.subject_to(X[:, k+1] == X[:, k] + dt*ca.vertcat(v*ca.cos(th), v*ca.sin(th), w))
            e = X[:, k] - ref[:, k]
            e[2] = ca.atan2(ca.sin(e[2]), ca.cos(e[2]))      # wrap heading error
            cost += ca.mtimes([e.T, Q, e]) + ca.mtimes([U[:, k].T, R, U[:, k]])
            if k > 0:
                du = U[:, k] - U[:, k-1]
                cost += ca.mtimes([du.T, Rd, du])
        eN = X[:, N] - ref[:, N]
        cost += 5 * ca.mtimes([eN.T, Q, eN])

        opti.subject_to(X[:, 0] == x0)
        opti.subject_to(opti.bounded(0, U[0, :], v_max))
        opti.subject_to(opti.bounded(-w_max, U[1, :], w_max))
        opti.minimize(cost)
        opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "max_iter": 50})
        self.opti, self.X, self.U, self.x0, self.ref = opti, X, U, x0, ref

    def solve(self, x_hat, x_ref):
        self.opti.set_value(self.x0, x_hat)
        self.opti.set_value(self.ref, x_ref)
        sol = self.opti.solve()
        u, Xs = sol.value(self.U), sol.value(self.X)
        # warm start next call with the shifted solution
        self.opti.set_initial(self.U, np.hstack([u[:, 1:], u[:, -1:]]))
        self.opti.set_initial(self.X, np.hstack([Xs[:, 1:], Xs[:, -1:]]))
        return u[:, 0]
```

## 5. Từ MPC đến MPC học từ dữ liệu

Hiệu năng của MPC bị giới hạn bởi độ chính xác của mô hình. **MPC dựa trên học** (Hewing và cộng sự, 2020) giữ mô hình vật lý làm khung và học phần dư $\mathbf{x}_{k+1} = f_d(\mathbf{x}_k, \mathbf{u}_k) + g_\phi(\mathbf{x}_k, \mathbf{u}_k)$ từ dữ liệu vận hành, ví dụ bằng quá trình Gauss (GP) – cho cả giá trị trung bình lẫn độ bất định – hoặc mạng nơ-ron nhỏ. Độ bất định của GP có thể đưa vào ràng buộc dưới dạng *ràng buộc cơ hội*, giúp bộ điều khiển thận trọng hơn ở vùng trạng thái ít dữ liệu. Đây là hướng kết hợp tự nhiên giữa lý thuyết điều khiển và học máy: học chỉ phần mô hình còn thiếu, còn cấu trúc tối ưu và ràng buộc vẫn do MPC đảm bảo.

## 6. Kiểm chứng trên ROS 2 và Gazebo

Kiến trúc tối thiểu gồm: Gazebo mô phỏng xe với plugin `DiffDrive` (hoặc `AckermannSteering`) nhận `cmd_vel` và xuất odometry; `ros_gz_bridge` chuyển các chủ đề sang ROS 2; một nút EKF (bài đầu tiên) xuất trạng thái ước lượng; và nút NMPC chạy theo bộ định thời 10–20 Hz:

```python
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist

class NMPCNode(Node):
    def __init__(self):
        super().__init__("nmpc_tracker")
        self.ctrl = UnicycleNMPC(N=20, dt=0.1)
        self.x_hat, self.path = None, None
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 10)
        self.create_subscription(Path, "/plan", self.on_path, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(0.1, self.step)

    def step(self):
        if self.x_hat is None or self.path is None:
            return
        x_ref = self.reference_window()       # (3, N+1) from the nearest path point
        v, w = self.ctrl.solve(self.x_hat, x_ref)
        cmd = Twist(); cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.pub.publish(cmd)
    # on_odom / on_path / reference_window omitted for brevity
```

Nên đánh giá bằng các chỉ số định lượng trên cùng một tập quỹ đạo: RMSE và cực đại của sai số ngang, thời gian giải ở phân vị 95% và 99% (không phải trung bình – MPC thất bại ở các chu kỳ chậm nhất), số lần vi phạm ràng buộc, và năng lượng điều khiển. So sánh với Pure Pursuit làm đường cơ sở, và **thêm trễ nhân tạo** vào vòng điều khiển để kiểm tra khâu bù trễ trước khi lên xe thật. Gazebo cho phép thay đổi hệ số ma sát bề mặt để tái hiện hiện tượng trượt – một phép thử tốt cho mô hình trượt hoặc phần dư học được.

## Kết luận

NMPC mang lại cho UGV khả năng nhìn trước và tôn trọng ràng buộc, nhưng hiệu quả thực tế phụ thuộc vào ba yếu tố ngoài bản thân công thức tối ưu: mô hình đủ đúng ở chế độ vận hành, khả năng giải trong thời gian thực, và xử lý trễ. Học máy bổ sung phần mô hình còn thiếu mà không phá vỡ cấu trúc an toàn của MPC. Ở bài tiếp theo, tôi sẽ đi xa hơn: học trực tiếp chính sách điều khiển bằng học tăng cường trong MuJoCo.

## Tài liệu tham khảo

1. J. B. Rawlings, D. Q. Mayne, M. M. Diehl. *Model Predictive Control: Theory, Computation, and Design*, 2nd ed. Nob Hill, 2017.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli. "Kinematic and dynamic vehicle models for autonomous driving control design." *IEEE Intelligent Vehicles Symposium*, 2015.
3. M. Diehl, H. G. Bock, J. P. Schlöder. "A real-time iteration scheme for nonlinear optimization in optimal feedback control." *SIAM J. Control and Optimization*, 43(5), 2005.
4. R. Verschueren và cộng sự. "acados – a modular open-source framework for fast embedded optimal control." *Mathematical Programming Computation*, 14, 2022.
5. L. Hewing, K. P. Wabersich, M. Menner, M. N. Zeilinger. "Learning-based model predictive control: Toward safe learning in control." *Annual Review of Control, Robotics, and Autonomous Systems*, 3, 2020.
6. S. Thrun và cộng sự. "Stanley: The robot that won the DARPA Grand Challenge." *Journal of Field Robotics*, 23(9), 2006.
7. R. C. Coulter. "Implementation of the Pure Pursuit path tracking algorithm." Carnegie Mellon University, CMU-RI-TR-92-01, 1992.

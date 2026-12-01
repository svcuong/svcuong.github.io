---
title: Lập quỹ đạo cho robot di động – từ tìm kiếm Hybrid A* đến tối ưu hóa quỹ đạo khả thi động học
summary: Phân cấp bài toán lập quỹ đạo, vì sao A* trên lưới không đủ cho xe có ràng buộc phi holonom, cách Hybrid A* kết hợp tìm kiếm rời rạc với trạng thái liên tục, và cách làm mịn kết quả bằng tối ưu hóa quỹ đạo với CasADi.
tags: Motion planning, Hybrid A*, Trajectory optimization, CasADi, Nav2
---

Bộ định vị trả lời câu hỏi "robot đang ở đâu"; bộ lập quỹ đạo trả lời "robot nên đi thế nào". Với robot di động có ràng buộc động học – xe Ackermann, xe kéo, robot vi sai có giới hạn gia tốc – câu trả lời không chỉ là một đường tránh vật cản mà là một **quỹ đạo**: hàm của thời gian, khả thi về động học, thỏa các giới hạn vận tốc, gia tốc, góc lái, và tối ưu theo một tiêu chí nào đó. Bài này đi từ tìm kiếm đồ thị đến tối ưu hóa liên tục, theo đúng cách hai họ phương pháp này được kết hợp trong các hệ thống thực tế.

## 1. Phân cấp bài toán

Hầu hết các ngăn xếp dẫn đường chia bài toán thành ba tầng:

1. **Lập đường toàn cục** trên bản đồ (hàng trăm mét), tần số thấp, chấp nhận mô hình đơn giản.
2. **Lập quỹ đạo cục bộ** trong cửa sổ vài chục mét quanh robot, tần số 5–20 Hz, dùng mô hình động học đầy đủ và vật cản động.
3. **Điều khiển bám** quỹ đạo, tần số 20–100 Hz – chủ đề của bài sau.

Ranh giới giữa các tầng không cứng: MPC có thể vừa lập quỹ đạo cục bộ vừa điều khiển. Nhưng việc phân tầng giúp mỗi bài toán con đủ nhỏ để giải trong thời gian thực.

## 2. Vì sao A* trên lưới chưa đủ

A* tìm đường ngắn nhất trên đồ thị với hàm ưu tiên $f(n) = g(n) + h(n)$, trong đó $g$ là chi phí đã đi và $h$ là ước lượng chi phí còn lại. Nếu $h$ **chấp nhận được** (không bao giờ ước lượng quá), A* trả về đường tối ưu. Trên lưới 8 hướng, đường tìm được gồm các đoạn thẳng nối tâm ô với góc gấp 45°. Xe Ackermann với bán kính quay tối thiểu $R_{\min}$ không thể đi theo đường như vậy, và việc "làm mịn" hậu kỳ không đảm bảo kết quả còn tránh được vật cản.

## 3. Hybrid A*

Hybrid A* (Dolgov và cộng sự, 2010), dùng trên xe tự hành Junior của Stanford tại DARPA Urban Challenge, giải quyết vấn đề này bằng ý tưởng: **tìm kiếm trên lưới rời rạc nhưng lưu trạng thái liên tục**.

- Không gian trạng thái là $(x, y, \theta)$, được rời rạc hóa thành ô 3 chiều chỉ để **cắt tỉa**: mỗi ô giữ tối đa một nút.
- Mỗi nút được mở rộng bằng các **nguyên thủy chuyển động** tích phân từ mô hình xe đạp, ví dụ góc lái $\delta \in \{-\delta_{\max}, 0, \delta_{\max}\}$, đi tiến và lùi, trên một cung dài cố định. Nút con lưu tọa độ **liên tục** chính xác, nên đường tìm được luôn khả thi về động học.
- Hàm heuristic là cực đại của hai heuristic chấp nhận được: (i) độ dài đường **Reeds–Shepp** tới đích bỏ qua vật cản – nắm được ràng buộc phi holonom; (ii) khoảng cách 2D trên bản đồ vật cản tính bằng Dijkstra ngược từ đích – nắm được ngõ cụt và hành lang.
- **Mở rộng giải tích:** định kỳ thử nối thẳng nút hiện tại tới đích bằng đường Reeds–Shepp; nếu đường này không va chạm thì dừng tìm kiếm sớm. Kỹ thuật này tăng tốc rõ rệt ở giai đoạn cuối khi cần vào đúng tư thế đích, như khi đỗ xe.

Mô hình xe đạp động học dùng để sinh nguyên thủy là

$$
\dot x = v\cos\theta,\qquad \dot y = v\sin\theta,\qquad \dot\theta = \frac{v}{L}\tan\delta ,
$$

với $L$ là chiều dài cơ sở. Đổi lại tính khả thi, Hybrid A* mất tính đầy đủ và tối ưu tuyệt đối: hai trạng thái liên tục khác nhau rơi vào cùng ô thì một trong hai bị bỏ. Trong thực tế, đường tìm được gần tối ưu và đủ tốt để làm **khởi tạo** cho bước tối ưu hóa.

Trên ROS 2, Nav2 cung cấp `nav2_smac_planner` với ba biến thể: 2D A*, Hybrid A* (mô hình Dubins hoặc Reeds–Shepp) và State Lattice. Đây là lựa chọn mặc định hợp lý cho xe Ackermann hoặc xe có kích thước lớn so với hành lang.

## 4. Tối ưu hóa quỹ đạo

Đường do tìm kiếm sinh ra vẫn có độ cong thay đổi đột ngột tại chỗ nối các nguyên thủy và chưa có tham số hóa thời gian. Bước tiếp theo là giải một **bài toán điều khiển tối ưu** (OCP):

$$
\begin{aligned}
\min_{\mathbf{x}(\cdot),\,\mathbf{u}(\cdot),\,T}\quad & \int_0^T \left( \mathbf{u}^\top R\,\mathbf{u} + w_T \right) dt \\
\text{s.t.}\quad & \dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u}),\quad \mathbf{x}(0) = \mathbf{x}_0,\quad \mathbf{x}(T) = \mathbf{x}_f,\\
& \mathbf{u}_{\min} \le \mathbf{u} \le \mathbf{u}_{\max},\quad g(\mathbf{x}) \ge 0 \ \text{(tránh va chạm)} .
\end{aligned}
$$

Hàm mục tiêu cân bằng giữa độ êm (năng lượng điều khiển) và thời gian. Phương pháp **trực tiếp** rời rạc hóa OCP thành bài toán quy hoạch phi tuyến (NLP): *bắn đa điểm* (multiple shooting) coi trạng thái tại mỗi nút là biến và ép liên tục bằng ràng buộc tích phân, *phối hợp* (collocation) xấp xỉ quỹ đạo bằng đa thức trên mỗi đoạn. Bài toán NLP được giải bằng IPOPT (phương pháp điểm trong).

Ràng buộc va chạm là phần khó vì nó không lồi. Cách thực dụng: biểu diễn xe bằng vài đường tròn phủ thân xe, và yêu cầu khoảng cách từ tâm mỗi đường tròn tới vật cản lớn hơn bán kính. Với vật cản đa giác, OBCA (Zhang, Liniger, Borrelli 2021) dùng đối ngẫu để viết ràng buộc khoảng cách giữa hai tập lồi dưới dạng trơn. **Khởi tạo bằng nghiệm Hybrid A*** gần như bắt buộc: bộ giải cục bộ như IPOPT sẽ hội tụ về nghiệm tối ưu cục bộ gần với điểm khởi đầu, và đường khả thi từ tìm kiếm đảm bảo đó là một nghiệm "đúng phía" của các vật cản.

### Ví dụ với CasADi

Đoạn mã dưới đây giải bài toán chuyển xe từ một tư thế tới tư thế khác với thời gian tự do, tránh một vật cản tròn, bằng bắn đa điểm với tích phân RK4:

```python
import casadi as ca
import numpy as np

L, N = 2.7, 60                       # wheelbase [m], number of intervals
opti = ca.Opti()
X = opti.variable(4, N + 1)          # x, y, theta, v
U = opti.variable(2, N)              # acceleration, steering angle
T = opti.variable()                  # free final time
dt = T / N

def f(x, u):
    return ca.vertcat(x[3]*ca.cos(x[2]), x[3]*ca.sin(x[2]),
                      x[3]/L*ca.tan(u[1]), u[0])

for k in range(N):                   # RK4 multiple shooting
    k1 = f(X[:, k], U[:, k]); k2 = f(X[:, k] + dt/2*k1, U[:, k])
    k3 = f(X[:, k] + dt/2*k2, U[:, k]); k4 = f(X[:, k] + dt*k3, U[:, k])
    opti.subject_to(X[:, k+1] == X[:, k] + dt/6*(k1 + 2*k2 + 2*k3 + k4))

obs, r_safe = np.array([10.0, 1.0]), 2.5
for k in range(N + 1):               # stay outside the obstacle disc
    opti.subject_to(ca.sumsqr(X[:2, k] - obs) >= r_safe**2)

opti.subject_to(X[:, 0] == [0, 0, 0, 0])
opti.subject_to(X[:, N] == [20, 3, 0, 0])
opti.subject_to(opti.bounded(-3, U[0, :], 2))        # m/s^2
opti.subject_to(opti.bounded(-0.5, U[1, :], 0.5))    # rad
opti.subject_to(opti.bounded(-1, X[3, :], 10))       # m/s
opti.subject_to(opti.bounded(1, T, 60))

opti.minimize(T + 0.1*ca.sumsqr(U[0, :]) + 5*ca.sumsqr(U[1, :]))

# Initial guess on the correct side of the obstacle (in practice: the Hybrid A* path).
# A straight line through the obstacle would start the solver in an infeasible region.
s = np.linspace(0, 1, N + 1)
x_init, y_init = 20*s, 3*s + 3.5*np.sin(np.pi*s)
opti.set_initial(X[0, :], x_init)
opti.set_initial(X[1, :], y_init)
opti.set_initial(X[2, :], np.arctan2(np.gradient(y_init), np.gradient(x_init)))
opti.set_initial(X[3, :], 1.5)
opti.set_initial(T, 15)
opti.solver("ipopt")
sol = opti.solve()
```

Nếu thay khởi tạo trên bằng một đường thẳng cắt qua vật cản, IPOPT thường dừng ở trạng thái `Restoration_Failed` – minh họa trực tiếp vai trò của khởi tạo đã nói ở trên. Trong ứng dụng thật, khởi tạo `X` bằng đường Hybrid A* đã tham số hóa thời gian, và thêm phạt đạo hàm góc lái để tránh đánh lái giật.

## 5. Các họ phương pháp khác

- **Lấy mẫu:** RRT* (Karaman & Frazzoli, 2011) tối ưu tiệm cận và mạnh trong không gian nhiều chiều như cánh tay robot, nhưng hội tụ chậm và quỹ đạo cần làm mịn.
- **Đa thức theo tính phẳng vi phân:** với UAV nhiều cánh, quỹ đạo vị trí và góc yaw quyết định toàn bộ trạng thái và đầu vào. Quỹ đạo *minimum-snap* (Mellinger & Kumar, 2011) dạng đa thức từng đoạn được tìm bằng một bài toán QP, rất nhanh.
- **Dải đàn hồi theo thời gian (TEB):** Rösmann và cộng sự tối ưu hóa chuỗi tư thế kèm khoảng thời gian bằng bình phương tối thiểu thưa, phù hợp lập quỹ đạo cục bộ cho robot di động với vật cản động.

## 6. Kiểm chứng

Trên Gazebo với Nav2, quy trình kiểm chứng nên đo các chỉ số định lượng thay vì chỉ quan sát: tỉ lệ thành công trên một tập kịch bản sinh ngẫu nhiên (vị trí vật cản, tư thế đích), thời gian tính toán ở phân vị 95%, khoảng cách nhỏ nhất tới vật cản, và độ giật (đạo hàm gia tốc) dọc quỹ đạo. Các kịch bản khó nên có: đỗ xe song song, hành lang chữ U hẹp hơn đường kính quay vòng (bắt buộc phải lùi), và vật cản xuất hiện đột ngột để kiểm tra khả năng lập lại quỹ đạo.

## Kết luận

Tìm kiếm và tối ưu hóa bổ sung cho nhau: tìm kiếm có tính toàn cục và tìm ra lớp đồng luân đúng (đi bên trái hay bên phải vật cản), tối ưu hóa cho chất lượng cục bộ và tính khả thi động học chặt chẽ. Chuỗi "Hybrid A* → tối ưu hóa quỹ đạo khởi tạo nóng" là mẫu thiết kế đã được kiểm chứng trên nhiều hệ thống xe tự hành. Bài tiếp theo sẽ xét tầng cuối cùng: bám quỹ đạo bằng điều khiển dự báo mô hình phi tuyến.

## Tài liệu tham khảo

1. P. E. Hart, N. J. Nilsson, B. Raphael. "A formal basis for the heuristic determination of minimum cost paths." *IEEE Trans. Systems Science and Cybernetics*, 4(2), 1968.
2. D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel. "Path planning for autonomous vehicles in unknown semi-structured environments." *IJRR*, 29(5), 2010.
3. J. A. Reeds, L. A. Shepp. "Optimal paths for a car that goes both forwards and backwards." *Pacific Journal of Mathematics*, 145(2), 1990.
4. S. Karaman, E. Frazzoli. "Sampling-based algorithms for optimal motion planning." *IJRR*, 30(7), 2011.
5. D. Mellinger, V. Kumar. "Minimum snap trajectory generation and control for quadrotors." *IEEE ICRA*, 2011.
6. C. Rösmann, F. Hoffmann, T. Bertram. "Integrated online trajectory planning and optimization in distinctive topologies." *Robotics and Autonomous Systems*, 88, 2017.
7. X. Zhang, A. Liniger, F. Borrelli. "Optimization-based collision avoidance." *IEEE Trans. Control Systems Technology*, 29(3), 2021.
8. J. A. E. Andersson và cộng sự. "CasADi: a software framework for nonlinear optimization and optimal control." *Mathematical Programming Computation*, 11, 2019.
9. S. Macenski và cộng sự. "The Marathon 2: A navigation system." *IEEE/RSJ IROS*, 2020.

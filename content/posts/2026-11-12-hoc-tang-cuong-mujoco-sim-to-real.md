---
title: Học tăng cường cho điều khiển robot trong MuJoCo – từ mô hình MJCF đến chuyển giao sim-to-real
summary: Cách đặt bài toán điều khiển robot thành MDP, thiết kế quan sát – hành động – phần thưởng, chọn giữa PPO và SAC, và các kỹ thuật ngẫu nhiên hóa miền, mô hình cơ cấu chấp hành, học tăng cường phần dư để chính sách học trong MuJoCo chạy được trên robot thật.
tags: Reinforcement learning, MuJoCo, Sim-to-real, PPO, Robot
---

Bốn bài trước đi theo con đường cổ điển: mô hình hóa, ước lượng, lập quỹ đạo, rồi điều khiển dựa trên mô hình. Học tăng cường (RL) đi theo hướng khác: robot **tự học chính sách** $\pi(\mathbf{a} \mid \mathbf{o})$ ánh xạ quan sát sang hành động bằng cách thử và sai trong mô phỏng. RL đã đạt những kết quả mà phương pháp cổ điển khó làm được – chẳng hạn robot bốn chân di chuyển trên địa hình phức tạp (Hwangbo và cộng sự, 2019) – nhưng cái giá là hàng triệu đến hàng tỉ bước mô phỏng và khoảng cách giữa mô phỏng với thực tế. Bài này bàn về cách làm RL cho điều khiển robot một cách có phương pháp, với MuJoCo làm môi trường mô phỏng.

## 1. Vì sao MuJoCo?

MuJoCo (Todorov, Erez, Tassa 2012) là bộ mô phỏng động lực học vật rắn với **mô hình tiếp xúc mềm** được giải bằng tối ưu hóa lồi, cho phép bước thời gian lớn mà vẫn ổn định và tính nhanh. Từ khi được mở mã nguồn (2022), MuJoCo trở thành chuẩn mực cho nghiên cứu RL trong robot học, với bản MJX chạy trên GPU/TPU qua JAX để mô phỏng song song hàng nghìn môi trường.

So với Gazebo, hai công cụ phục vụ hai mục đích khác nhau. **Gazebo** mạnh về *tích hợp hệ thống*: cảm biến (LiDAR, camera, GNSS), cầu nối ROS 2, kiểm tra toàn bộ ngăn xếp phần mềm như ở các bài trước. **MuJoCo** mạnh về *động lực học tiếp xúc chính xác và tốc độ*, điều RL cần nhất. Quy trình hợp lý là huấn luyện chính sách trong MuJoCo, rồi kiểm chứng chính sách đó trong ngăn xếp ROS 2 trên Gazebo trước khi lên robot thật.

## 2. Mô hình MJCF

Robot được mô tả bằng file MJCF (XML). Ví dụ một robot vi sai hai bánh với bánh tự lựa không ma sát:

```xml
<mujoco model="diffdrive">
  <option timestep="0.002" integrator="implicitfast"/>
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="floor" type="plane" size="20 20 0.1" friction="1 0.005 0.0001"/>
    <body name="chassis" pos="0 0 0.08">
      <freejoint/>
      <geom type="box" size="0.2 0.15 0.04" mass="5"/>
      <geom name="caster" type="sphere" size="0.03" pos="0.15 0 -0.05" condim="1" mass="0.1"/>
      <body name="wheel_l" pos="-0.05 0.18 0">
        <joint name="left" type="hinge" axis="0 1 0" damping="0.01"/>
        <geom type="cylinder" size="0.08 0.02" euler="90 0 0" mass="0.5"/>
      </body>
      <body name="wheel_r" pos="-0.05 -0.18 0">
        <joint name="right" type="hinge" axis="0 1 0" damping="0.01"/>
        <geom type="cylinder" size="0.08 0.02" euler="90 0 0" mass="0.5"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <velocity name="v_left"  joint="left"  kv="2" ctrlrange="-12 12"/>
    <velocity name="v_right" joint="right" kv="2" ctrlrange="-12 12"/>
  </actuator>
</mujoco>
```

Bộ chấp hành `velocity` mô phỏng vòng điều khiển vận tốc trong động cơ với độ lợi `kv` – một chi tiết quan trọng cho sim-to-real ở mục 5. Mô phỏng bằng các hàm Python chính thức:

```python
import mujoco
m = mujoco.MjModel.from_xml_path("diffdrive.xml")
d = mujoco.MjData(m)
d.ctrl[:] = [5.0, 6.0]            # wheel speed commands [rad/s]
for _ in range(500):              # 1 s of simulation
    mujoco.mj_step(m, d)
print(d.qpos[:3])                 # chassis position from the free joint
```

## 3. Đặt bài toán thành MDP

Bài toán điều khiển trở thành quá trình quyết định Markov với mục tiêu cực đại hóa tổng phần thưởng chiết khấu $J(\pi) = \mathbb{E}_\pi\!\left[\sum_t \gamma^t r_t\right]$. Ba lựa chọn thiết kế quyết định thành bại – nhiều hơn cả lựa chọn thuật toán:

**Quan sát.** Chỉ dùng những gì robot thật đo được, biểu diễn trong **hệ tọa độ thân xe** để chính sách bất biến với vị trí tuyệt đối: ví dụ vị trí đích tương đối, $\sin$ và $\cos$ của sai số hướng thay vì góc thô (tránh gián đoạn tại $\pm\pi$), vận tốc ước lượng và hành động ở bước trước. Chuẩn hóa từng thành phần về cùng cỡ độ lớn.

**Hành động.** Đặt hành động ở mức trừu tượng mà bộ điều khiển cấp thấp xử lý tốt, ví dụ vận tốc bánh xe hoặc $(v, \omega)$ thay vì mô-men xoắn, và chạy chính sách ở tần số thấp hơn mô phỏng (ví dụ 20 Hz so với 500 Hz). Điều này rút ngắn chân trời bài toán và giúp chuyển giao dễ hơn.

**Phần thưởng.** Phần thưởng thưa (chỉ thưởng khi tới đích) khó học; phần thưởng dày dễ bị "khai thác" theo những cách không mong muốn. **Định hình phần thưởng dựa trên thế năng** (Ng, Harada, Russell 1999) cho một cách định hình an toàn:

$$
r'_t = r_t + \gamma\,\Phi(s_{t+1}) - \Phi(s_t),
$$

với $\Phi(s)$ là thế năng, ví dụ âm khoảng cách tới đích. Dạng này **không thay đổi chính sách tối ưu**, chỉ làm tín hiệu học dày hơn. Bổ sung các số hạng phạt nhỏ cho độ lớn và độ biến thiên của hành động để chính sách êm, tránh dao động tần số cao mà động cơ thật không đáp ứng được.

## 4. PPO hay SAC?

**PPO** (Schulman và cộng sự, 2017) là thuật toán *on-policy* tối ưu hàm mục tiêu thay thế có cắt:

$$
L^{\mathrm{CLIP}}(\phi) = \mathbb{E}_t\!\left[ \min\!\left( \rho_t(\phi)\hat A_t,\ \mathrm{clip}(\rho_t(\phi), 1-\epsilon, 1+\epsilon)\hat A_t \right) \right], \qquad \rho_t = \frac{\pi_\phi(\mathbf{a}_t\mid\mathbf{o}_t)}{\pi_{\phi_{old}}(\mathbf{a}_t\mid\mathbf{o}_t)},
$$

với lợi thế $\hat A_t$ ước lượng bằng GAE. PPO ổn định, ít nhạy với siêu tham số và tận dụng tốt mô phỏng song song quy mô lớn – lựa chọn mặc định khi mô phỏng rẻ.

**SAC** (Haarnoja và cộng sự, 2018) là thuật toán *off-policy* cực đại hóa phần thưởng cộng entropy của chính sách. Nhờ bộ đệm kinh nghiệm, SAC hiệu quả mẫu hơn đáng kể – lựa chọn tốt khi mô phỏng đắt hoặc khi muốn tinh chỉnh tiếp trên robot thật.

Với Gymnasium và Stable-Baselines3, khung huấn luyện chỉ vài dòng:

```python
import numpy as np
import gymnasium as gym
from gymnasium import spaces
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env

class GoToGoalEnv(gym.Env):
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path("diffdrive.xml")
        self.d = mujoco.MjData(self.m)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(6,), dtype=np.float32)
        self.frame_skip = 25                       # 500 Hz physics -> 20 Hz policy
    # reset(): randomize goal, friction, mass (Section 5) and return the first observation
    # step(): d.ctrl = 12*action; mj_step x frame_skip; potential-based reward; termination

env = make_vec_env(GoToGoalEnv, n_envs=16)
model = PPO("MlpPolicy", env, n_steps=1024, batch_size=4096, gamma=0.99, verbose=1)
model.learn(total_timesteps=5_000_000)
```

## 5. Thu hẹp khoảng cách sim-to-real

Một chính sách đạt điểm cao trong mô phỏng có thể thất bại hoàn toàn trên robot thật vì nó khai thác những chi tiết mô phỏng không đúng với thực tế. Các kỹ thuật chính:

- **Ngẫu nhiên hóa miền** (Tobin và cộng sự, 2017): ở mỗi tập, lấy mẫu ngẫu nhiên các tham số vật lý – khối lượng, ma sát, độ lợi `kv`, độ trễ – trong khoảng bao trùm giá trị thực. Chính sách buộc phải bền với cả họ mô hình, và robot thật trở thành "một mẫu nữa" trong phân bố đó. Ngẫu nhiên hóa quá rộng làm chính sách bảo thủ; nên bắt đầu từ khoảng hẹp quanh giá trị nhận dạng được.
- **Mô hình hóa cơ cấu chấp hành:** Hwangbo và cộng sự (2019) chỉ ra động lực học động cơ là nguồn sai khác lớn nhất và học một **mạng cơ cấu chấp hành** từ dữ liệu thật để đưa vào mô phỏng. Ở mức đơn giản hơn: mô phỏng độ trễ truyền thông, giới hạn băng thông và lượng tử hóa encoder.
- **Nhiễu quan sát và trễ:** thêm nhiễu với phương sai lấy từ đặc tính cảm biến thật – đúng các tham số đã dùng cho EKF ở bài đầu tiên.
- **Học tăng cường phần dư** (Johannink và cộng sự, 2019): thay vì học từ đầu, chính sách chỉ học phần hiệu chỉnh cộng vào một bộ điều khiển cổ điển, $\mathbf{u} = \mathbf{u}_{\mathrm{MPC}} + \pi_\phi(\mathbf{o})$. Bộ điều khiển cổ điển cung cấp hành vi cơ bản an toàn và giúp học nhanh hơn nhiều; RL bù phần mô hình không nắm được, như trượt bánh hay ma sát phi tuyến.

## 6. Đánh giá nghiêm túc

RL có phương sai lớn giữa các lần chạy, nên báo cáo kết quả từ một hạt giống ngẫu nhiên là không đủ. Henderson và cộng sự (2018) và Agarwal và cộng sự (2021) khuyến nghị: huấn luyện với nhiều hạt giống (ít nhất 5–10), báo cáo trung bình liên tứ phân vị (IQM) kèm khoảng tin cậy bootstrap thay vì chỉ giá trị trung bình, và đánh giá trên **các tham số vật lý chưa thấy khi huấn luyện** để đo độ bền. Đối với điều khiển, bên cạnh tổng phần thưởng nên báo cáo các chỉ số kỹ thuật: tỉ lệ tới đích, sai số bám, năng lượng điều khiển, độ êm của hành động – để so sánh được với các bộ điều khiển dựa trên mô hình.

## Kết luận

Học tăng cường không thay thế lý thuyết điều khiển mà bổ sung cho nó. Thành công của RL trong robot học đến từ việc kết hợp tri thức miền: chọn quan sát và hành động có ý nghĩa vật lý, định hình phần thưởng mà không đổi bài toán, mô hình hóa trung thực cơ cấu chấp hành và cảm biến, và tận dụng bộ điều khiển cổ điển làm nền. MuJoCo cho tốc độ để học; Gazebo và ROS 2 cho môi trường tích hợp để kiểm chứng. Kết hợp cả hai là con đường thực tế để đưa trí tuệ nhân tạo vào hệ thống điều khiển thật.

## Tài liệu tham khảo

1. E. Todorov, T. Erez, Y. Tassa. "MuJoCo: A physics engine for model-based control." *IEEE/RSJ IROS*, 2012.
2. J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov. "Proximal policy optimization algorithms." arXiv:1707.06347, 2017.
3. T. Haarnoja, A. Zhou, P. Abbeel, S. Levine. "Soft actor-critic: Off-policy maximum entropy deep reinforcement learning with a stochastic actor." *ICML*, 2018.
4. A. Y. Ng, D. Harada, S. Russell. "Policy invariance under reward transformations: Theory and application to reward shaping." *ICML*, 1999.
5. J. Tobin và cộng sự. "Domain randomization for transferring deep neural networks from simulation to the real world." *IEEE/RSJ IROS*, 2017.
6. J. Hwangbo và cộng sự. "Learning agile and dynamic motor skills for legged robots." *Science Robotics*, 4(26), 2019.
7. T. Johannink và cộng sự. "Residual reinforcement learning for robot control." *IEEE ICRA*, 2019.
8. P. Henderson và cộng sự. "Deep reinforcement learning that matters." *AAAI*, 2018.
9. R. Agarwal và cộng sự. "Deep reinforcement learning at the edge of the statistical precipice." *NeurIPS*, 2021.
10. A. Raffin và cộng sự. "Stable-Baselines3: Reliable reinforcement learning implementations." *JMLR*, 22(268), 2021.

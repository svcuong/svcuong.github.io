---
title: SVD – hiểu từ gốc đến ứng dụng trong điều khiển và robot
summary: Phân rã giá trị kỳ dị từ hình dung xoay – kéo giãn – xoay, qua định nghĩa, số điều kiện, các bẫy tính toán và chọn hạng khi dữ liệu có nhiễu, đến ứng dụng trong hệ MIMO, mức độ quan sát được, căn bậc hai hiệp phương sai cho UKF, thuật toán Kabsch khớp đám điểm và phát hiện cảm biến lỗi – kèm code numpy chạy thật.
tags: SVD, Linear algebra, Control, Robotics, Python
---

Singular Value Decomposition (SVD) có lẽ là phép phân rã ma trận mình gặp lại nhiều nhất, dù đang làm việc gì. Hồi trước mình dùng PCA, POD, giả nghịch đảo như những công cụ riêng lẻ, mỗi cái một kiểu. Đến khi ngồi lại học SVD cho kỹ mới nhận ra phần lớn chúng là cùng một thứ. Tất cả đều là SVD của một ma trận nào đó, chỉ khác ở chỗ dữ liệu được thu thập và xử lý trước ra sao. DMD, balanced truncation, thuật toán Kabsch để khớp đám điểm LiDAR cũng vậy.

Note này mình viết để tự ôn lại, và cũng mong giúp được ai đang bắt đầu tìm hiểu mảng điều khiển, robot. Thứ tự đi từ hình dung trực quan, sang phần toán, rồi mấy cái bẫy hay gặp khi tính, và cuối cùng là những chỗ SVD thực sự được dùng trong định vị, lọc Kalman và điều khiển.

Để đọc thoải mái, bạn chỉ cần biết nhân ma trận, véc-tơ trực giao, trị riêng ở mức cơ bản, và một chút numpy. Các đoạn code chạy nối tiếp nhau từ trên xuống, và kết quả in bên dưới mỗi đoạn là kết quả chạy thật.

```python
import numpy as np
np.set_printoptions(precision=4, suppress=True)
```

## 1. Dữ liệu nào rồi cũng thành ma trận, và ma trận ấy thường "mỏng" hơn ta tưởng

Trong mảng hệ động lực, người ta hay xếp dữ liệu thành **ma trận snapshot**. Mỗi cột là toàn bộ những gì đo được tại một thời điểm, các cột xếp lần lượt theo thời gian:

$$
X = \begin{bmatrix} | & | & & | \\ x_1 & x_2 & \cdots & x_m \\ | & | & & | \end{bmatrix} \in \mathbb{R}^{n\times m},\qquad x_k = x(k\Delta t).
$$

Với log cảm biến của một con robot, $n$ là số kênh (IMU, encoder, GNSS…) còn $m$ là số mẫu. Với mô phỏng dòng chảy, $n$ là số điểm lưới, dễ lên tới hàng triệu. Với video, mỗi khung hình duỗi thẳng ra thành một cột.

Điều thú vị là dữ liệu từ các hệ vật lý gần như luôn có **hạng thấp (low-rank)**. Nghĩa là dù có hàng nghìn kênh, dữ liệu thực ra chỉ quanh quẩn trong một không gian con vài chiều. Lý do cũng dễ hiểu: các kênh đo không độc lập với nhau. Tám cảm biến gắn trên cùng một chiếc xe thì cùng phản ánh vài kiểu chuyển động chính của xe đó. Một dòng chảy nhìn rất phức tạp, phân tích ra thì phần lớn vẫn là vài cấu trúc xoáy lặp đi lặp lại.

SVD là cách có hệ thống để tìm ra cái không gian con chủ đạo ấy, và cho biết mỗi hướng trong đó quan trọng đến mức nào.

## 2. Định nghĩa

Ma trận nào cũng phân rã được thành:

$$
X = U\Sigma V^*
$$

Không cần điều kiện gì cả. Vuông hay chữ nhật, thực hay phức đều được. Ba thành phần có vai trò như sau:

| Thành phần | Kích thước | Tính chất | Vai trò |
|---|---|---|---|
| $U$ | $n\times n$ | unita: $U^*U=UU^*=I$ | các cột $u_i$ là **véc-tơ kỳ dị trái**, tạo thành hệ trục mới cho không gian **đầu ra** |
| $\Sigma$ | $n\times m$ | chỉ có số trên đường chéo, xếp giảm dần $\sigma_1\ge\sigma_2\ge\dots\ge0$ | các **giá trị kỳ dị**, cho biết mỗi hướng được khuếch đại bao nhiêu |
| $V$ | $m\times m$ | unita | các cột $v_i$ là **véc-tơ kỳ dị phải**, tạo thành hệ trục mới cho không gian **đầu vào** |

Ký hiệu $V^*$ là chuyển vị liên hợp. Với số thực thì nó chính là $V^T$, nên đọc lướt có thể coi mọi dấu $*$ là $T$. Ma trận unita (với số thực gọi là ma trận trực giao) có các cột dài bằng 1 và vuông góc đôi một. Nhân véc-tơ với nó thì độ dài giữ nguyên, nên về mặt hình học nó chỉ là một phép xoay, cùng lắm kèm thêm phép lật gương. Và có một điều nên nhớ ngay từ đầu: **hạng của $X$ đúng bằng số giá trị kỳ dị khác 0.**

Khi $n$ lớn hơn $m$ nhiều, $\Sigma$ có cả một khối hàng toàn số 0 ở dưới. Các cột tương ứng của $U$ bị nhân với 0 nên chẳng đóng góp gì. Bỏ chúng đi, ta có **SVD rút gọn (economy SVD)**:

$$
X = \hat U\hat\Sigma V^*,\qquad \hat U\in\mathbb{C}^{n\times m},\ \hat\Sigma\in\mathbb{R}^{m\times m}.
$$

Nghe như tiểu tiết, nhưng với $n=10^6$ và $m=500$, $U$ đầy đủ chiếm khoảng 8 TB RAM, còn $\hat U$ chỉ khoảng 4 GB.

```python
np.random.seed(0)
X = np.random.randn(5, 3)

U, S, VT = np.linalg.svd(X, full_matrices=True)      # SVD đầy đủ
print(U.shape, S.shape, VT.shape)

Uh, Sh, VTh = np.linalg.svd(X, full_matrices=False)  # SVD rút gọn
print(Uh.shape, Sh.shape, VTh.shape)

print(np.allclose(X, Uh @ np.diag(Sh) @ VTh))                                   # ghép lại có ra đúng X không
print(np.allclose(Uh.T @ Uh, np.eye(3)), np.allclose(VTh @ VTh.T, np.eye(3)))  # các cột có trực chuẩn không
```
```
(5, 5) (3,) (3, 3)
(5, 3) (3,) (3, 3)
True
True True
```

> Một lỗi mình từng mắc: `np.linalg.svd` trả về **`VT`**, tức $V^T$, chứ không phải $V$, và `S` chỉ là véc-tơ 1D. MATLAB thì trả về `V` và cả ma trận `S`. Chuyển code từ MATLAB sang Python mà quên chuyển vị là kết quả sai ngay, lại rất khó phát hiện.

## 3. Hình dung: xoay, kéo giãn, rồi lại xoay

Nếu chỉ nhớ được một điều về SVD, mình sẽ chọn điều này. Nhân $X$ với một véc-tơ $x$ thực chất là ba động tác nối nhau:

$$
Xx = U\,\Sigma\,V^*x:\qquad
\underbrace{V^*}_{\text{xoay}}\ \to\ \underbrace{\Sigma}_{\text{kéo giãn theo trục}}\ \to\ \underbrace{U}_{\text{xoay}}
$$

Đầu tiên $V^*$ xoay hệ trục đầu vào sao cho mấy hướng đặc biệt $v_i$ nằm thẳng theo các trục tọa độ. Tiếp theo $\Sigma$ kéo giãn hoặc bóp lại từng trục, trục thứ $i$ theo hệ số $\sigma_i$. Cuối cùng $U$ xoay kết quả sang không gian đầu ra, đặt trục thứ $i$ trùng với $u_i$.

Vì thế, khi cho cả mặt cầu đơn vị đi qua $X$, ta nhận được một **ellipsoid**. Bán trục thứ $i$ của nó nằm theo hướng $u_i$, dài đúng $\sigma_i$, và điểm trên mặt cầu biến thành đầu mút bán trục đó chính là $v_i$. Tất cả gói gọn trong một đẳng thức:

$$
\boxed{Xv_i=\sigma_iu_i}
$$

Mình thích cách diễn đạt này: $v_i$ là những hướng vuông góc với nhau, và sau khi đi qua $X$ chúng vẫn vuông góc với nhau. Ma trận có méo mó đến đâu cũng luôn có một bộ hướng như vậy.

```python
A = np.array([[2.0, 1.0], [0.5, 1.5]])
U, s, VT = np.linalg.svd(A)
V = VT.T
for i in range(2):
    print(A @ V[:, i], s[i] * U[:, i])        # A v_i và sigma_i u_i phải trùng nhau
```
```
[-2.1763 -1.345 ] [-2.1763 -1.345 ]
[-0.5137  0.8313] [-0.5137  0.8313]
```

Thử kiểm tra một cách "thô": quét hết đường tròn đơn vị rồi xem $Ax$ dài nhất và ngắn nhất là bao nhiêu.

```python
th = np.linspace(0, 2*np.pi, 2000)
circle = np.vstack([np.cos(th), np.sin(th)])
r = np.linalg.norm(A @ circle, axis=0)
print("max |Ax|:", r.max(), " sigma1:", s[0])
print("min |Ax|:", r.min(), " sigma2:", s[1])
```
```
max |Ax|: 2.5583357705987977  sigma1: 2.558336368008464
min |Ax|: 0.977197544062867  sigma2: 0.977197537924274
```

Khớp tới chữ số thứ sáu, thứ bảy. Phần lệch còn lại chỉ vì lưới 2000 điểm chưa rơi trúng hướng $v_i$.

## 4. Ma trận là tổng của những "lớp" đơn giản

Vì $\Sigma$ là ma trận đường chéo, ta có thể viết SVD dưới dạng một tổng:

$$
X=\sum_{i=1}^{r}\sigma_i\,u_iv_i^* = \sigma_1u_1v_1^* + \sigma_2u_2v_2^* + \dots
$$

Mỗi số hạng $u_iv_i^*$ là một ma trận hạng một. Với ma trận snapshot, cách đọc rất trực quan. $u_i$ là một "hình dạng" trong không gian, gọi là mode. $v_i$ cho biết hình dạng ấy mạnh lên, yếu đi thế nào theo thời gian. $\sigma_i$ là độ lớn tổng thể của nó. Dữ liệu ban đầu chính là các lớp này chồng lên nhau, lớp quan trọng nhất nằm trước.

Nếu chỉ giữ $k$ lớp đầu, sai số (theo chuẩn 2) bằng đúng giá trị kỳ dị đầu tiên bị bỏ đi:

```python
np.random.seed(0)
X = np.random.randn(5, 3)
U, s, VT = np.linalg.svd(X, full_matrices=False)
Xr = np.zeros_like(X)
for k in range(3):
    Xr += s[k] * np.outer(U[:, k], VT[k])          # chồng thêm một lớp
    err = np.linalg.norm(X - Xr, 2)
    print(f"k={k+1}: ||X - X_k||_2 = {err:.4f}   sigma_(k+1) = {s[k+1] if k+1 < 3 else 0:.4f}")
```
```
k=1: ||X - X_k||_2 = 2.1490   sigma_(k+1) = 2.1490
k=2: ||X - X_k||_2 = 0.7688   sigma_(k+1) = 0.7688
k=3: ||X - X_k||_2 = 0.0000   sigma_(k+1) = 0.0000
```

Còn một điều mạnh hơn nữa: trong tất cả các ma trận hạng $k$, không có ma trận nào xấp xỉ $X$ tốt hơn tổng $k$ lớp đầu này. Đó là định lý Eckart–Young, nền móng của nén dữ liệu, PCA và giảm bậc mô hình. Mình sẽ viết riêng một note cho nó.

## 5. Chuẩn, số điều kiện, và vì sao nghiệm có lúc "nhảy múa"

Từ hình ảnh ellipsoid, mấy đại lượng quen thuộc hiện ra rất tự nhiên:

$$
\|X\|_2=\sigma_1=\max_{\|v\|=1}\|Xv\|,\qquad \|X\|_F=\sqrt{\textstyle\sum_{i,j}|X_{ij}|^2}=\sqrt{\textstyle\sum_i\sigma_i^2},\qquad \kappa_2(X)=\frac{\sigma_1}{\sigma_{\min}} .
$$

$\sigma_1$ là bán trục dài nhất, tức mức khuếch đại lớn nhất mà ma trận làm được. $\sigma_{\min}$ là bán trục ngắn nhất. Nó cho biết ma trận đang đứng cách việc suy biến bao xa: $\sigma_{\min}$ đúng bằng khoảng cách (chuẩn 2) từ $X$ tới ma trận suy giảm hạng gần nhất. Tỉ số giữa hai bán trục là **số điều kiện (condition number)** $\kappa$, đo xem ellipsoid dẹt tới mức nào. Ai thích toán hơn thì có thể tổng quát lên với đặc trưng Courant–Fischer: $\sigma_k=\max_{\dim S=k}\min_{v\in S,\|v\|=1}\|Xv\|$.

```python
X = np.random.randn(6, 4)
s = np.linalg.svd(X, compute_uv=False)
print(np.linalg.norm(X, 2), s[0])                     # ||X||_2 = sigma_1
print(np.linalg.norm(X, 'fro')**2, np.sum(s**2))      # ||X||_F^2 = tổng sigma^2
print(np.linalg.cond(X), s[0]/s[-1])                  # kappa
print(np.linalg.cond(X.T @ X), (s[0]/s[-1])**2)       # kappa(X^T X) = kappa^2
```
```
4.326467710469283 4.326467710469283
31.402325476107798 31.40232547610779
7.042862438185382 7.042862438185382
49.60191132320251 49.601911323202536
```

Số điều kiện không chỉ là con số trên giấy. Khi giải $Ax=b$ mà $b$ có lẫn sai số đo (gần như luôn luôn), sai số tương đối của nghiệm có thể lớn gấp tới $\kappa$ lần sai số của $b$. Tệ nhất là khi nhiễu rơi đúng vào hướng $u_{\min}$. Thử xem:

```python
np.random.seed(5)
def make(kappa):                                       # tạo ma trận 3x3 có số điều kiện cho trước
    Q1, _ = np.linalg.qr(np.random.randn(3, 3)); Q2, _ = np.linalg.qr(np.random.randn(3, 3))
    return Q1 @ np.diag([1.0, 0.5, 1.0/kappa]) @ Q2.T

for kappa in [10, 1e6]:
    A = make(kappa)
    x = np.ones(3); b = A @ x
    U, s, VT = np.linalg.svd(A)
    db = 1e-6 * U[:, -1]                               # một chút nhiễu theo hướng u_min
    x2 = np.linalg.solve(A, b + db)
    rel_in  = np.linalg.norm(db) / np.linalg.norm(b)
    rel_out = np.linalg.norm(x2 - x) / np.linalg.norm(x)
    print(f"kappa={np.linalg.cond(A):.1e}: sai số vào {rel_in:.1e} -> sai số ra {rel_out:.1e}  (khuếch đại {rel_out/rel_in:.1e})")
```
```
kappa=1.0e+01: sai số vào 6.1e-07 -> sai số ra 5.8e-06  (khuếch đại 9.5e+00)
kappa=1.0e+06: sai số vào 1.1e-06 -> sai số ra 5.8e-01  (khuếch đại 5.2e+05)
```

Với $\kappa=10^6$, nhiễu chỉ cỡ một phần triệu mà nghiệm đã lệch gần 60%. Từ đó mình tập thói quen: làm ước lượng trạng thái, nhận dạng hệ hay hiệu chuẩn cảm biến, việc đầu tiên là xem $\kappa$ trước khi tin vào kết quả.

## 6. Vì sao ma trận nào cũng có SVD

Phần chứng minh khá ngắn. Mình nghĩ đáng đọc, vì đọc xong sẽ thấy SVD không phải từ trên trời rơi xuống.

Bắt đầu với $X^*X$. Ma trận này đối xứng (Hermitian nếu là số phức) và không bao giờ cho giá trị âm, vì $v^*X^*Xv=\|Xv\|^2\ge0$ với mọi $v$. Định lý phổ (spectral theorem) nói rằng ma trận như vậy luôn có một bộ véc-tơ riêng trực chuẩn: $X^*X=V\Lambda V^*$, với các $\lambda_i\ge0$. Ta lấy $\sigma_i=\sqrt{\lambda_i}$.

Bây giờ, với mỗi $\sigma_i>0$, đặt $u_i=Xv_i/\sigma_i$. Kiểm tra thì thấy các $u_i$ cũng trực chuẩn:

$$
u_i^*u_j=\frac{v_i^*X^*Xv_j}{\sigma_i\sigma_j}=\frac{\sigma_j^2\,v_i^*v_j}{\sigma_i\sigma_j}=\delta_{ij}.
$$

Những $v_i$ ứng với $\lambda_i=0$ thì cho $\|Xv_i\|^2=0$, tức $X$ triệt tiêu chúng. Phần $u$ còn thiếu cứ dùng Gram–Schmidt bổ sung cho đủ một cơ sở. Theo đúng cách dựng, $XV=U\Sigma$. Nhân phải hai vế với $V^*$ là ra $X=U\Sigma V^*$. ∎

Từ đây có một hệ quả rất hữu dụng:

$$
X^*X=V(\Sigma^T\Sigma)V^*,\qquad XX^*=U(\Sigma\Sigma^T)U^*.
$$

Tức là $V$ chính là véc-tơ riêng của $X^*X$, $U$ là véc-tơ riêng của $XX^*$, và bình phương giá trị kỳ dị là trị riêng chung của cả hai. Mẹo này cực kỳ có ích khi $n$ khổng lồ còn $m$ nhỏ. Thay vì đụng tới ma trận $n\times n$, ta giải bài toán trị riêng $m\times m$ của $X^*X$, rồi suy ra $u_i=Xv_i/\sigma_i$. Dân mô phỏng gọi đó là "method of snapshots".

```python
U, s, VT = np.linalg.svd(X, full_matrices=False)
lam, W = np.linalg.eigh(X.T @ X)
print(np.sqrt(lam[::-1]), s)                  # căn của trị riêng X^T X đúng bằng sigma
```
```
[4.3265 3.1976 1.4428 0.6143] [4.3265 3.1976 1.4428 0.6143]
```

Thêm một món quà nữa: chỉ với một lần tính SVD, ta có luôn cơ sở trực chuẩn cho cả bốn không gian con cơ bản của $X$ (với $r$ là hạng):

| Không gian | Cơ sở | Hiểu nôm na |
|---|---|---|
| $\mathrm{range}(X)$ | $u_1..u_r$ | những đầu ra mà $X$ có thể tạo ra |
| $\mathrm{null}(X^*)$ | $u_{r+1}..u_n$ | những đầu ra $X$ không bao giờ với tới. Phần nào của $b$ rơi vào đây chính là phần dư của bình phương tối thiểu |
| $\mathrm{range}(X^*)$ | $v_1..v_r$ | những tổ hợp đầu vào thực sự có tác dụng |
| $\mathrm{null}(X)$ | $v_{r+1}..v_m$ | những tổ hợp đầu vào mà $X$ "không nhìn thấy". Nếu $X$ là ma trận đo $H$, đây là các hướng trạng thái mà cảm biến bó tay |

## 7. SVD khác phân tích trị riêng ở đâu

Lúc mới học mình hay lẫn hai cái này, vì với ma trận đối xứng xác định dương chúng trùng nhau. Nhưng trong trường hợp tổng quát thì chúng khác nhau khá xa:

| | Phân tích trị riêng $A=T\Lambda T^{-1}$ | SVD $X=U\Sigma V^*$ |
|---|---|---|
| Số hệ trục | một, dùng chung cho vào và ra | hai, vào và ra riêng |
| Hệ trục có vuông góc không | chưa chắc | luôn trực chuẩn |
| Lúc nào cũng có? | không | luôn có |
| Dùng cho | chỉ ma trận vuông | mọi kích thước |
| Tính được $A^k$? | có, $A^k=T\Lambda^kT^{-1}$ | không |
| Trả lời câu hỏi | lặp đi lặp lại thì hệ đi về đâu | ánh xạ này khuếch đại hướng nào mạnh nhất |

Ví dụ quen thuộc là khối Jordan $J=\begin{bmatrix}0&1\\0&0\end{bmatrix}$. Nó chỉ có một véc-tơ riêng nên không chéo hóa được. Vậy mà SVD của nó lại rất gọn: $J$ chuyển $e_2$ thành $e_1$, giữ nguyên độ dài, và triệt tiêu hoàn toàn $e_1$.

```python
J = np.array([[0., 1.], [0., 0.]])
U, s, VT = np.linalg.svd(J)
print(U, s, VT, sep="\n")
```
```
[[1. 0.]
 [0. 1.]]
[1. 0.]
[[ 0.  1.]
 [-1.  0.]]
```

Làm điều khiển thì cần cả hai. Trị riêng của $A$ cho biết hệ có ổn định không, tức về lâu dài có tắt dần không. Giá trị kỳ dị cho biết hệ có thể khuếch đại tín hiệu mạnh đến đâu trong ngắn hạn, và độ bền vững ra sao. Có những hệ mà trị riêng đều ổn định cả, nhưng vẫn khuếch đại nhiễu lên rất lớn trong giai đoạn quá độ (transient growth). Hiện tượng này xảy ra khi ma trận "không chuẩn tắc" (non-normal). Nhìn trị riêng thì không thấy, phải nhìn giá trị kỳ dị mới phát hiện ra.

## 8. Bẫy tính toán: đừng tính SVD qua $X^TX$

Đọc chứng minh ở trên, chắc nhiều người sẽ nghĩ: vậy cứ `eig(X.T @ X)` rồi lấy căn là xong. Về toán thì không sai. Về tính toán thì đó là một cái bẫy, vì

$$
\kappa(X^TX)=\kappa(X)^2 .
$$

Số thực double giữ được khoảng 16 chữ số có nghĩa. Bình phương số điều kiện lên đồng nghĩa với việc mọi giá trị kỳ dị nhỏ hơn khoảng $10^{-8}\sigma_1$ sẽ bị xóa sạch. Ví dụ kinh điển là ma trận Läuchli:

```python
eps = 1e-9
L = np.array([[1, 1], [eps, 0], [0, eps]])        # sigma đúng: [sqrt(2), 1e-9]
with np.printoptions(suppress=False, precision=8):
    lam = np.linalg.eigvalsh(L.T @ L)[::-1]
    print(np.sqrt(np.clip(lam, 0, None)))          # đi đường vòng qua L^T L
    print(np.linalg.svd(L, compute_uv=False))      # tính SVD trực tiếp
```
```
[1.41421356 0.        ]               <- sigma_2 biến mất
[1.41421356e+00 1.00000000e-09]
```

Chuyện là thế này: trong $L^TL$ có phần tử $1+10^{-18}$, và máy làm tròn nó thành 1. Thông tin về $\sigma_2$ mất luôn từ lúc đó. Giả sử $L$ là ma trận quan sát của một bộ lọc, ta sẽ kết luận sai rằng có một trạng thái không quan sát được, trong khi thực tế không phải vậy.

Còn thư viện làm thế nào? numpy, MATLAB, Eigen đều gọi xuống LAPACK (`gesvd`/`gesdd`), và LAPACK dùng thuật toán Golub–Kahan. Đầu tiên nó dùng các phép phản xạ Householder đưa $X$ về dạng hai đường chéo (bidiagonal); với ma trận cao và hẹp thì làm QR trước cho nhanh. Sau đó nó lặp QR trên ma trận hai đường chéo cho tới khi hội tụ. Độ phức tạp cỡ $\mathcal{O}(nm^2)$, và quan trọng là không lúc nào phải tạo ra $X^TX$. Nếu muốn tự cài đặt cho hiểu mà vẫn chính xác, có thể thử one-sided Jacobi: xoay Givens từng cặp cột cho đến khi mọi cột vuông góc với nhau, lúc đó độ dài mỗi cột chính là $\sigma_i$.

## 9. SVD có "duy nhất" không?

Nhiều tài liệu viết SVD là phân rã duy nhất. Câu đó đúng một nửa.

Các giá trị kỳ dị thì đúng là duy nhất. Còn các véc-tơ kỳ dị thì không hẳn. Nếu $\sigma_i$ không trùng với giá trị nào khác, cặp $(u_i,v_i)$ có thể cùng đổi dấu thành $(-u_i,-v_i)$ mà kết quả vẫn đúng (với số phức thì nhân cùng một thừa số pha $e^{j\theta}$). Nếu có vài $\sigma$ bằng nhau, chuyện còn "thoáng" hơn: bên trong không gian con ứng với chúng, ta có thể xoay các véc-tơ tùy thích, $U_k\to U_kQ$ và $V_k\to V_kQ$ với bất kỳ $Q$ unita nào. Khi đó chỉ có không gian con là cố định, còn từng véc-tơ thì không.

```python
X = np.random.randn(5, 3)
U, s, VT = np.linalg.svd(X, full_matrices=False)
U2, VT2 = U.copy(), VT.copy()
U2[:, 0] *= -1; VT2[0, :] *= -1                          # lật dấu cả u_1 lẫn v_1
print(np.allclose(X, U2 @ np.diag(s) @ VT2))

I3 = np.eye(3)                                          # ba sigma bằng nhau
U, s, VT = np.linalg.svd(I3)
c, sn = np.cos(0.7), np.sin(0.7)
Q = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
print(np.allclose(I3, (U @ Q) @ np.diag(s) @ (VT.T @ Q).T))  # xoay tùy ý vẫn đúng
```
```
True
True
```

Nghe hơi hàn lâm, nhưng nó gây rắc rối thật. Khi so mode PCA hay POD giữa hai bộ dữ liệu, hoặc theo dõi chúng qua các cửa sổ thời gian trượt, bạn sẽ thấy mode tự dưng lật dấu dù dữ liệu gần như không đổi. Cách xử lý đơn giản là quy ước dấu trước khi so, chẳng hạn ép phần tử lớn nhất của mỗi $u_i$ luôn dương. Khó chịu hơn là khi hai giá trị kỳ dị sát nhau: hai mode có thể xoay lẫn vào nhau giữa các lần tính. Lúc đó đừng cố theo dõi từng véc-tơ nữa, hãy so cả không gian con, ví dụ bằng góc giữa hai không gian con (`scipy.linalg.subspace_angles`).

## 10. Dữ liệu có nhiễu thì hạng "thật" là bao nhiêu?

Trên giấy, hạng là số giá trị kỳ dị khác 0. Ngoài đời, chỉ cần một chút nhiễu là mọi $\sigma_i$ đều khác 0, nên hạng toán học luôn đầy đủ và chẳng nói lên điều gì. Cái mình thực sự cần là **hạng hiệu dụng**: có bao nhiêu thành phần thật sự nổi lên khỏi nền nhiễu.

```python
np.random.seed(1)
n, m, r = 100, 50, 3
X0 = np.random.randn(n, r) @ np.random.randn(r, m)       # đúng hạng 3
with np.printoptions(suppress=False, precision=8):
    print(np.linalg.svd(X0, compute_uv=False)[:6])
print("matrix_rank:", np.linalg.matrix_rank(X0))

Xn = X0 + 0.01*np.random.randn(n, m)                     # thêm chút nhiễu
print(np.linalg.svd(Xn, compute_uv=False)[:6])
print("matrix_rank khi có nhiễu:", np.linalg.matrix_rank(Xn))
```
```
[8.54028848e+01 6.83461443e+01 6.07120238e+01 1.28202526e-14
 8.26762982e-15 6.96608595e-15]
matrix_rank: 3
[85.411  68.3633 60.7067  0.1653  0.1549  0.151 ]
matrix_rank khi có nhiễu: 50
```

Khi chưa có nhiễu, ba giá trị đầu lớn, phần còn lại chỉ ở mức sai số máy ($10^{-14}$), và `matrix_rank` trả lời đúng là 3. Thêm nhiễu vào thì nhìn phổ vẫn thấy rõ một cái hố giữa $\sigma_3\approx60$ và $\sigma_4\approx0.17$, vậy mà `matrix_rank` lại báo 50. Lý do là ngưỡng mặc định của nó (`max(n,m)·eps·σ₁`) chỉ để phân biệt với sai số làm tròn, chứ không phải với nhiễu đo.

Vậy chọn hạng thế nào? Cách đơn giản nhất là vẽ $\log\sigma_i$ ra rồi nhìn xem cái hố nằm ở đâu. Nhiều người dùng ngưỡng năng lượng: giữ đủ $k$ thành phần để $\sum_{i\le k}\sigma_i^2/\sum\sigma_i^2$ đạt 99%. Cách này tiện nhưng con số 99% hơi tùy hứng. Có cơ sở hơn là ngưỡng cứng tối ưu Gavish–Donoho cho trường hợp nhiễu trắng. Với ma trận vuông và mức nhiễu $\gamma$ đã biết, ngưỡng là $\tau=\tfrac{4}{\sqrt3}\sqrt{n}\,\gamma$. Mình sẽ quay lại chuyện này kỹ hơn ở một note sau.

## 11. SVD "nhạy cảm" với đơn vị đo

Đây là cái bẫy ít người để ý, mà làm hợp nhất nhiều cảm biến thì rất dễ dính. SVD đánh giá "độ quan trọng" bằng độ dài Euclid. Đổi đơn vị một kênh là phương sai của kênh đó thay đổi, và cả kết quả SVD thay đổi theo.

Thử với hai kênh: vị trí (mét) và góc hướng (radian).

```python
np.random.seed(2)
t = np.linspace(0, 10, 500)
pos  = 5*np.sin(0.3*t) + 0.1*np.random.randn(500)          # mét
head = 0.2*np.sin(0.3*t + 1) + 0.01*np.random.randn(500)   # radian
Xs = np.vstack([pos, head]); Xs -= Xs.mean(1, keepdims=True)

for name, D in [("rad", np.diag([1, 1])), ("độ ", np.diag([1, 180/np.pi]))]:
    U, s, VT = np.linalg.svd(D @ Xs, full_matrices=False)
    print(name, "sigma:", s, " u1:", U[:, 0])

Z = Xs / Xs.std(1, keepdims=True)                          # chuẩn hóa từng kênh
U, s, VT = np.linalg.svd(Z, full_matrices=False)
print("đã chuẩn hóa sigma:", s, " u1:", U[:, 0])
```
```
rad sigma: [32.58    2.5693]  u1: [-0.9999 -0.0106]
độ  sigma: [148.5805  32.2793]  u1: [0.0304 0.9995]
đã chuẩn hóa sigma: [23.7898 20.8337]  u1: [-0.7071 -0.7071]
```

Để góc theo radian thì thành phần chính gần như chỉ có vị trí. Đổi sang độ thì thành phần chính lại gần như chỉ có góc hướng. Cùng một bộ dữ liệu, chỉ đổi đơn vị mà kết luận ngược hẳn nhau.

Vì vậy, trước khi gán ý nghĩa vật lý cho các véc-tơ kỳ dị, nhớ đưa các kênh về cùng một thang đo. Cách đơn giản là chia mỗi kênh cho độ lệch chuẩn của nó. Trong bài toán ước lượng trạng thái, cách hợp lý hơn là làm trắng (whitening) theo hiệp phương sai nhiễu: $\tilde x=R^{-1/2}x$. Khi đó mỗi hướng được đo bằng đơn vị "bao nhiêu lần độ lệch chuẩn của nhiễu", nghe có nghĩa hơn hẳn.

## 12. SVD trong điều khiển, định vị và robot

### 12.1 Hệ nhiều đầu vào nhiều đầu ra: hướng nào "dễ đẩy", hướng nào "trơ"

Với hệ một vào một ra, độ khuếch đại chỉ là một con số. Với hệ MIMO thì khác: độ khuếch đại phụ thuộc vào việc bạn phối hợp các đầu vào theo hướng nào. SVD chỉ ra đúng điều đó.

Ví dụ kinh điển trong giáo trình điều khiển bền vững là ma trận khuếch đại tĩnh của một cột chưng cất. Hai đầu vào là lưu lượng hồi lưu và lưu lượng hơi đun sôi, hai đầu ra là nồng độ sản phẩm ở đỉnh và ở đáy:

```python
G = np.array([[87.8, -86.4], [108.2, -109.6]])
U, s, VT = np.linalg.svd(G)
print("sigma:", s, " kappa:", s[0]/s[1])
print("v1:", VT[0], " u1:", U[:, 0])
print("v2:", VT[1], " u2:", U[:, 1])
for name, u in [("u=[1,0]", np.array([1., 0.])), ("u=v1", VT[0]), ("u=v2", VT[1])]:
    print(name, "-> |Gu| =", np.linalg.norm(G @ u))
```
```
sigma: [197.2087   1.3914]  kappa: 141.73201148629985
v1: [-0.7066  0.7077]  u1: [-0.6246 -0.7809]
v2: [-0.7077 -0.7066]  u2: [-0.7809  0.6246]
u=[1,0] -> |Gu| = 139.3415946514177
u=v1 -> |Gu| = 197.20868122838905
u=v2 -> |Gu| = 1.391419476519966
```

$v_1$ có hai thành phần ngược dấu: tăng một đầu vào, giảm đầu vào kia. Theo hướng này hệ phản ứng rất mạnh, khuếch đại gần 200 lần, và cả hai nồng độ cùng dịch về một phía. $v_2$ thì ngược lại: hai đầu vào tăng cùng nhau. Tác động của chúng gần như triệt tiêu nhau, nên đầu ra chỉ nhúc nhích với hệ số 1.4.

Số điều kiện khoảng 142 nghĩa là nếu muốn đẩy đầu ra theo hướng $u_2$ (kéo hai nồng độ ra xa nhau), bạn phải dùng tín hiệu điều khiển lớn gấp hơn trăm lần so với hướng kia. Bộ điều khiển kiểu nghịch đảo mô hình ($K\approx G^{-1}$) gặp hệ như vậy thì chỉ cần actuator lệch vài phần trăm là hỏng.

Đưa sang miền tần số, $\sigma_1\big(G(j\omega)\big)$ là mức khuếch đại lớn nhất tại tần số $\omega$, và

$$
\|G\|_{\mathcal{H}_\infty}=\sup_\omega\sigma_1\big(G(j\omega)\big)
$$

là đại lượng trung tâm của điều khiển bền vững. Vẽ các $\sigma_i(G(j\omega))$ theo $\omega$ ta được singular value plot, có thể coi là "biểu đồ Bode biên độ" cho hệ nhiều kênh.

### 12.2 Quan sát được, nhưng quan sát "tốt" tới đâu?

Sách lý thuyết hệ thống dạy kiểm tra tính quan sát được bằng hạng của ma trận quan sát $\mathcal{O}=[H;\,HF;\,HF^2;\dots]$, và câu trả lời chỉ là có hoặc không. Làm thực tế mới thấy câu hỏi đáng quan tâm hơn là: quan sát được thì quan sát tốt tới đâu? SVD trả lời câu này. Nếu $\sigma_{\min}(\mathcal{O})$ nhỏ, có một tổ hợp trạng thái gần như vô hình với cảm biến. Tổ hợp đó chính là $v_{\min}$, và sai số ước lượng theo hướng ấy bị phóng đại cỡ $1/\sigma_{\min}$.

Lấy ví dụ một vật chuyển động thẳng, trạng thái gồm vị trí và vận tốc, nhưng ta chỉ đo được vị trí. Thử thay đổi chu kỳ lấy mẫu $\Delta t$ và số bước quan sát $N$:

```python
for dt in [0.1, 0.01]:
    F = np.array([[1, dt], [0, 1]]); H = np.array([[1.0, 0.0]])
    for N in [2, 5, 20]:
        O = np.vstack([H @ np.linalg.matrix_power(F, k) for k in range(N)])   # [H; HF; HF^2; ...]
        U, s, VT = np.linalg.svd(O)
        print(f"dt={dt}, N={N:2d}: rank={np.linalg.matrix_rank(O)}, sigma={s}, v_min={VT[-1]}")
```
```
dt=0.1, N= 2: rank=2, sigma=[1.416  0.0706], v_min=[-0.0501  0.9987]
dt=0.1, N= 5: rank=2, sigma=[2.2812 0.31  ], v_min=[-0.1998  0.9798]
dt=0.1, N=20: rank=2, sigma=[6.4416 1.7903], v_min=[-0.7492  0.6623]
dt=0.01, N= 2: rank=2, sigma=[1.4142 0.0071], v_min=[-0.005  1.   ]
dt=0.01, N= 5: rank=2, sigma=[2.2365 0.0316], v_min=[-0.02    0.9998]
dt=0.01, N=20: rank=2, sigma=[4.4923 0.2567], v_min=[-0.0949  0.9955]
```

Hạng lúc nào cũng bằng 2, nên theo sách thì hệ luôn quan sát được. Nhưng nhìn $v_{\min}$ sẽ thấy nó gần như chỉ hướng vào vận tốc. Điều này hợp lý, vì vận tốc chỉ suy ra được từ chênh lệch giữa các lần đo vị trí. Khi $\Delta t=0.01$ và chỉ có 2 bước, $\sigma_{\min}$ chỉ còn 0.007, nghĩa là nhiễu đo vị trí bị phóng đại khoảng 140 lần khi suy ra vận tốc. Gọi là quan sát được thì đúng, nhưng dùng được thì không. Quan sát lâu hơn (tăng $N\Delta t$) thì $\sigma_{\min}$ tăng nhanh. Nói cách khác, quan sát tốt hay không còn phụ thuộc vào cửa sổ thời gian và quỹ đạo chuyển động, chứ không chỉ phụ thuộc vào cấu trúc của hệ.

Với robot di động, hiện tượng này gặp suốt. Xe chỉ có GNSS đo vị trí thì góc hướng chỉ ước lượng được khi xe đang chạy. Lúc xe đứng yên, $\sigma_{\min}$ theo hướng heading tụt về 0. Với VIO (visual-inertial odometry) có bốn hướng không bao giờ quan sát được: ba chiều vị trí tuyệt đối và góc yaw. SVD của ma trận quan sát tuyến tính hóa cho thấy rõ bốn hướng này. Từ đây cũng có một hướng nghiên cứu khá hay: lập quỹ đạo sao cho tối đa hóa $\sigma_{\min}$ của Gramian quan sát thực nghiệm (empirical observability Gramian), tức là chủ động chạy sao cho bộ lọc "nhìn" rõ nhất.

### 12.3 Lấy căn bậc hai ma trận hiệp phương sai cho UKF

Bộ lọc Kalman không mùi (Unscented Kalman Filter, UKF) tạo các sigma point theo công thức $\hat x\pm\sqrt{(n+\lambda)P}$, nên cần một ma trận $S$ sao cho $SS^T=P$. Thường người ta dùng phân tích Cholesky. Vấn đề là chạy lâu, sai số làm tròn tích lũy có thể khiến $P$ có trị riêng hơi âm. Khi đó Cholesky báo lỗi, và cả bộ lọc dừng giữa chừng.

Cách chắc chắn hơn là đối xứng hóa $P$, tính SVD (với ma trận đối xứng nửa xác định dương, SVD cũng chính là phân tích trị riêng), kẹp mấy giá trị âm về 0, rồi lấy $S=U\Sigma^{1/2}$:

```python
P = np.array([[4.0, 2.0, 0.0], [2.0, 1.0, 0.0], [0.0, 0.0, 1e-3]])
P[1, 1] -= 1e-12                                   # giả lập sai số làm tròn
try:
    np.linalg.cholesky(P); print("cholesky ok")
except np.linalg.LinAlgError as e:
    print("cholesky lỗi:", e)

U, s, _ = np.linalg.svd((P + P.T)/2)               # đối xứng hóa rồi SVD
Ssq = U @ np.diag(np.sqrt(np.clip(s, 0, None)))    # căn bậc hai: U Sigma^{1/2}
print("trị riêng P:", np.linalg.eigvalsh(P))
print("||Ssq Ssq^T - P||:", np.linalg.norm(Ssq @ Ssq.T - P))
```
```
cholesky lỗi: Matrix is not positive definite
trị riêng P: [-0.     0.001  5.   ]
||Ssq Ssq^T - P||: 1.5998818462240495e-12
```

Ở đây hai trạng thái đầu tương quan hoàn toàn, nên $P$ có sẵn một trị riêng bằng 0. Chỉ cần lệch $10^{-12}$ là Cholesky đã không chịu chạy. Cách dùng SVD vẫn cho căn bậc hai đúng tới $10^{-12}$. Trong bộ lọc thật, mình hay để cách này làm đường lui khi Cholesky thất bại. Một lựa chọn khác là chuyển hẳn sang square-root UKF, lan truyền trực tiếp $S$ bằng phân tích QR.

### 12.4 Thuật toán Kabsch: khớp hai đám điểm

Bài toán: có hai tập điểm tương ứng $\{p_i\}$ và $\{q_i\}$, tìm phép xoay $R$ và tịnh tiến $t$ sao cho

$$
\sum_i\|q_i-(Rp_i+t)\|^2
$$

nhỏ nhất. Bài toán này có mặt ở khắp nơi trong robot: bước lõi của ICP khi khớp các scan LiDAR, hiệu chuẩn vị trí tương đối giữa hai cảm biến (extrinsic calibration), hay căn đội hình của một nhóm robot theo hình dạng mong muốn.

Lời giải bằng SVD rất gọn. Trước hết trừ trọng tâm của mỗi tập, được $\tilde p_i$ và $\tilde q_i$. Khi đã có $R$ thì $t=\bar q-R\bar p$, nên chỉ còn phải tìm $R$. Khai triển hàm mục tiêu, các số hạng $\|\tilde q_i\|^2$ và $\|R\tilde p_i\|^2=\|\tilde p_i\|^2$ không phụ thuộc $R$, nên bài toán quy về **cực đại** $\mathrm{tr}(RH)$ với $H=\sum_i\tilde p_i\tilde q_i^T$.

Lấy SVD $H=U\Sigma V^T$. Khi đó $\mathrm{tr}(RU\Sigma V^T)=\mathrm{tr}(M\Sigma)$, với $M=V^TRU$ cũng là một ma trận trực giao. Phần tử đường chéo của ma trận trực giao không bao giờ vượt quá 1 về trị tuyệt đối, nên $\mathrm{tr}(M\Sigma)=\sum_i M_{ii}\sigma_i\le\sum_i\sigma_i$. Dấu bằng xảy ra khi $M=I$, tức $R=VU^T$.

Còn một chi tiết hay bị quên. Nếu $\det(VU^T)=-1$ thì $R$ tìm được là một phép lật gương chứ không phải phép xoay. Sửa bằng cách đổi dấu thành phần ứng với giá trị kỳ dị nhỏ nhất:

$$
R^\star=V\,\mathrm{diag}(1,1,\det(VU^T))\,U^T.
$$

```python
np.random.seed(3)
Pts = np.random.randn(3, 20)
a = 0.6
R_true = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
t_true = np.array([[1.0], [-2.0], [0.5]])
Qp = R_true @ Pts + t_true + 0.01*np.random.randn(3, 20)   # đám điểm đích có nhiễu 1 cm

def kabsch(P, Q):
    pc, qc = P.mean(1, keepdims=True), Q.mean(1, keepdims=True)
    H = (P - pc) @ (Q - qc).T                      # ma trận hiệp phương sai chéo 3x3
    U, s, VT = np.linalg.svd(H)
    V = VT.T
    d = np.sign(np.linalg.det(V @ U.T))            # chặn trường hợp ra phép lật gương
    R = V @ np.diag([1, 1, d]) @ U.T
    return R, qc - R @ pc

R, tt = kabsch(Pts, Qp)
print("sai số R:", np.linalg.norm(R - R_true), " sai số t:", np.linalg.norm(tt - t_true))
print("det R:", np.linalg.det(R))
```
```
sai số R: 0.003354851165403223  sai số t: 0.004552616113734781
det R: 1.0000000000000004
```

Nhiễu 1 cm trên 20 điểm mà sai số chỉ còn vài milimét. Trong ICP, bước này được lặp lại nhiều lần: ghép mỗi điểm với điểm gần nhất bên kia, giải Kabsch, dịch đám điểm theo kết quả, rồi làm lại cho tới khi hội tụ.

### 12.5 Phát hiện cảm biến "có vấn đề"

Ý tưởng khá đơn giản. Khi mọi thứ bình thường, dữ liệu từ nhiều cảm biến nằm gần một không gian con hạng thấp, vì chúng cùng bị chi phối bởi vài nguyên nhân chung. Khi một cảm biến bị lệch, bị kẹt hay bị giả mạo tín hiệu, phép đo sẽ "trồi" ra khỏi không gian con đó. Ta chỉ cần học không gian con $\hat U_r$ từ dữ liệu lúc bình thường. Sau đó, với mỗi mẫu mới, tính phần nằm ngoài không gian con:

$$
e_k=(I-\hat U_r\hat U_r^T)(x_k-\mu).
$$

Phần dư này vượt ngưỡng là có chuyện. Thành phần nào của $e_k$ lớn nhất thì cảm biến tương ứng là nghi phạm số một.

Thử mô phỏng 8 cảm biến cùng đo 3 nguồn tín hiệu chung. Từ mẫu thứ 1500, cảm biến số 5 bị lệch thêm 0.3:

```python
np.random.seed(4)
T = 2000; t = np.arange(T) * 0.01
latent = np.vstack([np.sin(0.5*t), np.cos(0.5*t), 0.3*np.sin(2*t)])   # 3 nguồn chung
M = np.random.randn(8, 3)                                             # mỗi cảm biến trộn 3 nguồn theo một kiểu
Xall = M @ latent + 0.02*np.random.randn(8, T)

Xtr = Xall[:, :1000]                                  # đoạn dữ liệu lúc bình thường để học
mu = Xtr.mean(1, keepdims=True)
U, s, VT = np.linalg.svd(Xtr - mu, full_matrices=False)
print("sigma:", s)                                    # có hố sau sigma_3 nên chọn r = 3
r = 3; Ur = U[:, :r]

Xte = Xall[:, 1000:].copy()
Xte[5, 500:] += 0.3                                   # cảm biến 5 bị lệch từ mẫu 1500
E = (Xte - mu) - Ur @ (Ur.T @ (Xte - mu))             # phần nằm ngoài không gian con
res = np.linalg.norm(E, axis=0)
print(f"phần dư trước lỗi: tb={res[:500].mean():.3f}, max={res[:500].max():.3f}")
print(f"phần dư sau lỗi  : tb={res[500:].mean():.3f}, min={res[500:].min():.3f}")
print("cảm biến đóng góp phần dư nhiều nhất:", np.argmax(np.abs(E[:, 500:]).mean(1)))
```
```
sigma: [39.5779 24.8622 10.8044  0.6697  0.6512  0.6291  0.6104  0.6006]
phần dư trước lỗi: tb=0.043, max=0.095
phần dư sau lỗi  : tb=0.233, min=0.179
cảm biến đóng góp phần dư nhiều nhất: 5
```

Phổ có một cái hố rõ ràng sau $\sigma_3$, đúng với 3 nguồn chung đã tạo. Trước khi có lỗi, phần dư chưa bao giờ vượt 0.095. Sau khi có lỗi, nó chưa bao giờ xuống dưới 0.179. Hai vùng tách hẳn nhau, nên đặt ngưỡng quanh 0.13 là bắt được lỗi ngay từ mẫu đầu tiên. Phần dư cũng chỉ đúng thủ phạm là cảm biến số 5.

Cách này rẻ, dễ giải thích, và không cần mô hình vật lý nào. Mình thấy nó hợp để giám sát sức khỏe cảm biến trên robot, hoặc phát hiện GNSS bị giả mạo bằng cách đối chiếu chéo với IMU và odometry. Bên công nghiệp quá trình, đây chính là giám sát bằng PCA. Người ta còn có các thống kê $Q$ (SPE) và $T^2$ để đặt ngưỡng cho bài bản thay vì nhìn bằng mắt.

### 12.6 Effective rank: "khám sức khỏe" cho mạng nơ-ron trong học tăng cường

Ai làm học tăng cường sâu chắc từng gặp chuyện mạng tự nhiên học chậm dần rồi đứng hẳn. Một nguyên nhân hay được nhắc tới là **sụp đổ biểu diễn (representation collapse)**: các đặc trưng ẩn co cụm lại trên vài chiều, và mạng mất khả năng phân biệt các trạng thái. Một cách theo dõi hiện tượng này là dùng **effective rank**. Chuẩn hóa phổ thành $p_i=\sigma_i/\sum_j\sigma_j$, rồi tính

$$
\mathrm{erank}=\exp\Big(-\sum_i p_i\log p_i\Big).
$$

Con số này nằm giữa 1 và hạng đầy đủ, cho biết dữ liệu thực sự trải ra trên khoảng bao nhiêu chiều:

```python
def eff_rank(Z):
    s = np.linalg.svd(Z, compute_uv=False); p = s / s.sum()
    return np.exp(-(p * np.log(p + 1e-12)).sum())

np.random.seed(6)
healthy   = np.random.randn(256, 64)                                          # đặc trưng đa dạng
collapsed = np.random.randn(256, 4) @ np.random.randn(4, 64) + 0.01*np.random.randn(256, 64)  # chỉ còn ~4 chiều
print(f"effective rank khỏe mạnh : {eff_rank(healthy):.1f} / 64")
print(f"effective rank bị sụp đổ: {eff_rank(collapsed):.1f} / 64")
```
```
effective rank khỏe mạnh : 61.7 / 64
effective rank bị sụp đổ: 4.6 / 64
```

Khi huấn luyện thật, cứ lấy ma trận đặc trưng của một batch trạng thái ở lớp áp chót (số mẫu × số chiều đặc trưng) và theo dõi effective rank theo thời gian. Thấy nó cứ tụt dần là nên dừng lại xem có chuyện gì.

### 12.7 SVD ẩn mình ở những đâu

Gom lại cho dễ nhớ:

| Phương pháp | Là SVD của ma trận nào | Dùng để làm gì |
|---|---|---|
| Giả nghịch đảo, bình phương tối thiểu | ma trận hồi quy $A$, với $A^+=V\Sigma^{-1}U^*$ | giải $Ax=b$ thừa hoặc thiếu phương trình, nhận dạng tham số |
| PCA | dữ liệu đã trừ trung bình | giảm chiều, trích đặc trưng |
| POD | ma trận snapshot của trường vật lý | tìm mode chủ đạo, dựng mô hình giảm bậc |
| DMD | ma trận snapshot, rồi chiếu toán tử tiến hóa lên $\hat U_r$ | tìm mode động lực và tần số, dự báo |
| Balanced truncation | tích các thừa số Cholesky của hai Gramian | giảm bậc mà vẫn giữ quan hệ vào–ra |
| ERA (Eigensystem Realization Algorithm) | ma trận Hankel của đáp ứng xung | dựng mô hình không gian trạng thái từ dữ liệu |
| Kabsch / Procrustes | ma trận hiệp phương sai chéo | tìm phép xoay khớp tốt nhất |
| Total least squares | ma trận ghép $[A\ b]$ | hồi quy khi cả đầu vào lẫn đầu ra đều có nhiễu |

## 13. Mấy điều mình tự nhắc mỗi khi dùng SVD

- numpy trả về `VT` chứ không phải `V`, và `S` là véc-tơ 1D.
- Ma trận cao và hẹp thì luôn để `full_matrices=False`.
- Xem kỹ dữ liệu đang xếp mẫu theo cột (kiểu snapshot) hay theo hàng (kiểu sklearn, học sâu). Đổi cách xếp thì $U$ và $V$ đổi vai cho nhau.
- Muốn làm PCA thì nhớ trừ trung bình trước. Không trừ thì $u_1$ thường chỉ trỏ về phía giá trị trung bình.
- Các kênh khác đơn vị thì chuẩn hóa hoặc làm trắng trước khi diễn giải.
- Cần các giá trị kỳ dị nhỏ thì đừng đi đường vòng qua `eig(X.T @ X)`.
- Dữ liệu có nhiễu thì tự chọn hạng theo phổ, đừng tin `matrix_rank` mặc định.
- So sánh mode thì căn dấu trước. Nếu có các $\sigma$ sát nhau thì so cả không gian con.
- Giải bài toán ngược thì xem $\kappa$ trước khi tin nghiệm.

## 14. Gói lại

Ma trận nào cũng chỉ là xoay, kéo giãn, rồi lại xoay: $X=U\Sigma V^*$, với $Xv_i=\sigma_iu_i$. Các giá trị kỳ dị cho biết mỗi hướng quan trọng tới đâu. $\sigma_1$ là mức khuếch đại lớn nhất, $\sigma_{\min}$ là khoảng cách tới suy biến, và tỉ số $\kappa$ giữa chúng cho biết nghiệm sẽ nhạy với sai số tới mức nào. Viết dưới dạng tổng các lớp hạng một, SVD cho ta cách xấp xỉ một ma trận bằng ít thành phần nhất mà vẫn tốt nhất có thể.

Khi tính toán thì cứ dùng thư viện chuẩn, đừng đi qua $X^TX$. Nhớ rằng véc-tơ kỳ dị có thể đổi dấu, có thể xoay lẫn nhau khi $\sigma$ trùng nhau, và kết quả thay đổi theo đơn vị đo.

Với người làm điều khiển và robot, cái hay nhất của SVD là nó biến những câu hỏi có/không thành câu hỏi bao nhiêu. Không chỉ hỏi hệ có quan sát được không, mà hỏi quan sát tốt tới đâu và hướng nào yếu nhất. Không chỉ hỏi ma trận có khả nghịch không, mà hỏi nghiệm sẽ khuếch đại nhiễu bao nhiêu lần. Rồi phép xoay nào khớp hai đám điểm tốt nhất, cảm biến nào đang lệch khỏi nhịp chung của cả hệ.

Note sau mình sẽ viết về xấp xỉ hạng thấp tối ưu (định lý Eckart–Young) và chuyện nén dữ liệu bằng SVD.

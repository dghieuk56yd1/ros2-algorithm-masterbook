# 22.4. iLQR: tối ưu quỹ đạo phi tuyến

## 22.4.1. Tại sao cần {#tai-sao-can}

LQR ([bài 22.3](lqr-mpc.md)) giải đẹp nhưng chỉ cho hệ tuyến tính và chi phí bậc hai. Đỗ xe vi sai giữa hai cọc thì cả hai đều không. iLQR lặp LQR quanh quỹ đạo hiện tại. Nó là lõi của nhiều bộ MPC phi tuyến, và cho luôn bộ phản hồi để bám quỹ đạo.

## 22.4.2. Hình dung {#hinh-dung}

Bạn có một kế hoạch tệ. Đi **ngược** từ cuối về đầu, ở mỗi thời điểm hỏi: "nếu lúc này tôi lệch một chút thì về sau thiệt bao nhiêu, và nên chỉnh lệnh thế nào?" Rồi chạy **xuôi** lại với các chỉnh sửa đó. Lặp tới khi không còn gì để chỉnh.

## 22.4.3. Giải phẫu {#giai-phau}

Động học \(\mathbf x_{t+1}=\mathbf f(\mathbf x_t,\mathbf u_t)\), chi phí \(\sum_t\ell(\mathbf x_t,\mathbf u_t)+\ell_f(\mathbf x_N)\).

**Lượt ngược.** Giả sử chi phí từ \(t+1\) về sau xấp xỉ bậc hai theo độ lệch \(\delta\mathbf x\), với gradient \(\mathbf V_x'\) và Hessian \(\mathbf V_{xx}'\). Tuyến tính hóa \(\delta\mathbf x'=\mathbf A\delta\mathbf x+\mathbf B\delta\mathbf u\), thế vào:

\[
\begin{aligned}
\mathbf Q_x&=\boldsymbol\ell_x+\mathbf A^\top\mathbf V_x', & \mathbf Q_u&=\boldsymbol\ell_u+\mathbf B^\top\mathbf V_x'\\
\mathbf Q_{xx}&=\boldsymbol\ell_{xx}+\mathbf A^\top\mathbf V_{xx}'\mathbf A, & \mathbf Q_{uu}&=\boldsymbol\ell_{uu}+\mathbf B^\top\mathbf V_{xx}'\mathbf B, & \mathbf Q_{ux}&=\mathbf B^\top\mathbf V_{xx}'\mathbf A
\end{aligned}
\]

Cực tiểu theo \(\delta\mathbf u\):

\[
\delta\mathbf u^*=\mathbf k+\mathbf K\delta\mathbf x,\qquad \mathbf k=-\mathbf Q_{uu}^{-1}\mathbf Q_u,\quad \mathbf K=-\mathbf Q_{uu}^{-1}\mathbf Q_{ux}
\]

Thế lại được \(\mathbf V_x,\mathbf V_{xx}\) của thời điểm \(t\), rồi lùi tiếp. DDP giống hệt nhưng giữ thêm đạo hàm bậc hai của \(\mathbf f\).

**Lượt xuôi** chạy động học **thật**, với \(\mathbf u_t=\bar{\mathbf u}_t+\varepsilon\mathbf k_t+\mathbf K_t(\mathbf x_t-\bar{\mathbf x}_t)\).

**Ba cái phanh, thiếu là phân kỳ:**

1. *Line search*: giảm \(\varepsilon\) một nửa cho tới khi chi phí thật giảm được một phần của mức dự đoán \(\varepsilon\sum\mathbf k^\top\mathbf Q_u+\frac{\varepsilon^2}2\sum\mathbf k^\top\mathbf Q_{uu}\mathbf k\).
2. *Regularization*: cộng \(\mu\mathbf I\) vào \(\mathbf Q_{uu}\). \(\mu\) lớn thì thành gradient descent, giống Levenberg–Marquardt ([bài 19.5](ik-so.md)).
3. *Gauss–Newton cho vật cản*: chi phí \(\frac w2\max(0,r-d)^2\), Hessian lấy \(w\,\mathbf n\mathbf n^\top\), luôn không âm.

Mỗi vòng \(O(N(n+m)^3)\), **tuyến tính** theo chân trời \(N\). Giải QP đầy đủ cho mọi \(\mathbf u\) một lúc thì \(O(N^3)\).

## 22.4.4. Mã giả và code {#ma-gia-va-code}

```text
X <- mô phỏng với U ban đầu
lặp:
    lượt ngược: k_t, K_t
    lượt xuôi với eps = 1, 1/2, 1/4, ... tới khi chi phí giảm đủ
    không eps nào được: mu <- 10 mu;  được: mu <- mu / 10
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:ilqr"
```

## 22.4.5. Ví dụ số {#vi-du-so}

Xe từ gốc tới (3, 1), quay mặt về +x và dừng hẳn, trong 6 s, tránh hai cọc.

- Chi phí theo vòng: 275.5 → 29.2 → 1.05 → 0.362 → ... → **0.323** sau 10 vòng. Tới đích lệch 3.8 mm, 0.19°, lấn 1.6 mm vào vùng 45 cm quanh cọc (vì ràng buộc mềm).
- Gradient descent trên cùng bài: 100 bước còn 3.84, 1000 bước mới xuống 0.245.
- **Phản hồi \(\mathbf K\) miễn phí**: xô xe lệch 5 cm, 0.05 rad, 0.05 m/s lúc xuất phát. Chạy lệnh cũ thì cuối đường lệch 289 mm; dùng \(\mathbf K\) thì 4 mm.

**Vì sao gradient descent lại ra 0.245 < 0.323?** Nó rơi vào một cực tiểu khác: vòng dưới cả hai cọc, còn iLQR vòng trên.

![Hai cực tiểu địa phương của cùng bài toán](../images/ilqr.svg)

Đưa đường của gradient descent cho iLQR làm điểm đầu thì được 0.236. Ngược lại, đoán ban đầu "rẽ trái" cho 5.751, kẹt ở một cực tiểu tệ. iLQR tìm rất nhanh **đáy gần nhất**, không tìm đáy sâu nhất. Vì vậy trên robot, điểm đầu lấy từ A\* hoặc MPPI.

## 22.4.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Chi phí tăng rồi `nan` | Không có line search, hoặc \(\mathbf Q_{uu}\) không xác định dương | Đủ ba cái phanh ở trên |
| Đi xuyên qua cọc | Đoán ban đầu đi đúng giữa cọc, gradient đẩy sang hai bên triệt tiêu | Khởi tạo từ bộ tìm đường |
| Lệnh vượt giới hạn động cơ | iLQR không biết ràng buộc | Chặn trong lượt ngược (box-DDP), hoặc phạt |

## 22.4.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Hệ tuyến tính, chi phí bậc hai. iLQR cần mấy vòng?</summary>

Một. Mọi phép xấp xỉ khi đó đều chính xác, và \(\mathbf K_t\) đúng là gain LQR hữu hạn chân trời. Test của sách kiểm tra điều này.
</details>

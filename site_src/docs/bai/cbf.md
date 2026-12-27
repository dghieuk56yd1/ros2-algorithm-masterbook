# 22.5. Control barrier function

## 22.5.1. Tại sao cần {#tai-sao-can}

Bạn có một bộ điều khiển chạy tốt: MPPI, mạng nơ-ron, hoặc người cầm tay lái. Bạn muốn **bảo đảm** nó không đâm tường mà không phải viết lại. CBF là một lớp lọc đứng sau cùng: lệnh an toàn thì cho qua nguyên vẹn, lệnh nguy hiểm thì sửa **ít nhất có thể**.

## 22.5.2. Hình dung {#hinh-dung}

Thầy dạy lái ngồi ghế bên có bàn đạp phanh phụ. Bạn lái bình thường thì thầy không đụng gì. Càng gần vật cản, thầy càng siết tốc độ tiến lại gần. Sát mép thì chỉ còn được đi song song.

## 22.5.3. Giải phẫu {#giai-phau}

**Bước 1: tập an toàn.** Chọn \(h(\mathbf x)\) sao cho \(h\ge0\) là an toàn. Với cọc tâm \(\mathbf c\): \(h=\lVert\mathbf q-\mathbf c\rVert^2-r^2\).

**Bước 2: điều kiện.** Cho hệ \(\dot{\mathbf x}=\mathbf f+\mathbf g\mathbf u\), đòi hỏi

\[
\dot h(\mathbf x,\mathbf u)=\nabla h\cdot(\mathbf f+\mathbf g\mathbf u)\ \ge\ -\alpha\,h(\mathbf x)
\]

**Mệnh đề.** Bắt đầu với \(h(0)\ge0\) và luôn giữ điều kiện này thì \(h(t)\ge0\) mãi.

Chứng minh: xét \(z(t)=h(t)e^{\alpha t}\). \(\dot z=(\dot h+\alpha h)e^{\alpha t}\ge0\), nên \(z\) không giảm và \(z(t)\ge z(0)=h(0)\ge0\). Vậy \(h(t)\ge h(0)e^{-\alpha t}\ge0\). \(\square\)

Khác trường thế ở chỗ: điều kiện chỉ chặn **tốc độ** tiến về biên, không đẩy ra. Xa biên, \(\alpha h\) lớn, ràng buộc lỏng, bộ lọc im lặng.

**Bước 3: sửa ít nhất.** \(\mathbf u\) xuất hiện **tuyến tính**, nên đây là một QP nhỏ:

\[
\min_{\mathbf u}\lVert\mathbf u-\mathbf u_{\text{muốn}}\rVert^2\quad\text{với}\quad \nabla h_i\cdot\mathbf u\ge-\alpha h_i\ \ \forall i
\]

Một ràng buộc thì có công thức: \(\mathbf u=\mathbf u_{\text{muốn}}+\max\!\left(0,\frac{b-\mathbf a\cdot\mathbf u_{\text{muốn}}}{\lVert\mathbf a\rVert^2}\right)\mathbf a\). Trong mặt phẳng, nghiệm có nhiều nhất hai ràng buộc bị chạm, nên thử hết 0, 1, 2 ràng buộc là đủ.

**Bước 4: xe vi sai.** \(\omega\) không xuất hiện trong đạo hàm vị trí của trục bánh, nên không né ngang được. Điều khiển điểm \(\mathbf q\) nằm trước trục đoạn \(\ell\):

\[
\dot{\mathbf q}=\begin{bmatrix}\cos\theta&-\ell\sin\theta\\\sin\theta&\ell\cos\theta\end{bmatrix}\begin{bmatrix}v\\\omega\end{bmatrix}
\]

Ma trận có định thức \(\ell\ne0\), nghịch đảo được: \(\mathbf q\) đi được mọi hướng. Đổi lại phải cộng \(\ell\) vào bán kính an toàn.

## 22.5.4. Mã giả và code {#ma-gia-va-code}

```text
a_i <- 2 (q - c_i);  b_i <- -alpha (|q - c_i|^2 - r^2)
u   <- điểm gần u_muốn nhất thỏa a_i . u >= b_i với mọi i
(v, w) <- đổi u sang vận tốc xe
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:cbf"
```

## 22.5.5. Ví dụ số {#vi-du-so}

**Tính tay**: \(\mathbf q=(-1,0)\), cọc ở gốc, \(r=0.8\), \(\alpha=0.5\), muốn đi +x 0.3 m/s. \(h=1-0.64=0.36\). \(\mathbf a=(-2,0)\), \(b=-0.18\). Ràng buộc \(-2u_x\ge-0.18\), nên \(u_x\le0.09\): lệnh bị hạ từ 0.3 còn **0.09 m/s**.

**Xe vi sai lao thẳng tới đích**, một cọc lệch 5 cm. Không lọc: đâm sâu 280 mm. Có lọc:

| \(\alpha\) (1/s) | Khe nhỏ nhất (mm) | Bắt đầu lái ở \(x\) (m) | Tới đích (s) |
| --- | --- | --- | --- |
| 0.5 | 113 | 1.16 | 17.9 |
| 2 | 92 | 1.48 | 16.4 |
| 20 | 90 | 1.50 | 16.4 |

**100 bãi cọc của [bài 16.2](truong-the.md)**, bộ điều khiển "chỉ biết đi thẳng": không lọc thì 95 bãi có va chạm. Có lọc thì **0 va chạm**, 100 bãi tới đích, khe nhỏ nhất 90 mm. Trường thế trên cùng bãi kẹt 60.

**Nhưng** cọc nằm **chính giữa** đường thì xe dừng lại trước cọc và đứng đó mãi: sửa ít nhất nghĩa là chỉ giảm tốc, không rẽ. Thêm 30 % vận tốc ngang vào lệnh mong muốn thì qua được cọc (13 s). Bẫy chữ U thì cả hai đều kẹt. CBF bảo đảm **an toàn**, việc **tới nơi** là của bộ lập kế hoạch.

## 22.5.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Vẫn chạm nhẹ khi chạy chậm nhịp | Chứng minh cho thời gian liên tục; giữa hai chu kỳ lệnh giữ nguyên | Cộng lề \(v_{max}T\), chọn \(\alpha T\ll1\) |
| QP vô nghiệm | Nhiều ràng buộc cùng giới hạn lệnh mâu thuẫn nhau | Cho phép vi phạm có phạt (slack), và dừng xe |
| \(\mathbf u\) biến mất khỏi \(\dot h\) | Bậc tương đối cao, ví dụ \(h\) theo vị trí mà \(\mathbf u\) là gia tốc | Dùng \(h_2=\dot h+\alpha_1h\) (HOCBF) |

## 22.5.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. α rất lớn thì sao? α = 0 thì sao?</summary>

\(\alpha\) lớn: chỉ can thiệp sát biên, đòi hỏi phanh gấp mà động cơ có thể không làm nổi. \(\alpha=0\): \(\dot h\ge0\), robot không bao giờ được lại gần vật hơn hiện tại, kể cả khi đang ở rất xa.
</details>

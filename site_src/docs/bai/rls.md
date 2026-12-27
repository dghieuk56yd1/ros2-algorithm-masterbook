# 13.1. Bình phương tối thiểu đệ quy (RLS)

## 13.1.1. Tại sao cần {#tai-sao-can}

Chương 8 đo tham số động cơ một lần rồi ghi vào code ([mục 8.2.2](nhan-dang-dong-co.md#identify)). Nhưng chở thêm 5 kg thì động cơ yếu đi, pin tụt thì yếu nữa. RLS cập nhật tham số **sau mỗi mẫu**, không lưu lại dữ liệu cũ, đủ nhẹ để chạy trên ESP32.

## 13.1.2. Hình dung {#hinh-dung}

Bạn đang giữ một ước lượng và **độ tự tin** của mình. Số liệu mới tới: nếu bạn đang mơ hồ, tin nó nhiều; nếu đã rất chắc, chỉ nhích một chút. Hệ số quên \(\lambda\) là "trí nhớ": mỗi mẫu trôi qua, số liệu cũ phai đi một ít.

## 13.1.3. Giải phẫu {#giai-phau}

Mô hình \(y_k=\boldsymbol\varphi_k^\top\boldsymbol\theta+e_k\). Cần cực tiểu tổng bình phương có trọng số phai dần:

\[
J_k(\boldsymbol\theta)=\sum_{i\le k}\lambda^{k-i}\big(y_i-\boldsymbol\varphi_i^\top\boldsymbol\theta\big)^2
\]

**Bước 1.** Đạo hàm bằng 0 cho \(\mathbf S_k\hat{\boldsymbol\theta}_k=\mathbf r_k\), với

\[
\mathbf S_k=\lambda\mathbf S_{k-1}+\boldsymbol\varphi_k\boldsymbol\varphi_k^\top,\qquad \mathbf r_k=\lambda\mathbf r_{k-1}+\boldsymbol\varphi_k y_k
\]

**Bước 2.** Nghịch đảo \(\mathbf S_k\) mỗi bước thì đắt. Nó chỉ thay đổi một hạng (rank 1), nên dùng công thức Sherman–Morrison. Đặt \(\mathbf P=\mathbf S^{-1}\):

\[
\mathbf P_k=\frac1\lambda\left(\mathbf P_{k-1}-\mathbf K_k\boldsymbol\varphi_k^\top\mathbf P_{k-1}\right),\qquad
\mathbf K_k=\frac{\mathbf P_{k-1}\boldsymbol\varphi_k}{\lambda+\boldsymbol\varphi_k^\top\mathbf P_{k-1}\boldsymbol\varphi_k}
\]

**Bước 3.** Thế vào \(\hat{\boldsymbol\theta}_k=\mathbf P_k\mathbf r_k\) rồi rút gọn:

\[
\hat{\boldsymbol\theta}_k=\hat{\boldsymbol\theta}_{k-1}+\mathbf K_k\big(y_k-\boldsymbol\varphi_k^\top\hat{\boldsymbol\theta}_{k-1}\big)
\]

Phần trong ngoặc là sai số dự đoán. Đây đúng là hình dạng của bộ lọc Kalman: \(\mathbf P\) là covariance (chia cho phương sai nhiễu đo), \(\mathbf K\) là Kalman gain. RLS với \(\lambda=1\) là Kalman cho một trạng thái **không đổi**.

**Trí nhớ hiệu dụng**: \(\sum_i\lambda^i=1/(1-\lambda)\). \(\lambda=0.98\) nhớ khoảng 50 mẫu, tức 1 giây ở 50 Hz.

**Chỗ nguy hiểm.** Khi \(\boldsymbol\varphi=0\) (xe đứng yên), công thức còn \(\mathbf P_k=\mathbf P_{k-1}/\lambda\): \(\mathbf P\) phình theo hàm mũ. Sau một lúc nghỉ, mẫu đầu tiên, dù chỉ là nhiễu, sẽ hất tham số đi rất xa.

## 13.1.4. Mã giả và code {#ma-gia-va-code}

```text
mỗi mẫu (phi, y):
    K     <- P phi / (lambda + phi' P phi)
    theta <- theta + K (y - phi' theta)
    P     <- (P - K phi' P) / lambda
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:rls"
```

## 13.1.5. Ví dụ số {#vi-du-so}

**Tính tay**, một tham số \(y=\theta\varphi\), \(\lambda=1\), \(P_0=100\):

| \(\varphi\), \(y\) | \(K\) | \(\hat\theta\) | \(P\) |
| --- | --- | --- | --- |
| 1, 2.1 | \(100/101=0.990\) | 2.0792 | 0.9901 |
| 2, 3.9 | \(1.980/4.960=0.399\) | 1.9760 | 0.1996 |
| 3, 6.3 | \(0.599/2.796=0.214\) | 2.0557 | 0.0714 |

\(K\) nhỏ dần: càng có nhiều dữ liệu, càng khó lay.

**Động cơ bánh xe** \(\omega_{k+1}=a\omega_k+bu_k+c\), nhiễu 0.02 rad/s, tải thay đổi ở mẫu 300 (\(b\) từ 3.40 xuống 1.90):

| \(\lambda\) | \(b\) ở mẫu 600 (thật 1.900) | Vào trong 10 % sau | Dao động của \(b\) khi tải không đổi |
| --- | --- | --- | --- |
| 1.00 | 1.417 | không kịp trong 300 mẫu | 0.003 |
| **0.98** | **1.900** | **124 mẫu** | **0.015** |
| 0.90 | 1.780 | 290 mẫu (rung ra vào) | 0.120 |

\(\lambda=1\) cho kết quả trùng với giải cả lô tới \(3\cdot10^{-6}\), nhưng không quên được động cơ cũ. \(\lambda=0.9\) quên quá nhanh, chạy theo nhiễu.

Để bánh nghỉ 300 mẫu (6 giây) với \(\lambda=0.98\): \(P\) phình **429 lần**.

## 13.1.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Xe đứng yên một lúc, chạy lại thì tham số nhảy loạn | \(\mathbf P\) phình lúc không có kích thích | Ngừng cập nhật khi \(\lVert\boldsymbol\varphi\rVert\) nhỏ hoặc \(u\) không đổi; chặn vết của \(\mathbf P\) |
| \(a\) và \(b\) sai, nhưng dự đoán vẫn đúng | \(u\) không đổi: \(\omega\) và \(u\) tỉ lệ với nhau, không tách được | Thay đổi lệnh (persistent excitation) |
| Sau vài giờ, \(\mathbf P\) mất đối xứng, nổ số | Sai số làm tròn, nhất là `float` 32 bit | \(\mathbf P\leftarrow(\mathbf P+\mathbf P^\top)/2\), hoặc dạng căn bậc hai |

## 13.1.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Pin tụt chậm trong 30 phút, vòng lặp 50 Hz. Chọn λ bao nhiêu?</summary>

Cần nhớ khoảng 1 phút, tức 3000 mẫu: \(\lambda=1-1/3000=0.9997\). Nhỏ hơn nữa chỉ thêm rung mà không nhanh hơn việc cần theo dõi.
</details>

<details markdown="1">
<summary>2. Vì sao P khởi tạo lớn?</summary>

\(\mathbf P_0^{-1}\) là trọng số của giá trị đoán ban đầu. \(\mathbf P_0\) lớn nghĩa là "tôi chưa biết gì", và vài mẫu đầu quyết định. Đặt nhỏ thì giá trị đoán sai sẽ dai dẳng.
</details>

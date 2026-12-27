# 14.6. Tiền tích phân IMU

## 14.6.1. Tại sao cần {#tai-sao-can}

IMU cho 200 mẫu mỗi giây, camera 20 ảnh. Bộ tối ưu (VIO, LIO) thay đổi pose và bias của mỗi keyframe **trong từng vòng lặp**. Nếu mỗi lần đổi phải tích phân lại mọi mẫu IMU thì không kịp. Tiền tích phân gom 200 mẫu thành **một** ràng buộc, tính một lần dùng mãi. VINS-Mono, ORB-SLAM3, LIO-SAM và GTSAM đều dựa trên ý này.

## 14.6.2. Hình dung {#hinh-dung}

Ghi nhật ký hành trình **so với lúc xuất phát**: "từ điểm bắt đầu, tôi quay chừng này, đi chừng này". Sau này phát hiện điểm bắt đầu trên bản đồ sai, nhật ký vẫn đúng, chỉ cần đặt nó vào chỗ mới.

## 14.6.3. Giải phẫu {#giai-phau}

**Bước 1: tích phân thường.** Từ keyframe \(i\) tới \(j\):

\[
\mathbf v_j=\mathbf v_i+\mathbf g T+\sum_k\mathbf R_k(\tilde{\mathbf a}_k-\mathbf b_a)\Delta t
\]

\(\mathbf R_k\) phụ thuộc \(\mathbf R_i\): đổi \(\mathbf R_i\) là phải tính lại cả tổng.

**Bước 2: rút \(\mathbf R_i\) ra ngoài.** \(\mathbf R_k=\mathbf R_i\Delta\mathbf R_{ik}\). Định nghĩa các đại lượng **chỉ phụ thuộc số đo**:

\[
\Delta\mathbf R=\prod_k\operatorname{Exp}\big((\tilde{\boldsymbol\omega}_k-\mathbf b_g)\Delta t\big),\quad
\Delta\mathbf v=\sum_k\Delta\mathbf R_{ik}(\tilde{\mathbf a}_k-\mathbf b_a)\Delta t,\quad
\Delta\mathbf p=\sum_k\Big(\Delta\mathbf v_{ik}\Delta t+\tfrac12\Delta\mathbf R_{ik}(\tilde{\mathbf a}_k-\mathbf b_a)\Delta t^2\Big)
\]

Khi đó dự đoán từ **mọi** trạng thái đầu:

\[
\mathbf R_j=\mathbf R_i\Delta\mathbf R,\quad \mathbf v_j=\mathbf v_i+\mathbf gT+\mathbf R_i\Delta\mathbf v,\quad \mathbf p_j=\mathbf p_i+\mathbf v_iT+\tfrac12\mathbf gT^2+\mathbf R_i\Delta\mathbf p
\]

**Bước 3: covariance.** Sai số \(\boldsymbol\eta=(\delta\boldsymbol\phi,\delta\mathbf v,\delta\mathbf p)\) lan truyền tuyến tính. Dùng \(\operatorname{Exp}(\boldsymbol\phi+\delta)\approx\operatorname{Exp}(\boldsymbol\phi)\operatorname{Exp}(\mathbf J_r\delta)\) và \(\mathbf R\operatorname{Exp}(\delta\boldsymbol\phi)\mathbf a\approx\mathbf R\mathbf a-\mathbf R[\mathbf a]_\times\delta\boldsymbol\phi\):

\[
\boldsymbol\eta_{k+1}=\underbrace{\begin{bmatrix}\delta\mathbf R^\top&0&0\\-\Delta\mathbf R[\mathbf a]_\times\Delta t&\mathbf I&0\\-\frac12\Delta\mathbf R[\mathbf a]_\times\Delta t^2&\mathbf I\Delta t&\mathbf I\end{bmatrix}}_{\mathbf A}\boldsymbol\eta_k+\underbrace{\begin{bmatrix}\mathbf J_r\Delta t\\0\\0\end{bmatrix}}_{\mathbf B}\mathbf n_g+\underbrace{\begin{bmatrix}0\\\Delta\mathbf R\Delta t\\\frac12\Delta\mathbf R\Delta t^2\end{bmatrix}}_{\mathbf C}\mathbf n_a
\]

Suy ra \(\boldsymbol\Sigma\leftarrow\mathbf A\boldsymbol\Sigma\mathbf A^\top+\mathbf B\boldsymbol\Sigma_g\mathbf B^\top+\mathbf C\boldsymbol\Sigma_a\mathbf C^\top\).

**Bước 4: sửa bias không cần tích phân lại.** Bias đi vào công thức **đúng như nhiễu**, chỉ ngược dấu. Vậy Jacobian theo bias dùng lại \(\mathbf A,\mathbf B,\mathbf C\):

\[
\mathbf J\leftarrow\mathbf A\mathbf J-[\mathbf B\ \ \mathbf C],\qquad
\Delta\mathbf R(\mathbf b+\delta\mathbf b)\approx\Delta\mathbf R\operatorname{Exp}(\mathbf J_{\phi g}\delta\mathbf b_g),\quad \Delta\mathbf v\approx\Delta\mathbf v+\mathbf J_v\delta\mathbf b,\ \dots
\]

Vài phép nhân ma trận thay cho 200 bước tích phân.

## 14.6.4. Mã giả và code {#ma-gia-va-code}

```text
mỗi mẫu IMU:
    Sigma <- A Sigma A' + B Sg B' + C Sa C';   J <- A J - [B C]
    p <- p + v dt + R a dt^2/2;  v <- v + R a dt;  R <- R Exp(w dt)     # đúng thứ tự này
bias đổi: sửa (R, v, p) bằng J db
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:preint"
```

## 14.6.5. Ví dụ số {#vi-du-so}

200 mẫu trong 1 giây, quay 49.9°. Kết quả trùng với tích phân trực tiếp từ một trạng thái đầu bất kỳ (test so tới sai số làm tròn).

**Bias thay đổi sau khi đã tích phân** (sai số so với tích phân lại từ đầu):

| Bias đổi (rad/s, m/s²) | Vị trí, không sửa | Vị trí, sửa bằng \(\mathbf J\) | Góc, không sửa → sửa |
| --- | --- | --- | --- |
| 0.001, 0.01 | 4.96 mm | **0.0002 mm** | 0.056° → 0.00000° |
| 0.01, 0.1 | 49.6 mm | **0.021 mm** | 0.56° → 0.0003° |
| 0.05, 0.5 | 248 mm | **0.53 mm** | 2.81° → 0.007° |

Bias tăng 10 lần thì sai số còn lại tăng 100 lần: đúng là phần bậc hai bị bỏ.

**Covariance có đúng không?** 400 lần thêm nhiễu: trung bình \(\mathbf e^\top\boldsymbol\Sigma^{-1}\mathbf e=9.02\), lý thuyết là 9 (chín ẩn). Sau 1 giây với IMU giả định này: góc 0.057°, vận tốc 11.4 mm/s, vị trí 6.2 mm.

## 14.6.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| \(\Delta\mathbf v\) lớn bất thường khi đứng yên | Đó là phản lực trọng trường, **bình thường**: \(\Delta\mathbf v\approx9.81\,T\) theo trục đứng | Trọng lực cộng ở bước dự đoán, đừng trừ hai lần |
| Covariance sai 200 lần | Nhầm mật độ nhiễu (rad/s/√Hz) với độ lệch chuẩn mỗi mẫu | \(\sigma_{\text{mẫu}}=\sigma_{\text{mật độ}}/\sqrt{\Delta t}\) |
| Kết quả lệch nhẹ có hệ thống | Cập nhật \(\mathbf R\) trước \(\mathbf v\) và \(\mathbf p\) | Đúng thứ tự p, v, R; hoặc dùng trung điểm |
| VIO hỏng khi xe chạy thẳng đều | Không có gia tốc thì không quan sát được tỉ lệ và bias gia tốc | Thêm encoder; khởi động bằng vài động tác lắc |

## 14.6.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. IMU nằm yên trên bàn 2 giây, bias bằng 0. Δv, Δp là bao nhiêu? v_j là bao nhiêu?</summary>

Gia tốc kế đo \(+9.81\) theo trục đứng. \(\Delta\mathbf v=(0,0,19.62)\), \(\Delta\mathbf p=(0,0,19.62)\). Dự đoán: \(\mathbf v_j=0-9.81\cdot2+19.62=0\). Đúng: nó nằm yên.
</details>

<details markdown="1">
<summary>2. Bias gyro đổi 0.2 rad/s. Còn sửa bằng J được không?</summary>

Sai số bậc hai tăng theo bình phương: từ 0.53 mm ở 0.05 rad/s lên khoảng \(16\times0.53\approx8.5\) mm. Nên tích phân lại khi bias đổi quá một ngưỡng; các hệ thực tế đều có ngưỡng đó.
</details>

# 21.6. Từ hai ảnh ra chuyển động: KLT, ma trận essential

## 21.6.1. Tại sao cần {#tai-sao-can}

Camera rẻ hơn LiDAR và nhiều thông tin hơn. Chỉ từ hai ảnh liên tiếp tính ra được robot đã quay bao nhiêu và đi về hướng nào. Đó là visual odometry, gồm hai nửa: **theo dõi điểm** qua hai ảnh, rồi **giải hình học**.

## 21.6.2. Hình dung {#hinh-dung}

*Theo dõi*: dán một ô giấy trong suốt lên ảnh một, đẩy nó trên ảnh hai tới khi khớp. *Hình học*: nhắm một mắt rồi đổi mắt kia. Mỗi vật dịch một ít; vật gần dịch nhiều. Từ kiểu dịch của 60 điểm suy ra hai mắt đặt lệch nhau thế nào.

## 21.6.3. Giải phẫu {#giai-phau}

**KLT (Lucas–Kanade).** Tìm \(\mathbf d\) để ảnh hai tại \(\mathbf x+\mathbf d\) giống ảnh một tại \(\mathbf x\). Khai triển bậc một, \(\mathbf g\) là gradient ảnh:

\[
\min_{\mathbf d}\sum_{\mathbf x\in W}\big(I_1(\mathbf x)-I_2(\mathbf x+\mathbf d)\big)^2\ \Rightarrow\ \mathbf G\,\Delta\mathbf d=\sum\mathbf g\,\big(I_1-I_2\big),\qquad \mathbf G=\sum\mathbf g\mathbf g^\top
\]

Lặp vài lần (Gauss–Newton). Dạng *inverse compositional* lấy \(\mathbf g\) từ ảnh một, nên \(\mathbf G^{-1}\) chỉ tính một lần.

**Trị riêng của \(\mathbf G\) quyết định theo dõi được hay không.** Hai trị riêng lớn: góc, tốt. Một lớn một gần 0: cạnh thẳng, trượt dọc cạnh mà không hay (**bài toán khẩu độ**). Cả hai nhỏ: vùng trơn, vô dụng. Bộ chọn điểm Shi–Tomasi chỉ là "lấy điểm có trị riêng nhỏ nhất lớn nhất".

**Kim tự tháp ảnh.** Khai triển bậc một chỉ đúng khi \(\mathbf d\) nhỏ hơn cỡ nửa bước sóng của họa tiết. Thu nhỏ ảnh 8 lần thì dịch 18 px còn 2.3 px: giải ở ảnh nhỏ, nhân đôi, tinh chỉnh ở ảnh lớn hơn.

**Ràng buộc epipolar.** Điểm có tọa độ chuẩn hóa \(\mathbf a\) trong ảnh một, \(\mathbf b\) trong ảnh hai: \(\lambda_b\mathbf b=\lambda_a\mathbf R\mathbf a+\mathbf t\). Nhân có hướng với \(\mathbf t\) rồi nhân vô hướng với \(\mathbf b\), hai số hạng biến mất:

\[
\mathbf b^\top[\mathbf t]_\times\mathbf R\,\mathbf a=0,\qquad \mathbf E=[\mathbf t]_\times\mathbf R
\]

Độ sâu không còn trong phương trình. Mỗi cặp điểm cho **một** phương trình tuyến tính theo 9 phần tử của \(\mathbf E\).

**Thuật toán tám điểm.** Tám cặp trở lên, nghiệm là vector kỳ dị ứng với giá trị kỳ dị nhỏ nhất. Rồi ép \(\mathbf E\) về dạng hợp lệ: giá trị kỳ dị \((1,1,0)\). Trước đó phải **chuẩn hóa Hartley** (trọng tâm về 0, khoảng cách trung bình \(\sqrt2\)), nếu không bài toán mất điều kiện số.

**Tách \(\mathbf R,\mathbf t\)**: \(\mathbf E=\mathbf U\,\mathrm{diag}(1,1,0)\mathbf V^\top\) cho bốn nghiệm \((\mathbf U\mathbf W^{(\top)}\mathbf V^\top,\ \pm\mathbf u_3)\). Chỉ một nghiệm đặt các điểm **trước** cả hai camera.

**Không có tỉ lệ.** Nhân \(\mathbf t\) và mọi độ sâu với 2, ảnh không đổi. Một camera chỉ cho **hướng** của \(\mathbf t\). Tỉ lệ phải lấy từ encoder, IMU, hoặc camera thứ hai.

## 21.6.4. Mã giả và code {#ma-gia-va-code}

```text
điểm <- các góc tốt trong ảnh 1
d    <- KLT từ thô tới tinh cho từng điểm;  bỏ điểm sai số lớn
E    <- tám điểm (trong RANSAC, xem bài 21.2);  (R, t) <- nghiệm có điểm nằm trước camera
```

=== "KLT"

    ```python title="docs/scripts/advanced_algorithms.py"
    --8<-- "docs/scripts/advanced_algorithms.py:klt"
    ```

=== "Hình học hai ảnh"

    ```python title="docs/scripts/advanced_algorithms.py"
    --8<-- "docs/scripts/advanced_algorithms.py:epipolar"
    ```

## 21.6.5. Ví dụ số {#vi-du-so}

**KLT**, ô 15×15, ảnh họa tiết ngẫu nhiên, nhiễu 2 %, 25 điểm:

| Dịch thật (px) | Một tầng | Bốn tầng |
| --- | --- | --- |
| (0.3, −0.4) | 25/25, sai 0.022 px | 25/25, 0.022 px |
| (6, 4) | 25/25, 0.014 px | 25/25, 0.014 px |
| (15, 10) | **3/25** | **25/25**, 0.015 px |

**Bài toán khẩu độ**: một cạnh thẳng dịch (1, 1). KLT báo (2.00, −2.34). Phần **vuông góc** với cạnh đúng tuyệt đối (1.245 px), phần **dọc** cạnh thì vô nghĩa (−2.82 thay vì 0.67). Trị riêng của \(\mathbf G\): 0.0002 và 7.1.

**Hai ảnh**, 60 điểm cách 2.5–6 m, tiêu cự 600 px, trung vị 200 lần:

| Khoảng dời camera | Nhiễu (px) | Sai góc quay | Sai **hướng** của \(\mathbf t\) |
| --- | --- | --- | --- |
| 0.30 m | 0.2 | 0.13° | 0.9° |
| 0.30 m | 0.5 | 0.34° | 2.4° |
| 0.30 m | 1.0 | 0.68° | 4.7° |
| 0.05 m | 0.5 | 0.34° | **15.2°** |
| 1.00 m | 0.5 | 0.35° | 0.7° |
| 0.30 m, điểm trên **một bức tường** | 0.5 | 2.52° | **63.5°** |

Dời ít thì hướng đi sai nhiều, còn góc quay thì không đổi. Dòng cuối là suy biến: mọi điểm trên một mặt phẳng thì tám điểm có vô số nghiệm. Khi đó phải dùng homography, hoặc thuật toán năm điểm (Nistér).

## 21.6.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Robot đứng yên mà \(\mathbf t\) nhảy loạn | \(\mathbf t=0\): \(\mathbf E=0\), hướng không xác định | Chỉ tính khi điểm dịch trung bình trên vài px; chọn keyframe thưa |
| Theo dõi trôi dần sau nhiều ảnh | Sai số mỗi cặp cộng dồn | So lại với ảnh **gốc** của điểm, bỏ điểm khi khác quá |
| Kết quả hỏng vì vài điểm sai | Tám điểm là bình phương tối thiểu, không chịu ngoại lai | RANSAC ([bài 21.2](pnp.md)) |
| Mờ khi robot quay | Phơi sáng dài | Phơi sáng ngắn, thêm IMU ([bài 14.6](tien-tich-phan.md)) |

## 21.6.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Xe có encoder. Lấy tỉ lệ của t thế nào?</summary>

Encoder cho quãng đường \(\Delta s\) giữa hai ảnh; \(\mathbf t=\Delta s\,\hat{\mathbf t}\). Hướng từ camera, độ dài từ encoder. Cần hiệu chuẩn camera so với trục bánh ([bài 21.3](hand-eye.md)).
</details>

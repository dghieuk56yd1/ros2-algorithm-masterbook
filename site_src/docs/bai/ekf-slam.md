# 14.2. EKF-SLAM: vì sao thấy lại chỗ cũ thì sửa được tất cả

## 14.2.1. Tại sao cần {#tai-sao-can}

Chương 14 đi thẳng tới đồ thị tư thế. Nhưng EKF-SLAM là nơi thấy rõ nhất **vì sao đóng vòng sửa được cả bản đồ**: câu trả lời nằm trong các ô ngoài đường chéo của một ma trận.

## 14.2.2. Hình dung {#hinh-dung}

Bạn đi trong nhà lạ, ước lượng vị trí từng đồ vật **so với chỗ mình đứng**. Nếu bạn đang nhầm chỗ mình 10 cm thì mọi đồ vật vừa ghi cũng lệch cùng 10 cm, cùng hướng. Khi quay lại cửa ra vào và nhận ra mình nhầm, bạn sửa được **tất cả** cùng lúc.

## 14.2.3. Giải phẫu {#giai-phau}

**Trạng thái** gộp robot và \(m\) mốc: \(\mathbf x=(x,y,\theta,\ \mathbf l_1,\dots,\mathbf l_m)\), \(\mathbf P\) cỡ \((3+2m)^2\).

**Dự đoán**: mốc đứng yên, nên chỉ khối robot và các khối chéo thay đổi, \(O(m)\):

\[
\mathbf P_{rr}\leftarrow\mathbf F\mathbf P_{rr}\mathbf F^\top+\mathbf G\mathbf Q\mathbf G^\top,\qquad \mathbf P_{rl}\leftarrow\mathbf F\mathbf P_{rl}
\]

**Thêm mốc mới** thấy ở \((r,\beta)\): \(\mathbf l=\mathbf p+r(\cos(\theta+\beta),\sin(\theta+\beta))\). Covariance của nó thừa hưởng sai số robot:

\[
\mathbf P_{ll}=\mathbf G_x\mathbf P_{rr}\mathbf G_x^\top+\mathbf G_z\mathbf R\mathbf G_z^\top,\qquad \mathbf P_{l\,*}=\mathbf G_x\mathbf P_{r\,*}
\]

Khối thứ hai là chìa khóa: mốc mới **tương quan** với robot và với mọi mốc cũ.

**Cập nhật** khi thấy lại mốc \(k\): \(\mathbf H\) chỉ có năm cột khác 0, nhưng \(\mathbf K=\mathbf P\mathbf H^\top\mathbf S^{-1}\) thì **đầy**. Mốc \(j\) không nhìn thấy cũng được sửa, đúng bằng phần tương quan \(\mathbf P_{jk}\). Bỏ các khối chéo cho nhẹ thì mất hết khả năng này.

**Ba tính chất** (Dissanayake và cộng sự, 2001): định thức của khối bản đồ không bao giờ tăng khi cập nhật; các mốc dần tương quan hoàn toàn; sai số của mốc có **sàn** bằng sai số pose robot lúc thấy mốc đầu tiên.

**Giá**: cập nhật \(O(m^2)\). 100 mốc thì \(\mathbf P\) có 41 209 số; 1000 mốc thì 4 triệu số, 32 MB.

## 14.2.4. Mã giả và code {#ma-gia-va-code}

```text
mỗi bước: dự đoán bằng odometry (khối robot và khối chéo)
mỗi mốc thấy được:
    chưa có: nối thêm vào x và P
    đã có:   cập nhật EKF, chỉ dùng 5 cột của H
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:ekfslam"
```

## 14.2.5. Ví dụ số {#vi-du-so}

Vòng vuông 32 m, 24 mốc, tầm nhìn 3 m, nhiễu đo 5 cm và 0.02 rad, 20 lần chạy:

| | Sai vị trí RMS | Chỉ odometry | NEES (đúng là 3) |
| --- | --- | --- | --- |
| Vòng 1 | 12.5 cm | 27.3 cm | 3.94 |
| Vòng 2 | **5.2 cm** | 48.4 cm | 2.72 |

![Độ bất định của mốc rơi xuống khi đóng vòng](../images/slam.svg)

Độ lệch chuẩn của mốc tệ nhất lên tới 20.6 cm, rồi rơi xuống 10.0 cm ngay khi robot thấy lại các mốc đầu tiên (trung bình 5 lần chạy). Ở lần chạy vẽ trong hình, lúc đó robot còn cách mốc tệ nhất 4.1 m, ngoài tầm nhìn 3 m: nó được sửa **từ xa**, qua tương quan. Sau vòng 2 còn 9.2 cm: vòng hai chỉ góp thêm từng chút. Tương quan trung bình giữa các mốc là 0.65.

**Chỗ yếu.** Tăng nhiễu lên 0.1 (m, rad, và 10 % odometry): NEES vòng 1 nhảy lên **10.8**. Bộ lọc tự tin quá mức gấp hơn ba lần. Nguyên nhân là tuyến tính hóa quanh góc \(\theta\) sai, mỗi lần một góc khác, tạo ra "thông tin" về hướng tuyệt đối mà cảm biến không hề cung cấp. SLAM đồ thị sửa được vì nó tuyến tính hóa lại từ đầu ([bài 14.4](do-thi-tu-the.md)).

## 14.2.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Bản đồ nổ tung trong một bước | Ghép nhầm mốc, EKF không rút lại được | Cổng Mahalanobis chặt, chỉ thêm mốc sau vài lần thấy |
| Chậm dần theo thời gian | \(O(m^2)\) | Bản đồ con, hoặc chuyển sang đồ thị |
| \(\mathbf P\) có trị riêng âm | Làm tròn | Đối xứng hóa, dạng Joseph ([bài 13.4](ekf.md)) |

## 14.2.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Robot đi mãi không bao giờ quay lại chỗ cũ. EKF-SLAM có tốt hơn odometry không?</summary>

Có, nhưng chỉ chậm trôi hơn: mỗi mốc nối vài pose gần nhau. Sai số vẫn tăng không giới hạn. Chỉ thấy lại mốc **cũ** mới kéo nó xuống.
</details>

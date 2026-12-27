# 9.5. Rút đặc trưng: tường, góc, cột

## 9.5.1. Tại sao cần {#tai-sao-can}

360 điểm mỗi vòng, nhưng thứ robot cần chỉ là "tường ở đây, góc ở kia, chân bàn chỗ này". Đặc trưng nhẹ hơn hàng chục lần, chính xác hơn từng điểm, và dùng làm mốc cho EKF-SLAM ([bài 14.2](ekf-slam.md)), cập bến sạc, đi song song tường.

## 9.5.2. Hình dung {#hinh-dung}

Ba việc nối nhau: **gom** các điểm đứng gần nhau thành nhóm; **bẻ** mỗi nhóm thành các đoạn thẳng tại chỗ cong nhất; **khớp** mỗi đoạn thành một đường thẳng chuẩn. Góc phòng là giao của hai đường, không phải một điểm đo.

## 9.5.3. Giải phẫu {#giai-phau}

**DBSCAN.** Điểm **lõi** là điểm có ít nhất `min_pts` điểm (kể cả nó) trong bán kính \(\varepsilon\). Hai lõi cách nhau không quá \(\varepsilon\) thì cùng cụm; điểm không phải lõi mà nằm cạnh một lõi thì ăn theo cụm đó; còn lại là nhiễu. Không cần biết trước số cụm, và cụm có hình dạng tùy ý. Bản vét cạn là \(O(n^2)\), với 360 điểm không đáng kể.

**Split.** Nối điểm đầu với điểm cuối. Điểm xa dây cung nhất, nếu xa quá `tol`, là chỗ bẻ. Lặp lại cho hai nửa (đây là thuật toán Douglas–Peucker). **Merge**: hai đoạn kề nhau mà khớp chung một đường trong `tol` thì gộp lại, để sửa những chỗ bẻ thừa do nhiễu.

**Khớp đường bằng total least squares.** Không dùng \(y=ax+b\): tường thẳng đứng cho \(a=\infty\), và sai số chỉ đo theo trục \(y\). Viết đường là \(\mathbf n\cdot\mathbf x=\rho\), \(\lVert\mathbf n\rVert=1\), rồi cực tiểu tổng bình phương khoảng cách **vuông góc**:

\[
\min_{\mathbf n,\rho}\sum_i(\mathbf n\cdot\mathbf x_i-\rho)^2
\]

Đạo hàm theo \(\rho\) bằng 0 cho \(\rho=\mathbf n\cdot\bar{\mathbf x}\): đường luôn đi qua trọng tâm. Thế lại còn \(\min\mathbf n^\top\mathbf C\mathbf n\) với \(\mathbf C\) là ma trận hiệp phương sai của các điểm. Nghiệm là **vector riêng của trị riêng nhỏ nhất**: hướng mà đám điểm mỏng nhất.

**Khớp tròn (Kåsa).** \((x-a)^2+(y-b)^2=r^2\) không tuyến tính theo \((a,b,r)\), nhưng khai triển ra \(x^2+y^2=2ax+2by+c\) thì tuyến tính theo \((a,b,c)\), \(c=r^2-a^2-b^2\). Một lần `lstsq` là xong.

**Độ chính xác.** \(n\) điểm nhiễu \(\sigma\) trên đoạn dài \(\ell\): vị trí đường sai cỡ \(\sigma/\sqrt n\), góc sai cỡ \(\frac{\sigma}{\ell}\sqrt{12/n}\). Đường thẳng tốt hơn từng điểm \(\sqrt n\) lần.

## 9.5.4. Mã giả và code {#ma-gia-va-code}

```text
cụm <- DBSCAN(điểm)
for mỗi cụm:  nhỏ -> khớp tròn;  lớn -> split, merge, khớp từng đoạn
góc <- giao các cặp đường gần vuông góc
```

```python title="docs/scripts/intermediate_algorithms.py"
--8<-- "docs/scripts/intermediate_algorithms.py:lines"
```

## 9.5.5. Ví dụ số {#vi-du-so}

**Split bằng tay**: (0,0), (1,0.1), (2,0), (3,0.9), (4,2). Khoảng cách tới dây cung nối đầu cuối: 0, 0.358, **0.894**, 0.537, 0. Bẻ tại (2,0), đúng chỗ gấp khúc.

**Phòng chữ L có một cột**, 360 tia, nhiễu 10 mm:

![Đoạn thẳng, góc và cột tròn rút từ một vòng quét](../images/lines.svg)

- Sáu tường đủ cả sáu, góc lệch không quá 0.4°, khoảng cách lệch không quá 10.3 mm (tường ngắn và quét xiên là tệ nhất), các tường khác dưới 9 mm.
- Cột: tâm (1.195, −0.591), bán kính 0.147 m; thật là (1.2, −0.6), 0.15 m.
- 50 vòng quét: tìm được 300/300 góc, sai số RMS **4.7 mm**, nhỏ hơn cả nhiễu của một tia.
- Góc (3, −1.5) **bị cột che**, điểm đo gần nhất cách 408 mm, mà vẫn ra với sai số 5.3 mm vì hai bức tường kề nó còn thấy được.

## 9.5.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Tường xa vỡ thành nhiều cụm | Ở xa hoặc quét xiên, hai tia kề cách nhau \(r\,\Delta\theta/\sin\beta\), vượt \(\varepsilon\) | \(\varepsilon\) tăng theo \(r\) (adaptive breakpoint), hoặc lấy theo trường hợp xa nhất như ở đây (0.25 m) |
| Đường khớp bị nghiêng 1–2° | Điểm ở hai đầu thuộc bức tường kế | Bỏ hai điểm mỗi đầu trước khi khớp |
| Bán kính cột luôn nhỏ hơn thật | Kåsa thiên lệch khi chỉ thấy một cung ngắn | Biết trước bán kính thì cố định nó; hoặc tinh chỉnh bằng Gauss–Newton |
| Cụm bị cắt đôi ở phía sau robot | Vòng quét bắt đầu ngay giữa một bức tường | Nối điểm cuối với điểm đầu, như `np.roll` trong code |

## 9.5.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Tường dài 2 m có 60 điểm nhiễu 10 mm. Khoảng cách và góc tường sai cỡ bao nhiêu?</summary>

Khoảng cách: \(10/\sqrt{60}=1.3\) mm. Góc: \(\frac{0.01}{2}\sqrt{12/60}=0.0022\) rad \(=0.13°\). Đi song song tường bằng cách này chính xác hơn hẳn dùng hai tia đơn lẻ.
</details>

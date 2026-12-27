# 16.4. Bộ lái Stanley

## 16.4.1. Tại sao cần {#tai-sao-can}

Pure Pursuit ([bài 16.5](bam-duong.md)) nhìn một điểm phía trước nên **cắt góc** khi vào cua. Stanley nhìn điểm **gần nhất** và sửa trực tiếp sai lệch ngang. Đây là luật lái của chiếc xe thắng DARPA Grand Challenge 2005, và chỉ có một dòng.

## 16.4.2. Hình dung {#hinh-dung}

Hai việc cộng lại. Một: đặt bánh trước **song song** với đường. Hai: nếu đang lệch sang phải, bẻ thêm về bên trái; lệch càng nhiều bẻ càng mạnh, chạy càng nhanh bẻ càng nhẹ.

## 16.4.3. Giải phẫu {#giai-phau}

Gọi \(e\) là khoảng lệch của **trục trước** (dương khi đường nằm bên trái), \(\psi\) là góc của đường trừ góc của thân xe, \(v\) là tốc độ. Góc lái:

\[
\delta=\psi+\arctan\frac{k\,e}{k_s+v}
\]

**Vì sao sai số tắt theo hàm mũ.** Bánh trước đi theo hướng \(\delta\) so với thân, tức hướng \(\delta-\psi\) so với đường. Nó tiến lại gần đường với tốc độ \(v\sin(\delta-\psi)\):

\[
\dot e=-v\sin(\delta-\psi)=-v\sin\left(\arctan\frac{ke}{k_s+v}\right)=\frac{-v\,k\,e}{\sqrt{(k_s+v)^2+(ke)^2}}
\]

Khi \(e\) nhỏ, căn xấp xỉ \(k_s+v\), nên \(\dot e\approx-\frac{v}{k_s+v}k\,e\). Với \(k_s\ll v\), \(e(t)\approx e(0)e^{-kt}\): hằng số thời gian \(1/k\), **không phụ thuộc tốc độ**. Khi \(e\) lớn, \(\dot e\to-v\): xe lao thẳng góc về phía đường, rồi tự chuyển sang tắt dần. Dấu của \(\dot e\) luôn ngược dấu \(e\), nên ổn định từ mọi khoảng lệch, chừng nào góc lái chưa bị giới hạn.

**Vào cua.** Khi \(e=0\), luật chỉ còn \(\delta=\psi\): bánh trước tiếp tuyến với đường. Trên cung tròn bán kính không đổi, thân xe tự xoay tới góc cần thiết, nên **không có sai số xác lập**. Pure Pursuit bám trục **sau** và có một dây cung, nên cắt vào trong.

## 16.4.4. Mã giả và code {#ma-gia-va-code}

```text
i   <- điểm của đường gần trục trước nhất
psi <- góc đường tại i - góc xe
delta <- chặn( psi + atan(k e / (k_s + v)) )
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:stanley"
```

## 16.4.5. Ví dụ số {#vi-du-so}

**Đường thẳng**, lệch 5 cm, \(k=1\), \(v=0.5\), \(k_s=0.1\): lý thuyết cho hằng số thời gian \(\frac{k_s+v}{kv}=1.20\) s. Mô phỏng: 1.20 s.

**Đường chữ S** bán kính 1 m, trục bánh 0.3 m, tính sai lệch trên phần cong (Stanley đo ở trục trước, Pure Pursuit đo ở trục sau, lookahead 0.5 m):

| \(v\) (m/s) | Trễ lái (s) | Stanley RMS (mm) | Pure Pursuit RMS (mm) | Tổng góc lái đã quay: Stanley, PP (rad) |
| --- | --- | --- | --- | --- |
| 0.5 | 0 | **2.9** | 22.7 | 5.30, 2.20 |
| 0.5 | 0.1 | **8.1** | 16.6 | 5.81, 2.87 |
| 1.0 | 0 | **15.8** | 22.3 | 3.88, 2.21 |
| 1.0 | 0.1 | 26.0 | **10.2** | 4.30, 3.05 |

Đọc bảng này kỹ một chút. Stanley chính xác hơn khi chậm và không trễ, nhưng bẻ lái gấp đôi. Khi vừa nhanh vừa trễ, thứ hạng **đảo ngược**: nhìn trước 0.5 m bù được cho độ trễ, còn Stanley chỉ phản ứng với cái đã xảy ra. Ở đây trễ tình cờ triệt tiêu phần cắt góc của Pure Pursuit; đổi lookahead hay bán kính cua thì con số khác đi.

## 16.4.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Xe chạy **ra xa** đường | Sai dấu của \(e\) | Kiểm bằng một ca: xe ở dưới đường, đầu hướng +x, thì \(e>0\) và \(\delta>0\) |
| Rung lái khi chạy chậm | \(v\to0\), \(\arctan\) nhạy vô cùng | \(k_s>0\) |
| Rung lái khi chạy nhanh | Trễ của servo lái | Giảm \(k\), thêm phần nhìn trước |
| Áp cho xe vi sai không ra gì | Stanley cho **góc lái**, xe vi sai không có trục trước | Đặt một "trục trước ảo" cách trục bánh \(L\), rồi \(\omega=v\tan\delta/L\) |

## 16.4.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Xe lệch 0.4 m, v = 0.5, k = 1, k_s = 0.1, thân song song với đường. Góc lái?</summary>

\(\arctan(0.4/0.6)=33.7°=0.588\) rad. Vừa dưới giới hạn 0.6 rad của xe trong mô phỏng.
</details>

<details markdown="1">
<summary>2. Muốn sai số giảm 95 % trong 1 giây ở v = 1 m/s, bỏ qua k_s, thì k bằng bao nhiêu?</summary>

\(e^{-k}=0.05\), \(k=3.0\) 1/s. Trước khi dùng, so với độ trễ: \(k\,T_d=3\cdot0.1=0.3\), còn tạm; trễ 0.3 s thì chắc chắn lắc.
</details>

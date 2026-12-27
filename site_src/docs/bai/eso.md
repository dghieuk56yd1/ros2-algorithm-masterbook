# 22.2. Quan sát nhiễu: ESO và ADRC

## 22.2.1. Tại sao cần {#tai-sao-can}

Khâu I bù được tải, nhưng chậm: phải đợi sai số tích lại. Bộ quan sát nhiễu **đo** tải gián tiếp rồi trừ thẳng vào lệnh, không cần thêm cảm biến. Đây cũng là cách nhận ra bánh bị kẹt hay robot va phải vật.

## 22.2.2. Hình dung {#hinh-dung}

Bạn đẩy xe, biết mình đẩy 10 N thì xe phải nhanh lên từng này. Xe nhanh lên ít hơn. Phần thiếu đó **chính là** lực cản. Không cần biết nó là dốc, là thảm hay là má phanh kẹt: cứ đẩy thêm đúng từng đó.

## 22.2.3. Giải phẫu {#giai-phau}

**Bước 1: gom hết những gì không biết vào một chữ.** Mô hình bánh xe:

\[
\dot y=-a\,y+b_0u+f(t)
\]

\(f\) là **nhiễu tổng**: tải, ma sát, sai số của \(a\) và \(b_0\).

**Bước 2: coi \(f\) là một trạng thái.** Giả sử nó thay đổi chậm, \(\dot f\approx0\). Trạng thái mở rộng \((y,f)\), quan sát được từ \(y\):

\[
\frac{d}{dt}\begin{bmatrix}\hat y\\\hat f\end{bmatrix}=\begin{bmatrix}-a&1\\0&0\end{bmatrix}\begin{bmatrix}\hat y\\\hat f\end{bmatrix}+\begin{bmatrix}b_0\\0\end{bmatrix}u+\begin{bmatrix}\ell_1\\\ell_2\end{bmatrix}(y-\hat y)
\]

**Bước 3: chọn \(\ell\) bằng một con số.** Đặt cả hai cực tại \(-\omega_o\). Bản rời rạc: dự đoán bằng \(\mathbf F=e^{\mathbf AT}\), rồi sửa. Ma trận sai số là \((\mathbf I-\mathbf L\mathbf C)\mathbf F\), có vết \((1-\ell_1)F_{11}+1-\ell_2F_{12}\) và định thức \((1-\ell_1)F_{11}\). Muốn hai cực cùng ở \(p=e^{-\omega_oT}\) thì định thức là \(p^2\), vết là \(2p\):

\[
\ell_1=1-\frac{p^2}{F_{11}},\qquad \ell_2=\frac{(1-p)^2}{F_{12}}
\]

**Bước 4: khử nhiễu.** Đặt

\[
u=\frac{\omega_c(r-\hat y)+a\hat y-\hat f}{b_0}
\]

Thế vào mô hình: \(\dot y\approx\omega_c(r-y)\). Hệ nào cũng thành bậc nhất với băng thông \(\omega_c\), và **không có khâu I** mà vẫn không có sai số xác lập, vì \(\hat f\to f\).

**Giá phải trả.** \(\omega_o\) lớn thì \(\hat f\) nhanh nhưng đạo hàm luôn cả nhiễu đo. Và \(\omega_o\) phải chậm hơn phần động học bị bỏ quên (trễ, đàn hồi). Thường lấy \(\omega_o=3\) đến \(5\,\omega_c\).

## 22.2.4. Mã giả và code {#ma-gia-va-code}

```text
mỗi chu kỳ:
    (yh, fh) <- dự đoán bằng lệnh vừa gửi, rồi sửa bằng y
    u <- (wc (r - yh) + a yh - fh) / b0
```

```python title="docs/scripts/intermediate_algorithms.py"
--8<-- "docs/scripts/intermediate_algorithms.py:eso"
```

## 22.2.5. Ví dụ số {#vi-du-so}

\(a=12.5\), \(b_0=192.3\), \(\omega_c=12\) rad/s, chu kỳ 20 ms. Ở giây thứ 1 có tải tương đương \(-0.1\) duty, tức \(f=192.3\cdot(-0.1)=-19.2\) rad/s².

![ESO nhìn thấy tải và bù ngay](../images/eso.svg)

| Bộ quan sát | Tụt (rad/s) | Về trong 2 % sau | \(\hat f\) cuối | Rung lệnh khi nhiễu đo 0.1 rad/s |
| --- | --- | --- | --- | --- |
| Không có | 1.60 | không về | – | 0.0002 |
| 30 rad/s | 0.62 | 0.30 s | −19.2 | 0.006 |
| 60 rad/s | 0.44 | 0.21 s | −19.2 | 0.016 |
| 120 rad/s | 0.34 | 0.16 s | −19.2 | 0.030 |

Động cơ yếu đi 30 % mà không báo: sai số cuối vẫn 0.000, \(\hat f=-21.4\) tự gánh phần thiếu.

**Trễ mà mô hình không biết**: 40 ms thì ESO 120 rad/s lắc với biên độ 11 rad/s, còn 30 và 60 vẫn yên. 60 ms thì 60 cũng lắc. Đây là giới hạn thật của phương pháp.

## 22.2.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Tăng \(\omega_o\) thì động cơ kêu | Nhiễu encoder đi thẳng vào \(\hat f\) | Hạ \(\omega_o\), hoặc đo tốc độ tốt hơn ([bài 8.3](do-toc-do.md)) |
| Vọt lố lớn sau khi lệnh bão hòa | ESO nhận lệnh **chưa** chặn | Đưa vào ESO lệnh đã chặn, đúng cái động cơ nhận |
| Ổn trên bàn, lắc khi chạy qua mạng | Trễ lớn hơn \(1/\omega_o\) | Chạy ESO trên ESP32, đừng chạy trên laptop |

## 22.2.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Dùng f̂ để phát hiện bánh bị kẹt thế nào?</summary>

Bánh kẹt: \(y=0\), \(\dot y=0\), nên \(f=-b_0u\). Khi \(|\hat f|\) gần bằng \(b_0|u|\) và \(|y|\) nhỏ trong 0.2 s thì bánh đang kẹt. Tải thường không lấy hết toàn bộ lực đẩy.
</details>

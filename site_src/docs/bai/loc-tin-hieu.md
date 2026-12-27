# 8.1. Lọc tín hiệu: trung bình trượt, EMA, trung vị, Butterworth

## 8.1.1. Tại sao cần {#tai-sao-can}

Tốc độ đo từ encoder luôn rung, thỉnh thoảng có một mẫu sai hẳn (nhiễu điện, mất xung). Đưa thẳng vào PID thì khâu D phóng đại cái rung đó lên. Lọc nhiều quá thì tín hiệu tới muộn, và vòng điều khiển bắt đầu lắc.

## 8.1.2. Hình dung {#hinh-dung}

- **Trung bình trượt**: hỏi 9 người, lấy trung bình. Một người nói bậy là kết quả lệch.
- **Trung vị**: hỏi 5 người, xếp hàng, lấy người đứng giữa. Một người nói bậy chỉ đứng ở rìa, không ảnh hưởng.
- **EMA** (low-pass bậc một): giữ ý kiến cũ, mỗi lần chỉ sửa một phần theo người mới.

## 8.1.3. Giải phẫu {#giai-phau}

**Trung bình trượt** \(n\) mẫu: \(y_k=\frac1n\sum_{i=0}^{n-1}x_{k-i}\). Với nhiễu trắng phương sai \(\sigma^2\), các mẫu độc lập nên \(\operatorname{Var}(y)=\sigma^2/n\). Mẫu cũ nhất trễ \(n-1\), mới nhất trễ 0, nên trễ trung bình là \((n-1)/2\) mẫu.

**EMA**: \(y_k=y_{k-1}+\alpha(x_k-y_{k-1})\). Khai triển ra:

\[
y_k=\sum_{i\ge0}\alpha(1-\alpha)^i\,x_{k-i}
\]

Trọng số giảm theo cấp số nhân. Phương sai và trễ:

\[
\operatorname{Var}(y)=\sigma^2\sum_i\alpha^2(1-\alpha)^{2i}=\frac{\alpha}{2-\alpha}\sigma^2,\qquad
\text{trễ}=\sum_i i\,\alpha(1-\alpha)^i=\frac{1-\alpha}{\alpha}
\]

**Mệnh đề.** Chọn \(\alpha=\frac{2}{n+1}\) thì EMA có **cùng** độ rung và **cùng** độ trễ với trung bình trượt \(n\) mẫu.

Chứng minh: \(\frac{\alpha}{2-\alpha}=\frac{2/(n+1)}{2n/(n+1)}=\frac1n\), và \(\frac{1-\alpha}{\alpha}=\frac{(n-1)/(n+1)}{2/(n+1)}=\frac{n-1}2\). \(\square\)

EMA đạt cùng kết quả đó mà chỉ nhớ **một** số thay vì \(n\) số. Đó là lý do firmware hầu như luôn dùng EMA.

**Butterworth bậc 2** có đáp ứng phẳng nhất trong dải thông: \(|H(f)|^2=1/(1+(f/f_c)^4)\). Trên \(f_c\), biên độ giảm theo \(1/f^2\), nhanh gấp bội EMA (\(1/f\)). Rời rạc hóa bằng phép song tuyến, thay \(s\leftarrow\frac{1}{K}\frac{1-z^{-1}}{1+z^{-1}}\) với \(K=\tan(\pi f_c/f_s)\). Hàm tang có mặt để tần số cắt rơi đúng \(f_c\) sau khi rời rạc (pre-warping).

**Trung vị** không tuyến tính, nên không có đáp ứng tần số. Tính chất cần nhớ: cửa sổ \(n=2m+1\) xóa **sạch** mọi cụm gai dài tối đa \(m\) mẫu, dù gai cao bao nhiêu.

## 8.1.4. Mã giả và code {#ma-gia-va-code}

```text
y <- trung vị của n mẫu gần nhất      # bỏ gai trước
z <- z + alpha * (y - z)              # rồi mới làm mượt
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:filter"
```

## 8.1.5. Ví dụ số {#vi-du-so}

**Tính tay**: năm mẫu 5.0, 5.1, **13.0**, 4.9, 5.0. Trung bình là \(33/5=6.60\). Trung vị là 5.00.

**Mô phỏng**: bước 0 → 5 rad/s, nhiễu 0.3 rad/s, 2 % mẫu là gai ±8 rad/s, lấy mẫu 100 Hz.

| Bộ lọc | Rung khi không có gai (rad/s) | Rung khi có gai | Trễ (mẫu) |
| --- | --- | --- | --- |
| Không lọc | 0.301 | 1.174 | 0 |
| Trung bình trượt, \(n=9\) | 0.101 | 0.395 | 4.0 |
| EMA, \(\alpha=0.2\) | 0.101 | 0.392 | 4.0 |
| Trung vị, \(n=5\) | 0.162 | 0.164 | 2.0 |
| Butterworth 2, 3.5 Hz | 0.085 | 0.330 | 6.4 |
| **Trung vị 5 rồi EMA 0.33** | **0.118** | **0.119** | **4.0** |

Hai dòng 2 và 3 giống nhau đúng như mệnh đề. Dòng cuối có cùng độ trễ mà gần như không biết là có gai.

![Tốc độ bánh trước và sau khi lọc](../images/filter.svg)

## 8.1.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Lọc mượt rồi mà PID lắc | Trễ của bộ lọc ăn vào biên pha | Giảm \(n\), tăng \(\alpha\), hoặc hạ \(K_p\). Quy tắc: trễ lọc phải nhỏ hơn hằng số thời gian vòng kín ít nhất 5 lần |
| Đổi tần số vòng lặp, EMA mượt khác đi | \(\alpha\) gắn với chu kỳ | Tính \(\alpha=1-e^{-T/\tau}\) từ hằng số thời gian \(\tau\) |
| Gai vẫn lọt | EMA đặt **trước** trung vị, gai đã bị trải ra nhiều mẫu | Trung vị luôn đứng trước |
| Lọc góc yaw bị nhảy ở ±180° | Trung bình của 179° và −179° ra 0° | Lọc \(\sin\) và \(\cos\) riêng, rồi `atan2` |

## 8.1.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Muốn rung giảm 4 lần thì cần n bao nhiêu, trễ bao nhiêu ở 50 Hz?</summary>

\(\sqrt n=4\), nên \(n=16\), \(\alpha=2/17=0.118\). Trễ \(7.5\) mẫu, ở 50 Hz là 150 ms. Với bánh xe có \(\tau=80\) ms thì quá muộn.
</details>

<details markdown="1">
<summary>2. Encoder mất 3 mẫu liên tiếp (đọc về 0). Trung vị 5 mẫu cứu được không?</summary>

Không. \(n=5\) chỉ chịu được \(m=2\) mẫu hỏng. Cần \(n=7\), đổi lại trễ 3 mẫu.
</details>

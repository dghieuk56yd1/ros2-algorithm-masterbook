# 22.1. Bộ dự đoán Smith: vòng kín có trễ

## 22.1.1. Tại sao cần {#tai-sao-can}

Tốc độ bánh gửi qua Wi-Fi, PID chạy trên laptop, lệnh gửi ngược lại: đi về mất 0.2 s. PID nhanh gấp mấy lần độ trễ đó chắc chắn mất ổn định. Hạ \(K_p\) thì ổn định nhưng ì. Bộ dự đoán Smith lấy lại tốc độ, với một điều kiện: bạn **biết** độ trễ.

## 22.1.2. Hình dung {#hinh-dung}

Tắm bằng vòi nước nóng lạnh, vặn xong 5 giây mới thấy ấm. Người vội vặn liên tục rồi bỏng. Người khôn nhớ mình **đã vặn bao nhiêu**, tự nhẩm "5 giây nữa sẽ là 38 °C", và không vặn thêm.

## 22.1.3. Giải phẫu {#giai-phau}

Đối tượng \(G(s)e^{-Ls}\), mô hình \(\hat G(s)e^{-\hat Ls}\). Thay vì phản hồi \(y\), ta phản hồi

\[
y_{fb}=\underbrace{\hat y_0}_{\text{mô hình không trễ}}+\underbrace{\big(y-\hat y_0(t-\hat L)\big)}_{\text{phần mô hình đoán sai}}
\]

**Mệnh đề.** Mô hình đúng thì vòng kín bằng vòng kín không trễ, chỉ dời muộn đi \(L\).

Chứng minh: mô hình đúng thì \(Y=\hat Y_0e^{-Ls}\), ngoặc thứ hai bằng 0, nên \(y_{fb}=\hat y_0\). Bộ điều khiển \(C\) lúc này lái một hệ **không trễ**: \(\hat Y_0=\frac{CG}{1+CG}R\). Đầu ra thật \(Y=\frac{CG}{1+CG}e^{-Ls}R\). Mẫu số không còn \(e^{-Ls}\): độ trễ đã ra ngoài vòng. \(\square\)

Trễ \(L\) đầu tiên thì không ai xóa được: lệnh chưa tới nơi thì bánh chưa thể quay.

**Khi mô hình sai**, đa thức đặc trưng là \(1+C\hat G+C\big(Ge^{-Ls}-\hat Ge^{-\hat Ls}\big)\). Số hạng cuối càng lớn ở tần số cao, nên vòng càng nhanh càng nhạy với sai số của \(\hat L\).

## 22.1.4. Mã giả và code {#ma-gia-va-code}

```text
nhanh  <- đầu ra mô hình không trễ;  chậm <- nhanh của L giây trước
e      <- đích - (nhanh + (y - chậm))
u      <- PI(e);  cập nhật mô hình bằng u
```

```python title="docs/scripts/intermediate_algorithms.py"
--8<-- "docs/scripts/intermediate_algorithms.py:smith"
```

## 22.1.5. Ví dụ số {#vi-du-so}

Động cơ chương 8 qua 0.2 s trễ. PI nhanh (\(K_p=0.065\), hằng số vòng kín 0.08 s). Hệ số tới hạn khi có trễ là \(K_u=0.090\).

![Đáp ứng bước với độ trễ 0.2 giây](../images/smith.svg)

| Bộ điều khiển | Vọt lố | Ổn định sau |
| --- | --- | --- |
| PI nhanh, giả sử không trễ | 0 % | 0.20 s |
| PI nhanh, có trễ | 243 % | không ổn định |
| PI chậm (SIMC), có trễ | 7 % | 1.14 s |
| **Smith, mô hình đúng** | **0 %** | **0.40 s** (= 0.20 + 0.20) |
| Smith, trễ thật dài hơn 10 % | 10 % | 0.69 s |
| Smith, trễ thật dài hơn 20 % | 20 % | 0.82 s |
| Smith, trễ thật dài hơn 40 % | 39 % | 1.82 s |
| Smith, trễ thật ngắn hơn 40 % | 9 % | 1.59 s |

Sai trễ 40 % thì Smith còn tệ hơn PI chậm. Trên Wi-Fi, trễ dao động lớn, nên phải **đo** nó ([bài 10.2](dong-bo-gio.md)) và đệm cho đều trước khi dùng Smith.

## 22.1.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Ổn định lúc đầu, vài phút sau lắc | Trễ mạng đổi | Đóng dấu giờ vào message, đệm tới một độ trễ cố định |
| Sai số xác lập khi có tải trên hệ tích phân | Smith nguyên bản không khử được nhiễu đầu vào của khâu tích phân | Bản sửa đổi, hoặc [ESO](eso.md) |
| Robot thật nhanh hơn mô hình thì vọt lố | \(\hat G\) sai hệ số | Cập nhật bằng [RLS](rls.md) |

## 22.1.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Có Smith rồi thì đặt vòng kín nhanh bao nhiêu cũng được?</summary>

Theo mệnh đề thì được, nếu mô hình đúng tuyệt đối. Thực tế: sai lệch trễ \(\Delta L\) gây lệch pha \(\omega\Delta L\) ở tần số \(\omega\). Muốn lệch dưới 30° (0.52 rad) khi \(\Delta L=20\) ms thì băng thông phải dưới 26 rad/s.
</details>

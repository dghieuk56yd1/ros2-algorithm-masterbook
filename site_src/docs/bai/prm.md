# 15.4. PRM: bản đồ đường xác suất

## 15.4.1. Tại sao cần {#tai-sao-can}

RRT-Connect ([bài 15.3](lay-mau.md)) xây cây mới cho **mỗi** câu hỏi. Tay máy gắp 500 lần một ngày trong cùng một ô làm việc thì phí. PRM tốn công một lần, rồi mỗi câu hỏi chỉ là một lần A\* trên đồ thị có sẵn.

## 15.4.2. Hình dung {#hinh-dung}

Rắc 200 cái đinh lên bản đồ, bỏ những cái rơi vào vật cản, rồi căng chun giữa các đinh gần nhau nếu chun không vướng. Lần nào cần đi đâu, chỉ việc gắn điểm đầu, điểm cuối vào mạng chun và lần theo.

## 15.4.3. Giải phẫu {#giai-phau}

**Bán kính nối.** Nối quá gần thì mạng rời rạc, nối quá xa thì tốn công kiểm tra. PRM\* chọn

\[
r(n)=\gamma\left(\frac{\log n}{n}\right)^{1/d},\qquad \gamma>2\left(1+\tfrac1d\right)^{1/d}\left(\frac{\mu(X_{free})}{\zeta_d}\right)^{1/d}
\]

\(d\) là số chiều, \(\zeta_d\) là thể tích quả cầu đơn vị. Mỗi điểm khi đó có trung bình \(O(\log n)\) hàng xóm: ít nhất có thể mà vẫn bảo đảm đường tìm được tiến tới tối ưu khi \(n\to\infty\).

**Vì sao khe hẹp là ác mộng.** Đường đi có khoảng hở \(\delta\) dọc chiều dài \(\ell\). Phủ nó bằng khoảng \(2\ell/\delta\) quả cầu bán kính \(\delta/2\); quả cầu nào cũng phải có ít nhất một mẫu. Xác suất hỏng:

\[
P(\text{hỏng})\le\frac{2\ell}{\delta}\left(1-c\,\delta^d\right)^n
\]

Số mẫu cần tăng theo \(\delta^{-d}\): khe hẹp đi một nửa thì trong 2D cần gấp 4, trong 6D (tay máy) cần gấp **64**.

## 15.4.4. Mã giả và code {#ma-gia-va-code}

```text
XÂY:  lấy n điểm trống;  nối mọi cặp cách nhau < r(n) nếu đoạn nối trống
HỎI:  nối start, goal vào các điểm trong bán kính r;  A* trên đồ thị
```

```python title="docs/scripts/intermediate_algorithms.py"
--8<-- "docs/scripts/intermediate_algorithms.py:prm"
```

## 15.4.5. Ví dụ số {#vi-du-so}

Bản đồ 10×6 m, hai tường có cửa 0.6 m, 50 câu hỏi ngẫu nhiên, 5 seed:

| \(n\) | \(r\) (m) | Giải được | Dài hơn mạng 2500 điểm | Kiểm tra đoạn khi xây | Mỗi câu hỏi |
| --- | --- | --- | --- | --- | --- |
| 50 | 3.29 | 93.6 % | 19.3 % | 505 | 39 |
| 100 | 2.53 | 100 % | 12.3 % | 1 295 | 50 |
| 200 | 1.92 | 100 % | 6.8 % | 3 194 | 62 |
| 400 | 1.44 | 100 % | 3.7 % | 7 652 | 76 |
| 800 | 1.08 | 100 % | 1.8 % | 17 800 | 88 |

RRT-Connect cho từng câu: 138 lần kiểm tra, đường dài hơn 34 %. PRM 200 điểm hòa vốn sau \(3194/(138-62)\approx\) **42 câu hỏi**, và cho đường ngắn hơn hẳn.

**Thu hẹp cửa**, đi từ góc này sang góc kia (20 seed):

| Cửa (m) | \(n=100\) | \(n=200\) | \(n=400\) |
| --- | --- | --- | --- |
| 0.6 | 100 % | 100 % | 100 % |
| 0.3 | 90 % | 90 % | 100 % |
| 0.1 | 10 % | 15 % | 55 % |

## 15.4.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Có đường mà báo không có | Khe hẹp chưa có mẫu | Lấy mẫu thêm quanh vật cản (Gaussian, bridge sampling) |
| Đường cũ đâm vào vật mới | Mạng xây trên bản đồ cũ | Lazy PRM: kiểm tra lại các cạnh **của đường tìm được** trước khi chạy, cạnh hỏng thì xóa rồi tìm lại |
| Góc khớp nối vòng qua ±π | Khoảng cách Euclid trên góc | Dùng khoảng cách góc có quấn |

## 15.4.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Kho hàng đổi cách xếp kệ mỗi ngày, mỗi ngày 20 câu hỏi. PRM hay RRT-Connect?</summary>

Theo bảng trên, PRM hòa vốn ở khoảng 42 câu. 20 câu thì RRT-Connect ít công hơn, trừ khi bạn cần đường ngắn. Xây mạng ban đêm lúc CPU rảnh thì PRM lại thắng.
</details>

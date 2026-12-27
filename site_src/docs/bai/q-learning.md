# 18.3. Value iteration và Q-learning

## 18.3.1. Tại sao cần {#tai-sao-can}

Wavefront giả định robot luôn đi đúng ô mình muốn. Sàn trơn thì không: đi sát mép cầu thang có thể rơi. Khi kết quả hành động là **ngẫu nhiên**, câu hỏi không còn là "đường nào ngắn nhất" mà "ở mỗi chỗ nên làm gì để trung bình tốt nhất". Đây là nền của toàn bộ reinforcement learning.

## 18.3.2. Hình dung {#hinh-dung}

Mỗi ô có một "giá trị": đứng ở đây thì về sau kiếm được bao nhiêu. Ô cạnh đích giá trị cao, ô cạnh vực thấp. Giá trị lan dần từ đích ra, như sóng, nhưng mỗi bước lấy **trung bình** theo xác suất trượt. Q-learning học cùng bảng giá trị đó mà không được xem bản đồ, chỉ bằng cách đi thử.

## 18.3.3. Giải phẫu {#giai-phau}

**Phương trình Bellman.** Xác suất chuyển \(P(s'|s,a)\), thưởng \(r\), hệ số chiết khấu \(\gamma<1\):

\[
V^*(s)=\max_a\sum_{s'}P(s'|s,a)\big[r(s,a,s')+\gamma V^*(s')\big]
\]

Đặt vế phải là toán tử \(\mathcal T V\). Value iteration lặp \(V\leftarrow\mathcal TV\).

**Mệnh đề.** \(\mathcal T\) là phép co: \(\lVert\mathcal TU-\mathcal TV\rVert_\infty\le\gamma\lVert U-V\rVert_\infty\).

Chứng minh: dùng \(|\max_af(a)-\max_ag(a)|\le\max_a|f(a)-g(a)|\). Với mọi \(s\):

\[
|\mathcal TU(s)-\mathcal TV(s)|\le\max_a\gamma\sum_{s'}P(s'|s,a)\,|U(s')-V(s')|\le\gamma\lVert U-V\rVert_\infty
\]

vì các \(P\) cộng lại bằng 1. \(\square\) Theo định lý điểm bất động Banach, nghiệm tồn tại, duy nhất, và sai số giảm ít nhất \(\gamma\) lần mỗi vòng, từ **bất kỳ** khởi đầu nào.

**Q-learning.** Không biết \(P\). Giữ bảng \(Q(s,a)\), mỗi lần đi một bước thật \((s,a,r,s')\) thì nhích:

\[
Q(s,a)\leftarrow Q(s,a)+\alpha\Big[r+\gamma\max_{a'}Q(s',a')-Q(s,a)\Big]
\]

Ngoặc vuông là **sai số TD**. Kỳ vọng của nó bằng 0 đúng khi \(Q\) thỏa Bellman. Lấy trung bình bằng EMA ([bài 8.1](loc-tin-hieu.md)) thay cho phép cộng theo \(P\). Hội tụ khi mọi cặp \((s,a)\) được thử vô hạn lần và \(\sum\alpha=\infty,\ \sum\alpha^2<\infty\).

**Khám phá.** \(\epsilon\)-greedy: với xác suất \(\epsilon\) làm bừa, còn lại làm cách tốt nhất hiện biết. Không có \(\epsilon\), robot dừng ở con đường đầu tiên nó tìm thấy.

## 18.3.4. Mã giả và code {#ma-gia-va-code}

```text
lặp nhiều lượt:
    s <- chỗ bất kỳ
    while chưa kết thúc:
        a <- ngẫu nhiên (xác suất eps) hoặc argmax Q(s, .)
        đi thử, được r và s'
        Q(s,a) += alpha (r + gamma max Q(s', .) - Q(s,a));  s <- s'
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:rl"
```

## 18.3.5. Ví dụ số {#vi-du-so}

Sàn 9×5, hàng dưới là vực (−10), đích G (+10), mỗi bước −0.1, trượt ngang 20 %, \(\gamma=0.95\):

```text
 trượt 20 %      không trượt
 >>>v#>>>v       >>>v#>>>v
 ^^#v#^#vv       >^#v#^#>v
 ^^#>>^#>G       >^#>>^#>G
 ^^#^#^#^^       >^#^#^#>^
 XXXXXXXXX       XXXXXXXXX
```

Khác nhau ở cột đầu và cột 7: khi sàn trơn, robot **đi lên trước** cho xa vực, thay vì rẽ phải ngay. Đem chính sách "không trượt" ra sàn trơn thì giá trị ở điểm xuất phát tụt từ 2.363 xuống 2.139.

Value iteration: 58 vòng tới \(10^{-9}\). Mỗi vòng sai số nhân với 0.61, tốt hơn nhiều so với cận \(\gamma=0.95\).

| Q-learning, số lượt | Số bước đi thử | Kém tối ưu (trung bình 5 seed) | Seed tệ nhất |
| --- | --- | --- | --- |
| 100 | 2 492 | 4.162 | 8.934 |
| 300 | 5 409 | 0.621 | 1.482 |
| 1 000 | 15 187 | 0.016 | 0.028 |
| 10 000 | 139 330 | 0.010 | 0.026 |

36 ô mà cần 15 000 bước. Đó là lý do người ta huấn luyện trong mô phỏng, và thay bảng bằng mạng nơ-ron khi trạng thái liên tục.

## 18.3.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Robot đứng yên mãi | Phạt mỗi bước quá nhỏ so với rủi ro rơi, đứng yên là tối ưu | Xem lại thưởng: thuật toán làm đúng điều bạn **viết**, không phải điều bạn **muốn** |
| Học xong rồi quên | \(\alpha\) không giảm | \(\alpha=1/N(s,a)^{0.7}\) như code |
| Trong mô phỏng giỏi, ra thật hỏng | Xác suất trượt thật khác | Ngẫu nhiên hóa mô phỏng ([bài 27.5](domain-randomization.md)) |

## 18.3.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Cho trượt = 0, thưởng −1 mỗi bước, γ = 1. V* liên quan gì tới wavefront?</summary>

\(V^*(s)=-d(s)\) với \(d\) là số bước tới đích. Value iteration trở thành wavefront tính bằng cách quét lặp, chậm hơn BFS vì mỗi vòng quét cả bản đồ.
</details>

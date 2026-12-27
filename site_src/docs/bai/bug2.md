# 16.1. Bug2: tới đích khi không có bản đồ

## 16.1.1. Tại sao cần {#tai-sao-can}

Robot chỉ có cảm biến va chạm và biết hướng tới đích, **không có bản đồ**. Bug2 vẫn bảo đảm tới đích nếu có đường, và **báo được** khi không có đường. Ít thuật toán né vật nào hứa được cả hai điều đó.

## 16.1.2. Hình dung {#hinh-dung}

Căng một sợi dây từ chỗ xuất phát tới đích (đường m). Đi dọc dây. Đụng tường thì đặt tay lên tường mà đi men theo, cho tới khi gặp lại sợi dây ở chỗ **gần đích hơn** chỗ đã đụng. Buông tay, đi tiếp dọc dây.

## 16.1.3. Giải phẫu {#giai-phau}

```mermaid
flowchart TB
    A["Đi dọc đường m"] -->|"chạm vật tại H"| B["Men theo tường"]
    A -->|"tới đích"| OK["Xong"]
    B -->|"gặp đường m, gần đích hơn H"| A
    B -->|"về lại đúng H"| NO["Không có đường tới đích"]
    B -->|"gặp đích"| OK
```

**Vì sao chắc chắn dừng.** Mỗi điểm rời tường gần đích hơn điểm chạm, và đi dọc đường m chỉ làm gần thêm. Vậy khoảng cách tới đích tại các điểm chạm **giảm nghiêm ngặt**: không điểm chạm nào lặp lại. Đường m cắt biên các vật hữu hạn lần, nên số điểm chạm hữu hạn.

**Vì sao báo đúng khi không có đường.** Đi hết một vòng quanh vật mà không gặp chỗ nào tốt hơn thì đường m chỉ cắt biên đó ở phía xa đích hơn, nghĩa là đích nằm trong vùng bị vật bao kín.

**Cận trên của quãng đường.** Gọi \(D\) là khoảng cách thẳng, \(p_i\) là chu vi vật \(i\), \(n_i\) là số lần đường m cắt vật \(i\). Các điểm cắt chia thành cặp vào và ra, mỗi điểm chạm tốn tối đa một vòng \(p_i\):

\[
L\le D+\tfrac12\sum_i n_i\,p_i
\]

Với vật lồi \(n_i=2\), cận là \(D+\sum p_i\). Vật xoắn kiểu mê cung có \(n_i\) lớn, và Bug2 có thể đi quanh cùng một vật nhiều lần.

## 16.1.4. Mã giả và code {#ma-gia-va-code}

```text
loop:
    đi theo đường m tới khi: tới đích -> xong; bị chặn -> H = chỗ này
    lặp: men tường một bước
        nếu trên đường m và gần đích hơn H: thoát ra, đi tiếp đường m
        nếu về đúng H với cùng hướng: trả về "không có đường"
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:bug"
```

## 16.1.5. Ví dụ số {#vi-du-so}

![Bug2 so với đường ngắn nhất](../images/bug2.svg)

Trên bản đồ hình trên, đường ngắn nhất dài 79 bước. Bug2 tay trái đi 109, tay phải đi 99 bước. Nhốt đích vào phòng kín thì Bug2 báo "không tới được" sau 159 bước.

300 bản đồ ngẫu nhiên có đường đi: tới đích **300/300**. Dài hơn đường ngắn nhất: trung vị 1.19 lần, 5 % tệ nhất từ 1.99 lần, tệ nhất 2.44 lần.

## 16.1.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Đi vòng quanh vật mãi | Rời tường ở điểm **xa hơn** điểm chạm | So khoảng cách với điểm chạm, không chỉ "có nằm trên đường m" |
| Trên xe thật không gặp lại đường m | Odometry trôi, đường m trôi theo | Dùng dải rộng vài cm quanh đường m, và chỉ dùng Bug2 cho quãng ngắn |
| Báo "không có đường" oan | So chỗ hiện tại với \(H\) mà quên so hướng đi | Chỉ kết luận khi lặp lại cả vị trí lẫn hướng |

## 16.1.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Robot không biết trước nên rẽ trái hay phải. Có cách nào luôn chọn đúng không?</summary>

Không, nếu không có bản đồ hay nhìn xa. Với mọi quy tắc cố định, người ta dựng được một bức tường làm quy tắc đó chọn sai bên. Có LiDAR nhìn xa thì chọn được bên khép góc nhỏ hơn; đó là ý của Tangent Bug.
</details>

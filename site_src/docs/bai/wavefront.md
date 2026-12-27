# 11.2. BFS và wavefront

## 11.2.1. Tại sao cần {#tai-sao-can}

Có bản đồ lưới và một đích. Từ **mọi** ô, đi hướng nào thì về đích ngắn nhất? Đây là câu hỏi đầu tiên của robot hút bụi khi về sạc, và là phần lõi của khám phá ([bài 18.1](frontier.md)), phủ sàn ([bài 18.2](phu-san.md)) và heuristic của Hybrid A\*.

## 11.2.2. Hình dung {#hinh-dung}

Thả một viên đá xuống ao ngay tại đích. Sóng lan ra, mỗi giây một ô, vòng qua vật cản. Số giây sóng tới một ô chính là khoảng cách từ ô đó về đích. Muốn về đích: cứ đi ngược sóng.

## 11.2.3. Giải phẫu {#giai-phau}

Hàng đợi **vào trước ra trước** (FIFO). Lấy một ô ra, đánh số mọi ô kề chưa đánh số bằng \(d+1\), rồi cho chúng vào cuối hàng.

**Mệnh đề.** Mỗi ô được đánh số đúng bằng khoảng cách ngắn nhất, ngay lần đầu.

Chứng minh: ta chỉ ra rằng hàng đợi lúc nào cũng gồm các ô mức \(d\) rồi tới các ô mức \(d+1\), không có gì khác. Lúc đầu đúng (chỉ có đích, mức 0). Mỗi bước lấy một ô mức \(d\) ở đầu và thêm các ô mức \(d+1\) vào cuối, nên cấu trúc giữ nguyên. Vậy các ô ra khỏi hàng theo thứ tự mức không giảm. Giả sử ô \(v\) có khoảng cách thật \(k\); ô đứng trước nó trên đường ngắn nhất có khoảng cách \(k-1\), được đánh số đúng (quy nạp) và ra khỏi hàng trước mọi ô mức \(k\). Lúc đó \(v\) nhận số \(k\), nếu chưa có. Nó cũng không thể nhận số nhỏ hơn, vì mỗi số ứng với một đường đi thật. \(\square\)

Dijkstra cần heap vì giá các cạnh khác nhau. Ở đây mọi cạnh giá 1, nên FIFO đã tự sắp thứ tự: \(O(V)\) thay vì \(O(V\log V)\).

## 11.2.4. Mã giả và code {#ma-gia-va-code}

```text
dist[đích] <- 0;  hàng đợi <- [đích]
while hàng đợi còn:
    u <- lấy ở đầu
    for v kề u, trống, chưa đánh số:
        dist[v] <- dist[u] + 1;  thêm v vào cuối
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:bfs"
```

## 11.2.5. Ví dụ số {#vi-du-so}

Lưới 4×5, ba ô vật cản, đích ở góc dưới phải:

```text
 7  6  5  4  3
 6 ## ## ##  2
 5  4  3  2  1
 4  3  2  1  0
```

Đứng ở góc trên trái (7), đi xuống 6, 5, 4 rồi sang phải, hoặc sang phải 6, 5, 4, 3 rồi xuống. Hai đường đều dài 7.

Trên căn hộ ba phòng 60×80 ô: 4360 ô trống, mỗi ô vào hàng đợi đúng một lần. Dijkstra cho đúng trường số đó nhưng tốn 8720 thao tác heap, mỗi thao tác lại mất \(\log\) thời gian.

## 11.2.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Đường cọ sát tường | BFS chỉ đếm bước, không biết "gần tường" | Phình vật cản theo bán kính robot trước ([bài 11.3](bien-doi-khoang-cach.md)) |
| Đường gãy khúc, đi hình bậc thang | Chỉ có 4 hướng | Dùng Theta\* hoặc làm mượt sau |
| Dùng 8 hướng mà coi chéo cũng là 1 bước | Bước chéo dài \(\sqrt2\), giá không còn bằng nhau | Phải chuyển sang Dijkstra |
| Chậm dần rồi hết RAM | Đánh dấu lúc **lấy ra** thay vì lúc **cho vào**, một ô vào hàng nhiều lần | Đánh số ngay khi cho vào |

## 11.2.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Có 10 robot cùng về một trạm sạc. Chạy BFS mấy lần?</summary>

Một lần, xuất phát từ **trạm**. Mỗi robot đọc trường số tại chỗ mình và đi xuống dốc. Nếu chạy từ robot thì phải 10 lần.
</details>

<details markdown="1">
<summary>2. Muốn biết từ mỗi ô tới trạm sạc gần nhất trong 3 trạm thì sao?</summary>

Cho cả ba trạm vào hàng đợi lúc đầu với số 0. Ba sóng cùng lan, gặp nhau ở ranh giới. Vẫn \(O(V)\).
</details>

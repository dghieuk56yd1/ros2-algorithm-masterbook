# 23.1. Theo dõi nhiều vật: Kalman và Hungarian

## 23.1.1. Tại sao cần {#tai-sao-can}

Bộ phát hiện cho "có 6 người ở các vị trí này", mỗi khung hình độc lập. Muốn né người thì phải biết **ai đang đi hướng nào**, tức là nối người ở khung này với đúng người đó ở khung trước, kể cả khi bộ phát hiện sót hoặc thấy nhầm.

## 23.1.2. Hình dung {#hinh-dung}

Trông trẻ ở sân chơi. Bạn đoán mỗi đứa sẽ chạy tới đâu (dự đoán), nhìn lên, rồi ghép từng đứa với chỗ đoán gần nhất. Hai đứa chạy sát nhau thì phải xét **cả nhóm**: ghép cho đứa này kéo theo ghép cho đứa kia.

## 23.1.3. Giải phẫu {#giai-phau}

**Bước 1: dự đoán.** Mỗi vật một bộ lọc Kalman vận tốc không đổi, trạng thái \((x,y,v_x,v_y)\), nhiễu quá trình là gia tốc ngẫu nhiên.

**Bước 2: cổng.** Khoảng cách Mahalanobis \(d^2=\mathbf e^\top\mathbf S^{-1}\mathbf e\) theo phân phối \(\chi^2\) hai bậc tự do. Chỉ xét cặp có \(d^2<13.8\) (giữ 99.9 % các cặp đúng).

**Bước 3: giá ghép.** Dùng \(-2\ln\) của xác suất, không chỉ \(d^2\):

\[
c_{ij}=d_{ij}^2+\ln\det\mathbf S_i
\]

Bỏ số hạng \(\ln\det\) thì vật mất dấu lâu, có \(\mathbf S\) khổng lồ, sẽ cho \(d^2\) nhỏ với mọi điểm và **cướp** điểm của vật khác.

**Bước 4: ghép tối ưu (Hungarian).** Tìm cách ghép một đối một có tổng giá nhỏ nhất. Ý chính là **giá đối ngẫu**: gán mỗi hàng giá \(u_i\), mỗi cột giá \(v_j\) sao cho \(u_i+v_j\le c_{ij}\). Với mọi cách ghép \(\pi\):

\[
\sum_i c_{i\pi(i)}\ \ge\ \sum_i u_i+\sum_j v_j
\]

(các cột thừa có \(v_j\le0\)). Vế phải không phụ thuộc \(\pi\). Vậy nếu tìm được một cách ghép chỉ dùng các ô **khít** \(c_{ij}=u_i+v_j\) thì nó tối ưu. Thuật toán thêm từng hàng; mỗi lần tìm đường đổi chỗ ngắn nhất qua các ô khít (một Dijkstra trên giá rút gọn), chỉnh \(u,v\) vừa đủ để có thêm ô khít. Tổng \(O(n^2m)\), thay vì thử \(n!\) cách.

**Bước 5: vòng đời.** Điểm không ghép được, và ở xa mọi vật đã biết, thì mở vật mới "tạm". Ba lần thấy thì xác nhận. Mất tám khung liên tiếp thì xóa.

## 23.1.4. Mã giả và code {#ma-gia-va-code}

```text
dự đoán mọi vật
C <- giá trong cổng;  thêm cột "không ghép" cho mỗi vật
ghép <- HUNGARIAN(C)
cập nhật vật được ghép;  đếm mất dấu;  mở vật mới;  xóa vật cũ
```

=== "Hungarian"

    ```python title="docs/scripts/intermediate_algorithms.py"
    --8<-- "docs/scripts/intermediate_algorithms.py:hungarian"
    ```

=== "Bộ theo dõi"

    ```python title="docs/scripts/intermediate_algorithms.py"
    --8<-- "docs/scripts/intermediate_algorithms.py:track"
    ```

## 23.1.5. Ví dụ số {#vi-du-so}

**Vì sao không chọn tham lam.** Giá \(\begin{bmatrix}1.0&2.0\\1.1&9.0\end{bmatrix}\). Tham lam lấy ô rẻ nhất 1.0 trước, buộc vật 2 nhận 9.0: tổng **10.0**. Hungarian: \(2.0+1.1=\) **3.1**.

**Sảnh 6×6 m**, đo 10 Hz, nhiễu 5 cm, sót 10 %, trung bình 0.5 điểm giả mỗi khung, 20 lần × 20 s:

| Số người | Ghép | Đổi nhầm danh tính | Có theo dõi | Vật ma mỗi khung |
| --- | --- | --- | --- | --- |
| 4 | tham lam | 6.8 | 96.9 % | 0.13 |
| 4 | Hungarian | **5.2** | 96.9 % | 0.13 |
| 8 | tham lam | 14.8 | 97.3 % | 0.17 |
| 8 | Hungarian | **12.1** | 97.5 % | 0.16 |
| 12 | tham lam | 26.8 | 97.2 % | 0.28 |
| 12 | Hungarian | **21.6** | 97.3 % | 0.27 |

Hungarian bớt khoảng 20 % số lần nhầm. Phần còn lại không phải lỗi ghép: người trong mô phỏng đi **xuyên** qua nhau, và lúc trùng chỗ thì chỉ dựa vào vị trí không phân biệt được. Muốn hơn nữa phải thêm đặc điểm hình ảnh, hoặc giữ nhiều giả thuyết (MHT).

## 23.1.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Mỗi người có hai vật chồng nhau | Điểm đo lệch ra ngoài cổng, mở vật mới ngay cạnh | Không mở vật mới gần vật đã có (như code) |
| Đổi danh tính khi người quay gấp | Mô hình vận tốc không đổi, nhiễu gia tốc quá nhỏ | Tăng \(q\), hoặc IMM: chạy song song hai mô hình |
| Robot quay thì mọi người "bay" | Theo dõi trong khung của robot | Đổi điểm sang `odom` trước khi lọc |
| Chậm khi có hàng trăm điểm | Ma trận giá đầy đủ | Chia thành các nhóm không chung cổng, giải từng nhóm |

## 23.1.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao phải thêm cột "không ghép"?</summary>

Không có nó, Hungarian **buộc** mỗi vật nhận một điểm, kể cả điểm giả ở góc sân. Cột ảo với giá cố định nói rằng: ghép tệ hơn mức này thì thà bỏ trống.
</details>

<details markdown="1">
<summary>2. Cổng 13.8, S = 0.0125 I (m²). Cổng rộng bao nhiêu mét?</summary>

\(\sqrt{13.8\cdot0.0125}=0.415\) m. Người đi 1.3 m/s đo 10 Hz mỗi khung dời 0.13 m, nên lọt cổng thoải mái dù chưa biết vận tốc.
</details>

# 11.3. Biến đổi khoảng cách

## 11.3.1. Tại sao cần {#tai-sao-can}

Với mỗi ô trống, tường gần nhất cách bao xa? Costmap cần nó để phình vật cản, AMCL cần nó để chấm điểm tia LiDAR, trường thế cần nó để đẩy robot ra. Bản đồ 4000×4000 có 16 triệu ô: duyệt từng cặp ô và vật cản là không thể.

## 11.3.2. Hình dung {#hinh-dung}

Ở mỗi vật cản, dựng một cái bát hình parabol. Nhìn từ dưới lên, bạn chỉ thấy phần thấp nhất của tất cả các bát chồng lên nhau. Độ cao phần thấp nhất đó, lấy căn, là khoảng cách tới vật gần nhất.

## 11.3.3. Giải phẫu {#giai-phau}

**Bước 1: tách hai chiều.** Bình phương khoảng cách tách được thành hàng và cột:

\[
D(x,y)=\min_{x'}\Big[(x-x')^2+\underbrace{\min_{y'}\big((y-y')^2+f(x',y')\big)}_{\text{làm trước theo cột}}\Big]
\]

với \(f=0\) ở ô có vật, \(\infty\) ở ô trống. Vậy chỉ cần giải bài một chiều, chạy cho mọi cột rồi mọi hàng.

**Bước 2: bài một chiều.** \(d(q)=\min_p\big[(q-p)^2+f(p)\big]\) là **bao dưới** của các parabol cùng độ mở. Hai parabol cùng độ mở cắt nhau đúng **một** lần, tại

\[
s=\frac{(f(q)+q^2)-(f(p)+p^2)}{2(q-p)}
\]

Bên trái \(s\), parabol \(p\) thấp hơn; bên phải, parabol \(q\) thấp hơn.

**Bước 3: quét trái sang phải với một ngăn xếp.** Thêm parabol \(q\). Nếu giao điểm với parabol trên đỉnh ngăn xếp nằm bên trái đoạn mà nó đang chiếm, thì nó bị che hoàn toàn: bỏ đi, xét cái kế. Mỗi parabol vào và ra ngăn xếp nhiều nhất một lần, nên cả hàng tốn \(O(n)\).

Tổng cộng \(O(N)\) cho \(N\) ô, **chính xác**, không phụ thuộc số vật cản.

## 11.3.4. Mã giả và code {#ma-gia-va-code}

```text
for mỗi cột: cột <- EDT_1D(cột)
for mỗi hàng: hàng <- EDT_1D(hàng)
trả về căn bậc hai
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:edt"
```

## 11.3.5. Ví dụ số {#vi-du-so}

**Một chiều**, \(f=[\infty,0,\infty,\infty,\infty,4,\infty]\). Hai parabol, đỉnh ở 1 (cao 0) và ở 5 (cao 4). Giao điểm \(s=\frac{(4+25)-(0+1)}{2\cdot4}=3.5\). Ô 0 đến 3 dùng parabol thứ nhất, ô 4 đến 6 dùng cái thứ hai:

\[
d=[1,\;0,\;1,\;4,\;5,\;4,\;5]
\]

**Ba phòng 60×80**: khớp với duyệt hết mọi cặp, sai khác 0. Thăm 9600 ô, so với 2 112 000 cặp.

**Vì sao không dùng luôn BFS?** Sóng lan 8 hướng đo dư tới **8.2 %**, sóng 4 hướng dư tới **41.4 %** (theo đường chéo). Phình 0.30 m bằng sóng 4 hướng thì ở góc chéo chỉ được 0.21 m.

## 11.3.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Kết quả `nan` | Trừ \(\infty-\infty\) | Bỏ qua ô \(f=\infty\) khi dựng ngăn xếp, như code trên |
| Khoảng cách lệch nửa ô | Đo từ **tâm** ô vật cản, mép vật gần hơn | Trừ nửa ô nếu cần an toàn |
| Cập nhật cả bản đồ mỗi lần có một vật mới | Thuật toán này tính lại từ đầu | Chỉ tính trong cửa sổ cục bộ, hoặc dùng bản cập nhật dần (dynamic EDT) |

## 11.3.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Muốn biết thêm vật nào là gần nhất, không chỉ khoảng cách, thì sửa gì?</summary>

Trả về luôn chỉ số `v[k]` của parabol đang dùng. Sau lượt cột có hàng \(y'\), sau lượt hàng có cột \(x'\): đó là ô vật gần nhất. Kết quả này chính là sơ đồ Voronoi của vật cản.
</details>

# 18.2. Phủ kín mặt sàn

## 18.2.1. Tại sao cần {#tai-sao-can}

Hút bụi, lau nhà, cắt cỏ, dò mìn: không phải "đi từ A tới B" mà "đi qua **mọi** chỗ". Bộ tìm đường thường không trả lời được câu này.

## 18.2.2. Hình dung {#hinh-dung}

*Boustrophedon* là tiếng Hy Lạp, "như con bò cày": đi hết luống, quay đầu, về luống kế. Phòng hình chữ nhật thì dễ. Phòng có vật cản thì **cắt** thành nhiều mảnh, mảnh nào cũng cày được một mạch, rồi tìm thứ tự ghé các mảnh.

## 18.2.3. Giải phẫu {#giai-phau}

**Bước 1: thu nhỏ không gian.** Phình vật cản theo nửa bề rộng chổi. Tâm robot chỉ được đứng ở phần còn lại, và từ mép phần đó, chổi vừa chạm tường.

**Bước 2: cắt bằng đường quét.** Kéo một đường thẳng đứng từ trái sang phải. Tại mỗi cột, phần trống là vài khoảng rời nhau. Chừng nào các khoảng nối tiếp **một đối một** với cột trước thì mảnh cũ còn tiếp tục. Khoảng bị tách (gặp mép trái của vật), nhập (gặp mép phải) hoặc nhảy bậc (gặp cửa) thì đóng mảnh cũ, mở mảnh mới.

```mermaid
flowchart LR
    A["Mảnh 1<br/>một khoảng"] -->|"gặp vật: tách"| B["Mảnh 2<br/>trên vật"]
    A --> C["Mảnh 3<br/>dưới vật"]
    B -->|"hết vật: nhập"| D["Mảnh 4"]
    C --> D
```

**Vì sao phủ kín.** Mọi ô trống nằm trong đúng một khoảng của đúng một cột, nên thuộc đúng một mảnh. Trong một mảnh, các luống cách nhau đúng một bề rộng chổi và kéo hết khoảng. Vậy không sót.

**Bước 3: thứ tự ghé.** Đây là bài người bán hàng (TSP), NP-khó. Với vài mảnh, chọn tham lam "mảnh có góc vào gần nhất", thử cả bốn góc, là đủ dùng.

**Cận dưới** của quãng đường: diện tích chia bề rộng chổi. Không cách nào ngắn hơn được.

## 18.2.4. Mã giả và code {#ma-gia-va-code}

```text
mảnh <- quét cột, tách tại chỗ khoảng trống tách / nhập / nhảy bậc
while còn mảnh:
    chọn mảnh và góc vào gần nhất (theo wavefront)
    đi tới đó, cày từng luống
```

```python title="docs/scripts/intermediate_algorithms.py"
--8<-- "docs/scripts/intermediate_algorithms.py:cover"
```

## 18.2.5. Ví dụ số {#vi-du-so}

**Cắt bằng tay**: lưới 5×7, một thanh ngang ở hàng 2, cột 2 đến 4. Bốn mảnh: cột 0–1 cả chiều cao; cột 2–4 phía dưới thanh; cột 2–4 phía trên thanh; cột 5–6 cả chiều cao. Đúng sơ đồ trên.

**Căn hộ ba phòng 4×3 m**, chổi 25 cm, có một cột nhà: 8 mảnh.

![Boustrophedon so với nảy ngẫu nhiên](../images/cover.svg)

| Cách đi | Quãng đường | Phủ |
| --- | --- | --- |
| Cận dưới (diện tích / bề rộng) | 43.6 m | 100 % |
| **Boustrophedon** | **60.8 m** | **100 %**, 33 % sàn đi qua hơn một lần |
| Nảy ngẫu nhiên | 60.8 m | 34 % (tệ nhất 27 %) |
| Nảy ngẫu nhiên, gấp 4 | 243 m | 62 % (tệ nhất 35 %) |
| Nảy ngẫu nhiên, gấp 8 | 486 m | 81 % (tệ nhất 61 %) |

Nảy ngẫu nhiên thua vì cửa hẹp: có lần nó không ra khỏi phòng đầu tiên. Đổi lại, nó không cần bản đồ hay định vị.

**Trên ROS 2**: [`opennav_coverage`](https://github.com/open-navigation/opennav_coverage) là task server phủ kín cho Nav2, dựng trên thư viện Fields2Cover, có nhánh cho Humble.

## 18.2.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Còn vệt sót giữa hai luống | Bám đường lệch vài cm, luống cách nhau đúng bề rộng chổi | Cho chồng 10–20 %; cận dưới tăng theo tỉ lệ đó |
| Quá nhiều mảnh vụn | Tường trên bản đồ SLAM răng cưa | Làm mượt bản đồ, cho phép nhảy bậc vài ô (`jump`) |
| Tốn thời gian quay đầu | Luống ngắn | Xoay hướng quét theo cạnh dài nhất của phòng |
| Lệch dần, luống sau đè luống trước | Trôi odometry | Bám đường bằng vị trí trong `map`, không phải `odom` |

## 18.2.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Phòng trống 4×3 m, chổi 0.25 m. Quét theo cạnh nào lợi hơn?</summary>

Theo cạnh dài: 12 luống, 11 lần quay đầu. Theo cạnh ngắn: 16 luống, 15 lần. Tổng chiều dài gần như nhau, nên chọn cách ít quay đầu hơn: luống song song cạnh **dài**.
</details>

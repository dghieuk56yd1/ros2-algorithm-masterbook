# 18.1. Khám phá theo biên giới

## 18.1.1. Tại sao cần {#tai-sao-can}

SLAM vẽ bản đồ khi có người lái. Muốn robot **tự** vẽ thì nó phải tự trả lời: đi đâu tiếp theo để thấy chỗ mới?

## 18.1.2. Hình dung {#hinh-dung}

Bản đồ có ba màu: trắng (trống), đen (tường), xám (chưa biết). Chỗ trắng chạm xám là **biên giới**: đứng ở đó là nhìn được sang vùng chưa biết. Cứ tới biên giới, nhìn, rồi tới biên giới khác. Hết biên giới tới được là xong.

## 18.1.3. Giải phẫu {#giai-phau}

**Định nghĩa.** Ô biên giới là ô trống có ít nhất một ô kề chưa biết. Gom các ô biên giới liền nhau thành nhóm; bỏ nhóm nhỏ hơn bề rộng robot (robot chui không lọt).

**Vì sao chắc chắn xong.** Giả sử còn một ô trống **tới được** mà chưa thấy. Lấy đường đi từ chỗ robot tới ô đó: đầu đường đã biết, cuối đường chưa biết, nên phải có hai ô liền nhau, một đã biết là trống, một chưa biết. Ô trước chính là ô biên giới. Vậy hết biên giới nghĩa là đã thấy hết. Mỗi lần tới một biên giới thì thấy thêm ít nhất một ô, bản đồ hữu hạn, nên quá trình dừng. \(\square\)

**Chọn biên giới nào.** Ba quy tắc thường gặp: gần nhất; lớn nhất; hoặc cân cả hai

\[
g=d(\text{tới biên giới})-\lambda\cdot\text{kích thước}
\]

Khoảng cách \(d\) là khoảng cách **đi được**, lấy từ wavefront. Dùng khoảng cách chim bay thì robot sẽ chọn biên giới ngay sau bức tường.

## 18.1.4. Mã giả và code {#ma-gia-va-code}

```text
loop:
    cập nhật bản đồ từ LiDAR
    F <- các nhóm ô trống kề ô chưa biết, đủ lớn, tới được
    F rỗng: xong
    đi về phía nhóm có điểm tốt nhất, tối đa 0.5 m rồi nhìn lại
```

```python title="docs/scripts/intermediate_algorithms.py"
--8<-- "docs/scripts/intermediate_algorithms.py:frontier"
```

## 18.1.5. Ví dụ số {#vi-du-so}

Hành lang với sáu phòng (4.5×3 m), LiDAR tầm 1 m, sáu điểm xuất phát:

![Biên giới lúc khám phá dở và khi xong](../images/frontier.svg)

| Quy tắc | Tới khi xong (m) | Dao động giữa các lần | Tới 90 % (m) |
| --- | --- | --- | --- |
| **Gần nhất** | **20.4** | 19.2–22.9 | 18.6 |
| Lớn nhất | 34.1 | 16.5–51.0 | 15.2 |
| Cân cả hai | 22.3 | 18.0–26.9 | **14.9** |

"Lớn nhất" thấy nhanh lúc đầu nhưng chạy qua chạy lại để vét các mẩu còn sót. Pin có hạn và chỉ cần bản đồ gần đủ thì chọn "cân cả hai"; cần đủ hẳn thì chọn "gần nhất".

**Trên ROS 2**: [`m-explore-ros2`](https://github.com/robo-friends/m-explore-ros2) (`explore_lite`) là bản port cho Humble, chạy cùng Nav2 và SLAM Toolbox. Không có gói apt, phải build từ nguồn.

## 18.1.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Đi mãi tới một biên giới rồi quay lại | Biên giới nằm trong vùng phình, Nav2 không cho tới | Ghi danh sách đen sau vài lần thất bại |
| Không bao giờ xong | Tia LiDAR lọt qua kính hoặc cửa sổ tạo biên giới ngoài nhà | Giới hạn vùng khám phá bằng một đa giác |
| Bản đồ méo ở đoạn cuối | Khám phá chỉ thích chỗ mới, SLAM lại cần **quay về** chỗ cũ để đóng vòng | Thỉnh thoảng ghé lại điểm đầu, xem [bài 14.5](dong-vong.md) |

## 18.1.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Hai robot cùng khám phá, cùng dùng "gần nhất" và chung bản đồ. Chuyện gì xảy ra?</summary>

Chúng chọn cùng một biên giới và đi cùng nhau. Cần chia việc: mỗi robot một biên giới, tổng quãng đường nhỏ nhất. Đó là bài ghép cặp, giải bằng [Hungarian](theo-doi-vat.md).
</details>

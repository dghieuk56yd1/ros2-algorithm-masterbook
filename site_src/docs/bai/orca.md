# 23.3. ORCA: né nhau không cần trung tâm

## 23.3.1. Tại sao cần {#tai-sao-can}

CBS cần một máy biết hết và mọi robot nghe lời. Robot của hai hãng khác nhau gặp nhau ở hành lang thì không có trung tâm nào. ORCA cho mỗi robot tự né, chỉ cần **thấy** vị trí và vận tốc của robot khác, và không lắc qua lắc lại.

## 23.3.2. Hình dung {#hinh-dung}

Hai người đi ngược chiều cùng né sang một bên, đụng nhau, rồi cùng né sang bên kia. Lý do là ai cũng tưởng mình phải né **hết**. ORCA thỏa thuận ngầm: mỗi người chịu đúng **một nửa**, về đúng phía của mình.

## 23.3.3. Giải phẫu {#giai-phau}

**Bước 1: vật cản vận tốc.** Robot \(A,B\), vị trí tương đối \(\mathbf p=\mathbf p_B-\mathbf p_A\), tổng bán kính \(R\). Vận tốc tương đối \(\mathbf v=\mathbf v_A-\mathbf v_B\) gây va chạm trong \(\tau\) giây nếu có \(t\le\tau\) để \(\lVert\mathbf p-\mathbf vt\rVert<R\). Tập các \(\mathbf v\) đó là hình nón có đỉnh ở gốc, tiếp xúc hình tròn tâm \(\mathbf p\), và bị **cắt cụt** bởi hình tròn tâm \(\mathbf p/\tau\) bán kính \(R/\tau\).

**Bước 2: thay đổi nhỏ nhất.** Gọi \(\mathbf u\) là vector ngắn nhất đưa \(\mathbf v\) ra tới biên, \(\mathbf n\) là pháp tuyến ngoài tại đó. Điểm biên gần nhất nằm trên hình tròn cụt hoặc trên một trong hai cạnh nón; dấu của \(\mathbf w\cdot\mathbf p\) và \(\det(\mathbf p,\mathbf w)\) với \(\mathbf w=\mathbf v-\mathbf p/\tau\) cho biết trường hợp nào.

**Bước 3: chia đôi.** Vận tốc cho phép của \(A\) là nửa mặt phẳng

\[
ORCA_A=\left\{\mathbf v:\left(\mathbf v-(\mathbf v_A+\tfrac12\mathbf u)\right)\cdot\mathbf n\ge0\right\}
\]

\(B\) làm y hệt với \(-\mathbf u\). **Vì sao an toàn**: cộng hai bất đẳng thức, vận tốc tương đối mới thỏa \((\mathbf v'-\mathbf v-\mathbf u)\cdot\mathbf n\ge0\), tức nằm ngoài tiếp tuyến của tập va chạm. Hình nón cụt là tập **lồi**, nên nó nằm trọn phía bên kia tiếp tuyến: không va chạm trong \(\tau\) giây.

**Bước 4: chọn vận tốc.** Mỗi láng giềng cho một nửa mặt phẳng. Tìm điểm gần vận tốc mong muốn nhất trong giao của chúng và hình tròn \(\lVert\mathbf v\rVert\le v_{max}\). Bài toán hai chiều, giải tăng dần từng đường: \(O(n)\) kỳ vọng. Giao rỗng (đông quá) thì tìm vận tốc **vi phạm ít nhất**.

## 23.3.4. Mã giả và code {#ma-gia-va-code}

```text
mỗi robot, mỗi chu kỳ:
    for mỗi láng giềng: thêm nửa mặt phẳng ORCA
    v <- điểm gần v_mong_muốn nhất thỏa mọi nửa mặt phẳng
    vô nghiệm: v <- điểm vi phạm ít nhất
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:orca"
```

## 23.3.5. Ví dụ số {#vi-du-so}

\(n\) robot bán kính 0.2 m đứng trên vòng tròn 2.5 m, ai cũng sang chỗ đối diện, 0.5 m/s (đi thẳng hết 10 s). Không né thì 10 robot chồng lên nhau, khe hở −398 mm.

![Mười robot đổi chỗ trên vòng tròn](../images/orca.svg)

| Robot | Nhắm thẳng đích | Lệch phải 10° |
| --- | --- | --- |
| 2 | 10.5 s | 10.2 s |
| 6 | **kẹt** sau 60 s | 10.4 s |
| 10 | **kẹt** sau 60 s | 10.9 s |
| 16 | 19.1 s, chồng 1.4 mm | 15.6 s, chồng 0.6 mm |

Hai bài học. Một: ORCA hứa **không va**, không hứa **tới nơi**. Đối xứng hoàn hảo thì ai cũng nhường, và không ai đi. Một quy ước nhỏ "đi bên phải" phá được. Hai: 16 robot thì có lúc vô nghiệm, chồng nhau dưới 2 mm; thực tế cộng thêm vài cm vào bán kính.

Tầm nhìn \(\tau\): 0.5, 1, 3 s cho 11.7, 11.4, 10.9 s. Nhưng \(\tau=8\) s thì kẹt lại: nhìn xa quá, robot ở đâu cũng thành vật cản.

## 23.3.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Va khi gặp người | Người không chịu nửa phần của họ | Với vật không hợp tác, lấy trọn \(\mathbf u\) thay vì \(\mathbf u/2\) |
| Xe vi sai không làm theo được | ORCA cho vận tốc theo mọi hướng | Điều khiển một điểm trước trục ([bài 22.5](cbf.md)), cộng khoảng cách đó vào bán kính |
| Rung khi vận tốc đo được bị nhiễu | \(\mathbf v_B\) lấy bằng đạo hàm vị trí | Lấy từ bộ theo dõi Kalman ([bài 23.1](theo-doi-vat.md)) |

## 23.3.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. A và B đối đầu, mỗi robot 0.5 m/s, cách nhau 3 m, R = 0.4 m, τ = 2 s. Có ràng buộc không?</summary>

Vận tốc tương đối 1 m/s, sau 2 s còn cách tâm 1 m, lớn hơn 0.4: chưa va trong \(\tau\). \(\mathbf v\) nằm ngoài nón cụt, \(\mathbf u\) hướng **vào** trong, tức nửa mặt phẳng vẫn chứa vận tốc hiện tại. Robot cứ đi, tới khi cách nhau \(0.4+2\cdot1=2.4\) m mới bắt đầu né.
</details>

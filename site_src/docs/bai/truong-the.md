# 16.2. Trường thế nhân tạo

## 16.2.1. Tại sao cần {#tai-sao-can}

Đây là cách né vật ngắn nhất viết ra được: cộng vài vector là có lệnh vận tốc. Nó cũng là ví dụ rõ nhất của một căn bệnh gặp lại suốt phần sau: **cực tiểu địa phương**.

## 16.2.2. Hình dung {#hinh-dung}

Đích là đáy của một cái phễu, vật cản là những quả đồi. Thả viên bi (robot), nó lăn về đích và tự vòng qua đồi. Trừ khi nó rơi vào một cái hố nhỏ giữa hai quả đồi.

## 16.2.3. Giải phẫu {#giai-phau}

Thế hút và thế đẩy (Khatib), với \(\rho\) là khoảng hở tới vật:

\[
U_{att}=\tfrac12k\lVert\mathbf q-\mathbf q_g\rVert^2,\qquad
U_{rep}=\begin{cases}\tfrac12\eta\left(\frac1\rho-\frac1{\rho_0}\right)^2&\rho<\rho_0\\0&\rho\ge\rho_0\end{cases}
\]

Lực là âm gradient. Vì \(\nabla\rho=\mathbf n\) (vector đơn vị chỉ ra xa vật):

\[
\mathbf F_{att}=k(\mathbf q_g-\mathbf q),\qquad
\mathbf F_{rep}=\eta\left(\frac1\rho-\frac1{\rho_0}\right)\frac1{\rho^2}\,\mathbf n
\]

Khi \(\rho\to0\), lực đẩy tiến tới vô cùng, nên về lý thuyết robot không chạm được vật.

**Vì sao chắc chắn có chỗ kẹt.** Đặt vật nằm giữa robot và đích. Trên đường thẳng nối chúng, lực hút chỉ về phía trước, lực đẩy chỉ về phía sau. Xa vật thì hút thắng, sát vật thì đẩy thắng; hai hàm liên tục nên ở giữa phải có điểm **cân bằng**. Với một vật tròn đó là điểm yên ngựa, lệch một chút là thoát. Với vật lõm (chữ U) hoặc hai vật gần nhau thì đó là hố thật.

Không phải do chỉnh hệ số chưa khéo: chỉnh \(\eta,\rho_0\) chỉ dời chỗ kẹt đi. Muốn hết hẳn phải dùng thông tin **toàn cục**, ví dụ lấy trường số wavefront ([bài 11.2](wavefront.md)) làm thế hút: nó không có cực tiểu nào ngoài đích.

## 16.2.4. Mã giả và code {#ma-gia-va-code}

```text
F <- hút về đích (chặn độ lớn) + tổng lực đẩy của các vật gần hơn rho0
v <- F, chặn ở v_max
```

```python title="docs/scripts/basic_algorithms.py"
--8<-- "docs/scripts/basic_algorithms.py:apf"
```

## 16.2.5. Ví dụ số {#vi-du-so}

Lực hút chặn ở 1, \(\eta=0.02\), \(\rho_0=0.6\) m. Vật ngay phía trước: giải \(0.02\left(\frac1\rho-\frac1{0.6}\right)\frac1{\rho^2}=1\) được \(\rho=0.231\) m. Robot dừng lại ở đó, cách vật 23 cm.

100 bãi cọc ngẫu nhiên, khe nào cũng rộng hơn robot ít nhất 24 cm:

| \(\rho_0\) (m) | Tới đích | Kẹt | Chạm | Quãng đường trung vị khi tới đích (m) |
| --- | --- | --- | --- | --- |
| 0.6 | 40 | 60 | 0 | 5.91 |
| 0.3 | 56 | 44 | 0 | 5.95 |
| 0.15 | 99 | 1 | 0 | 6.65 |

Thu nhỏ tầm đẩy thì ít kẹt hơn vì các lực đẩy ít chồng lên nhau. Giá phải trả: robot tới sát vật mới phản ứng, đường zic-zac và dài hơn (một phần vì nay tính cả những bãi khó mà \(\rho_0=0.6\) bó tay). Với quán tính và độ trễ của xe thật, 15 cm thường là quá muộn. Bẫy chữ U thì mọi bộ số đều kẹt.

## 16.2.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Không vào được đích nằm sát tường | Lực đẩy tại đích khác 0 (lỗi GNRON) | Nhân thế đẩy với \(\lVert\mathbf q-\mathbf q_g\rVert^2\) |
| Lắc ngang trong hành lang hẹp | Hai tường thay nhau đẩy, bước thời gian quá lớn so với độ dốc | Giảm \(\eta\), giảm bước, hoặc lọc lệnh |
| Lao rất nhanh khi ở xa đích | \(\mathbf F_{att}\) tỉ lệ với khoảng cách | Chặn độ lớn lực hút như code trên |

## 16.2.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Thêm nhiễu ngẫu nhiên vào lực có cứu được không?</summary>

Cứu được khi hố **nông** (điểm yên ngựa, khe giữa hai cọc). Hố chữ U sâu 1 m thì gần như không: phải đi lên dốc cả mét chỉ bằng bước ngẫu nhiên. Đáng tin hơn là phát hiện "đứng yên 3 giây mà chưa tới" rồi gọi lại bộ tìm đường toàn cục.
</details>

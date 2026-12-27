# 23.2. CBS: điều phối tối ưu nhiều robot

## 23.2.1. Tại sao cần {#tai-sao-can}

Cách dễ nhất là lập lịch lần lượt: robot trước đi trước, robot sau tránh. Đội 40 xe của repo B làm đúng như vậy ([mục 30.1.2](repo-b-thuat-toan.md#modules)). Nhanh, nhưng có trường hợp **có lời giải mà không tìm ra**. Tìm trên không gian ghép của \(k\) robot thì \(5^k\) hướng mỗi bước, quá đắt. CBS tối ưu mà phần lớn thời gian chỉ tìm cho **một** robot.

## 23.2.2. Hình dung {#hinh-dung}

Cho ai cũng tự chọn đường tốt nhất, như thể chỉ có một mình. Hai người đụng nhau ở cửa lúc 9 giờ. Trưởng nhóm lập hai kế hoạch: kế hoạch A cấm anh thứ nhất ở cửa lúc 9 giờ, kế hoạch B cấm anh thứ hai. Tính lại chỉ cho người bị cấm. Luôn xem tiếp kế hoạch **rẻ nhất**.

## 23.2.3. Giải phẫu {#giai-phau}

**Tầng thấp**: A\* trên (ô, thời gian) cho một robot, tránh các ràng buộc dạng "cấm ở ô này lúc \(t\)" và "cấm đi cạnh này lúc \(t\)".

**Tầng cao**: cây ràng buộc. Mỗi nút gồm tập ràng buộc, đường của mọi robot, và tổng giá. Lấy nút rẻ nhất. Không va chạm thì xong. Robot \(a\) và \(b\) va nhau lúc \(t\) thì sinh hai con: thêm ràng buộc cho \(a\), hoặc cho \(b\).

```mermaid
flowchart TB
    R["Gốc: mỗi robot đường ngắn nhất<br/>giá 12, a và b đụng nhau ở ô 3 lúc t = 3"]
    R -->|"cấm a ở (ô 3, t = 3)"| L["giá 13, còn đụng"]
    R -->|"cấm b ở (ô 3, t = 3)"| Q["giá 13, còn đụng"]
    L --> L1["..."]
    Q --> Q1["giá 15, không đụng: XONG"]
```

**Mệnh đề.** CBS trả về nghiệm tối ưu.

Chứng minh: (i) *Tách không mất nghiệm*. Trong mọi nghiệm hợp lệ, \(a\) và \(b\) không thể cùng ở ô đó lúc \(t\), nên ít nhất một trong hai ràng buộc đúng: nghiệm đó còn nằm trong nhánh con tương ứng. Vậy lúc nào cũng có một nút \(N\) trong hàng đợi cho phép nghiệm tối ưu. (ii) *Giá nút là cận dưới*. Đường trong \(N\) là tốt nhất cho từng robot dưới ít ràng buộc hơn, nên \(\text{giá}(N)\le C^*\). (iii) Nút được lấy ra rẻ nhất, nên khi gặp nút không va chạm, giá của nó \(\le\text{giá}(N)\le C^*\). \(\square\)

**Độ phức tạp** tăng theo hàm mũ của **số va chạm phải gỡ**, không phải của số robot. Kho rộng thì nhanh, hành lang chật thì nổ.

## 23.2.4. Mã giả và code {#ma-gia-va-code}

```text
gốc <- đường ngắn nhất của từng robot
while hàng đợi còn:
    N <- nút rẻ nhất;  v <- va chạm đầu tiên của N
    v rỗng: trả về N
    for robot trong v:  con <- N + ràng buộc cho robot đó, tính lại đường của nó
```

```python title="docs/scripts/advanced_algorithms.py"
--8<-- "docs/scripts/advanced_algorithms.py:cbs"
```

## 23.2.5. Ví dụ số {#vi-du-so}

**Hành lang 7 ô có một hốc ở giữa**, hai robot đổi đầu cho nhau. Đi một mình tốn \(6+6=12\) bước. CBS: **15**, sau 11 nút: một robot chờ một bước, robot kia rẽ vào hốc rồi quay ra, tốn thêm hai. Lập lịch ưu tiên: thứ tự nào cũng **thất bại**, vì robot đi trước không biết nhường.

**Bản đồ 8×8, 20 % vật cản, 30 bản đồ**, CBS dừng ở 3000 nút. So trên các bản đồ cả hai cùng giải được:

| Robot | CBS bỏ cuộc | Ưu tiên thất bại | CBS dài hơn đi một mình | Ưu tiên dài hơn | Số nút: trung vị, lớn nhất |
| --- | --- | --- | --- | --- | --- |
| 4 | 0 | 1 | 2.2 % | 4.6 % | 2, 266 |
| 6 | 1 | 1 | 3.5 % | 8.1 % | 4, 586 |
| 8 | 7 | 4 | 4.1 % | 12.3 % | 29, 2030 |
| 10 | 13 | 7 | 3.7 % | 11.9 % | 58, 1340 |

CBS cho đường tốt hơn hẳn, nhưng 10 robot trong 51 ô trống thì gần một nửa số bản đồ là quá sức. Thực tế dùng bản cận tối ưu có bảo đảm (ECBS), hoặc cửa sổ thời gian ngắn rồi tính lại.

## 23.2.6. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Hai robot xuyên qua nhau | Chỉ kiểm tra cùng ô, quên **đổi chỗ** | Thêm va chạm cạnh |
| Robot tới đích rồi vẫn bị đâm | Coi robot tới đích là biến mất | Robot đứng ở đích mãi; đích chỉ hợp lệ sau ràng buộc cuối cùng trên ô đó |
| Kế hoạch đúng, chạy thật thì va | Robot thật chạy nhanh chậm khác nhau | Giữ **thứ tự** qua mỗi ô thay vì giờ chính xác (action dependency graph) |

## 23.2.7. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Vì sao lập lịch ưu tiên thất bại ở hành lang, kể cả khi đổi thứ tự?</summary>

Robot được ưu tiên đi thẳng 6 bước và **chiếm** từng ô. Robot sau phải vào hốc trước khi bị chặn, nhưng nó cũng cách hốc đúng 3 bước: hai robot tới ô trước hốc cùng lúc. Cần robot đi trước chịu chậm lại, mà lập lịch ưu tiên không bao giờ làm vậy.
</details>

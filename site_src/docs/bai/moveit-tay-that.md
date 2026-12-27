# 20.6. Đưa MoveIt lên tay servo thật

## 20.6.1. Tại sao cần {#tai-sao-can}

Trong RViz, tay gắp 10 trên 10. Bạn cắm servo vào, bấm chạy, tay **quật** sang bên trái và hất đổ cốc nước. Không có gì trong MoveIt sai cả. Chỉ có điều servo số 2 lắp ngược chiều, và chưa ai nói cho phần mềm biết.

Bài này là danh sách những thứ đứng giữa mô phỏng và tay thật: đổi góc thành lệnh servo, cấp điện, võng, và trình tự bật lần đầu sao cho sai cũng không gãy gì.

!!! warning "Phần nào đã chạy, phần nào chưa"
    Các phép đổi góc trong bài có test và đã chạy. **Sách chưa chạy trên tay thật nào.** Những con số ghi "đo trên tay SO-101" lấy từ ghi chép của người khác khi dựng một tay 6 servo STS3215, không phải sách tự đo. Tay của bạn sẽ cho số khác; điều cần mang theo là **cách đo**.

## 20.6.2. Hình dung {#hinh-dung}

URDF và servo nói hai thứ tiếng. URDF nói "khớp 2 ở 0.60 rad". Servo chỉ hiểu "xung rộng 1181 micro giây". Giữa hai bên phải có người phiên dịch, và mỗi khớp cần một cuốn từ điển riêng gồm bốn con số.

```mermaid
flowchart LR
    A["góc trong URDF<br/>0.60 rad"] -->|"− độ lệch<br/>× chiều<br/>× tỉ lệ<br/>+ giữa"| B["lệnh servo<br/>1181 µs"]
    B --> C["servo"]
    C -->|"trọng lượng kéo lệch"| D["góc thật<br/>0.62 rad"]
    D -.->|"chỉ servo bus<br/>báo lại được"| E["/joint_states"]
    B -.->|"servo hobby:<br/>chép lại lệnh"| E
```

Mũi tên nét đứt dưới cùng là điều dễ bị quên nhất: với servo hobby, `/joint_states` **không phải số đo**. Đó là điều bạn mong muốn, được đọc lại cho bạn nghe.

## 20.6.3. Giải phẫu {#giai-phau}

**Hai loại servo.**

| | Servo hobby (MG996R, SG90) | Servo bus (STS3215, Dynamixel) |
| --- | --- | --- |
| Nối dây | mỗi con một dây tín hiệu | tất cả chung một đường dây |
| Lệnh | độ rộng xung, 500 đến 2500 µs | số nguyên, 0 đến 4095 cho một vòng |
| Biết mình đang ở đâu? | không | có: góc, tải, điện áp, nhiệt độ |
| Tỉ lệ | \(2000/\pi=637\) µs mỗi rad | \(4096/2\pi=652\) nấc mỗi rad |
| `open_loop_control` | `true` | `false` |
| Phát hiện kẹt tay | không thể | được, nhờ sai lệch góc |

**Người phiên dịch:**

```cpp title="docs/scripts/my_robot_ws/src/my_arm_tasks/include/my_arm_tasks/arm.hpp"
--8<-- "docs/scripts/my_robot_ws/src/my_arm_tasks/include/my_arm_tasks/arm.hpp:servo"
```

Thử bằng tay với servo giữa ở 1500 µs, lắp ngược chiều, lúc ở giữa thì khớp đang ở 0.10 rad. Muốn khớp tới 0.60 rad:

\[
1500+(-1)\times(0.60-0.10)\times637=1500-318.5=1181.5\ \text{µs}
\]

Đi ngược lại: \(0.10+(-1)\times\dfrac{1181.5-1500}{637}=0.60\) rad. Test `command_and_reading_are_each_others_inverse` kiểm đúng cặp số này. Hai chiều phải là **nghịch đảo** của nhau; viết riêng rẽ hai công thức ở hai nơi thì sớm muộn một bên bị sửa mà bên kia quên.

`std::clamp` ở cuối là hàng rào cuối cùng. MoveIt có lỗi, YAML có lỗi, ai đó gửi 9 rad: servo cũng không bao giờ nhận lệnh vượt `lowest`, `highest`.

**Chỗ đặt nó.** Trong driver ros2_control, y hệt driver bánh xe ở [bài 8.8](ros2-control-xe.md): `write()` gọi `command()`, `read()` gọi `angle()`. Rồi chạy cùng launch cũ, đổi một tham số:

```bash
ros2 launch my_arm_description arm.launch.py hardware:=my_arm_hardware/ServoBus
```

`my_arm_hardware` là package **bạn viết** cho loại servo của mình. Khung sườn: chép `wheel_system.cpp`, đổi `velocity` thành `position`, và thêm hai điều chỉ tay máy mới cần:

1. `on_activate()` **đọc góc hiện tại, lấy nó làm lệnh đầu tiên, rồi mới bật lực**. Làm ngược thứ tự thì tay giật về góc cũ nằm trong thanh ghi.
2. Đọc cả nhóm và ghi cả nhóm trong **một** gói tin (*sync read*, *sync write*). Hỏi lần lượt sáu con servo thì hết gần trọn chu kỳ 10 ms.

## 20.6.4. Làm từng bước {#vi-du-so}

**Bước 1. Điện, trước mọi thứ.** Một con MG996R kẹt có thể kéo hơn 2 A. Sáu con cùng nhấc tay là quá sức cổng USB và chân 5 V của board hàng chục lần.

- Nguồn **riêng** cho servo: 5 đến 6 V, từ 10 A trở lên cho tay 6 servo hobby.
- Nối chung **GND** giữa nguồn servo và board. Quên dây này thì servo run bần bật dù code đúng.
- Tụ 1000 đến 2200 µF sát cụm servo.
- **Công tắc ngắt nguồn servo nằm trong tầm tay.** Ngắt nguồn servo, không ngắt máy tính: máy tính còn sống thì còn log để đọc.

**Bước 2. Tìm chiều, từng khớp một.** Chưa bắt càng, chỉ có trục servo. Với mỗi khớp, gửi lệnh ở giữa, rồi thêm 100 µs. Trục quay về phía nào? So với tờ giấy "số tăng thì tay đi về đâu" bạn đã ghi ở [bài 20.1](tay-may-urdf.md):

| Khớp | URDF: số tăng thì | Servo: xung tăng thì | `direction` |
| --- | --- | --- | --- |
| joint1 | tay quay sang trái | quay sang trái | +1 |
| joint2 | ngả ra trước | ngả ra **sau** | −1 |
| … | … | … | … |

Đừng sửa dấu ở URDF cho "khớp" với servo. URDF tả hình học; chiều lắp servo là chuyện của phần cứng.

**Bước 3. Tìm độ lệch.** Servo ở lệnh giữa thì càng hiếm khi nằm đúng góc 0: răng trục chỉ cho lắp ở từng nấc (25 răng, mỗi nấc 14.4°). Dựng thước vuông, đọc xem lúc lệnh ở giữa thì khớp thật đang ở góc nào **theo cách đo của URDF**. Đó là `offset`.

**Bước 4. Kiểm bằng thước ở ba tư thế.** Cho tay tới ba điểm đã tính trước, đo độ cao đầu kẹp:

- cả ba lệch **cùng một lượng**: sai chiều cao đế hoặc chiều dài kẹp;
- lệch **tăng theo tầm với**: sai `offset` của khớp vai. Sai 1° ở vai, với ra 25 cm, là \(0.25\times0.01745=4.4\) mm;
- lệch lung tung: rơ bánh răng hoặc ốc lỏng. Siết ốc trước khi sửa số.

**Bước 5. Võng.** Servo chỉ sinh lực khi **có sai lệch**: muốn giữ cánh tay nặng, nó phải lệch một ít. [Bài 19.7](dong-luc-hoc.md) tính mô-men vai của tay này ở tư thế gắp là 0.29 N·m, và [bài 31.2](repo-c-loi.md) cho thấy vai võng 2° hạ đầu kẹp 7.7 mm. Hai cách bù:

- *Bù theo mô hình.* Lệnh = góc muốn + \(\tau_2(\mathbf q)/k\). Độ cứng \(k\) tìm bằng cách treo một vật nặng đã biết rồi đo góc võng. Ví dụ võng 2° (0.035 rad) dưới 0.29 N·m thì \(k=8.3\) N·m/rad.
- *Bù bằng mắt.* Tới phía trên vật thì dừng, camera nhìn, sửa lần cuối. Cách của [bài 21.4](dieu-khien-theo-anh.md), và là cách duy nhất chữa được cả rơ lẫn võng lẫn sai số lắp.

Ghi chép trên tay SO-101: vai lệch khoảng 2° ở tư thế chờ, đầu kẹp sai 2 đến 5 mm ở tầm 25 đến 35 cm **sau khi** đã hiệu chuẩn kỹ. Với tay loại này, thêm camera ở cổ tay lợi hơn mọi công sức chỉnh khớp.

**Bước 6. Bật lần đầu.** Đúng thứ tự, không nhảy bậc. Bậc nào hỏng thì quay về bậc trước.

- [ ] Chạy đủ mọi thứ với phần cứng giả, 10 vòng gắp không lỗi.
- [ ] Servo bus: **tắt lực**, cầm tay bẻ từng khớp, nhìn `/joint_states`. Đúng tên, đúng chiều, không nhảy số giữa hành trình?
- [ ] Bật lực, **không gửi gì**. Tay đứng yên, không trôi, không kêu rè? Kêu rè là hệ số P trong servo cao quá.
- [ ] Một khớp, 5°, trong 2 giây. Tay kia đặt lên công tắc nguồn.
- [ ] Từng tư thế có tên, tốc độ 10 %, không có gì trên bàn.
- [ ] Gắp một **miếng mút**, tốc độ 10 %.
- [ ] Gắp vật thật, tốc độ 10 %, rồi 20 %, rồi 30 %.

**Bước 7. Lực kẹp.** Servo điều khiển theo vị trí sẽ đẩy tới đúng góc bạn bảo, dù ở giữa là quả trứng. Giới hạn đầu tiên, và chắc nhất, là **đừng bao giờ bảo nó khép nhỏ hơn bề rộng vật trừ khoảng 1.5 mm**. Giới hạn mô-men của servo bus là lớp thứ hai: ghi xong phải **đọc lại**, vì lệnh ghi có thể không ăn mà không báo.

## 20.6.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| Bật lên là tay giật mạnh | Driver bật lực trước khi đọc góc | Đọc, chép làm lệnh, rồi mới bật |
| Board tự khởi động lại đúng lúc tay nhấc | Sụt áp vì chung nguồn | Nguồn riêng, chung GND, thêm tụ |
| Servo run nhẹ khi đứng yên | P cao, hoặc xung lệnh chập chờn vì WiFi | Hạ P; phát xung bằng phần cứng (LEDC), không bằng `delay()` |
| Chạy nhanh thì mượt, chạy **chậm** lại giật từng nấc | Ma sát khô: servo chờ đủ sai lệch rồi mới nhích | Đừng chạy chậm hơn tốc độ nó còn trơn; để khớp vai đứng yên, hạ kẹp bằng khuỷu và cổ tay |
| Luôn dừng thiếu 1 đến 2° khi nhấc lên | Trọng lượng cộng ma sát | Bù võng; thêm lò xo đỡ vai |
| MoveIt báo `GOAL_TOLERANCE_VIOLATED` dù tay trông ổn | Dung sai chặt hơn độ võng | Nới `goal` lên 0.05 rad, và ghi lý do vào file |
| RViz đẹp, tay thật lệch hẳn, không lỗi nào | Servo hobby: `/joint_states` chỉ chép lại lệnh | Không phần mềm nào thấy được. Thước đo hoặc camera |
| Hạ xuống thì nện vào bàn | Độ cao bàn trong cảnh là số đoán | Hạ thật chậm cho kẹp chạm bàn ở ba chỗ, ghi lại độ cao, sửa `furnish()` |

## 20.6.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Servo bus có 4096 nấc mỗi vòng. Ở tầm với 25 cm, một nấc của khớp vai là bao nhiêu mm ở đầu kẹp?</summary>

\(\dfrac{2\pi}{4096}\times250=0.38\) mm. Rất mịn. Nhưng độ mịn không phải độ chính xác: võng 1° ở cùng khớp đó là 4.4 mm, lớn hơn 11 lần. Mua servo mịn hơn không giúp gì cho việc gắp trượt.
</details>

<details markdown="1">
<summary>2. Vì sao thử với miếng mút trước chứ không với khối gỗ?</summary>

Kẹp sai 5 mm vào mút: mút lõm. Kẹp sai 5 mm vào gỗ: gỗ không nhường, nên servo đẩy hết lực, bánh răng nhựa vỡ hoặc dây nguồn nóng. Vật mềm biến một lỗi hỏng máy thành một lỗi nhìn thấy được.
</details>

<details markdown="1">
<summary>3. Bài tập: viết file hiệu chuẩn cho tay của bạn.</summary>

Một file YAML, mỗi khớp sáu số: `middle`, `per_rad`, `direction`, `offset`, `lowest`, `highest`. Driver đọc file này lúc khởi động. **Không gõ số nào vào code.** Thay một con servo thì chỉ sửa một dòng, và lịch sử git cho bạn biết tay đã được hiệu chuẩn mấy lần. Kiểm tra: `angle(command(q))` phải bằng `q` cho mọi khớp, và lệnh ở hai đầu giới hạn trong URDF phải nằm gọn giữa `lowest` và `highest`.
</details>

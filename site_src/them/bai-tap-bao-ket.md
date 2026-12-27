# Làm thêm: dự án nhỏ, rùa săn rùa

Đây là chỗ mọi thứ của chương 3 gặp nhau trong **một** chương trình: topic, service client, parameter, timer, tách logic, test, launch. Tự viết trước, kẹt ở đâu thì mở đúng phần đó.

**Đề.** Trong `turtlesim`, cứ 1.5 giây có một con rùa mới hiện ra ở chỗ ngẫu nhiên. `turtle1` phải chạy tới con gần nhất và "bắt" nó: khi còn cách dưới 0.5 thì gọi service `/kill`. Nhiều nhất 5 con cùng lúc trên sân.

![turtle1 (xanh lá) vừa bắt rùa vừa để lại vết bút](../images/turtle-hunter.png)

**Chia việc trước khi viết.** Kẻ hai cột: cái gì cần ROS, cái gì không.

| Không cần ROS (test được trong 0.02 giây) | Cần ROS |
| --- | --- |
| Con nào gần nhất? | Nghe `/turtle1/pose` |
| Quay trái hay phải, chạy nhanh bao nhiêu? | Phát `/turtle1/cmd_vel` |
| | Gọi `/spawn`, `/kill` |
| | Hai timer: đẻ rùa, và lái |

**Phần 1. Toán.**

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/chase.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/chase.py:chase"
```

Hai dòng đáng dừng lại:

- **`atan2(sin, cos)`**. Rùa nhìn hướng 170°, đích ở hướng −170°. Trừ thẳng được −340°, tức quay gần trọn một vòng về bên phải. Thực ra chỉ cần 20° sang trái. Dòng này đưa mọi góc về khoảng −180° tới 180°. Bạn sẽ gặp lại nó ở mọi chương sau, và quên nó là lỗi số một của người mới.
- **Nhân với \(\cos\) của sai góc**. Nhìn đúng hướng thì \(\cos=1\), chạy hết tốc độ. Lệch 90° thì bằng 0: đứng quay đã. Lệch hơn nữa thì \(\cos\) âm, `max(0, …)` chặn lại để không chạy lùi. Một phép nhân thay cho ba câu `if`.

Tốc độ tỉ lệ với khoảng cách, tốc độ quay tỉ lệ với sai góc: bạn vừa viết hai bộ điều khiển P. Chương 8 sẽ nói vì sao chỉ có P là chưa đủ cho bánh xe thật.

**Phần 2. Node.**

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/turtle_hunter.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/turtle_hunter.py:hunter"
```

Ba chỗ dễ sai, và vì sao code viết như vậy:

| Chỗ | Viết sai thì sao |
| --- | --- |
| Rùa mới chỉ vào danh sách trong `add_done_callback` | Ghi ngay lúc gửi yêu cầu thì `turtle1` đuổi theo con chưa có, và không biết tên nó: tên do server đặt |
| `del self.prey[name]` **trước** `kill` | `kill` trả lời sau vài nhịp. Trong lúc đó timer 20 Hz gọi `kill` thêm mấy lần cho con đã chết |
| Không dùng `spin_until_future_complete` trong callback | Node đứng chờ chính nó, treo mãi ([[viet-service]]) |

**Phần 3. Test.** Test cuối không kiểm một con số, nó kiểm một **lời hứa**: đứng nhìn hướng nào rồi cũng tới nơi.

```bash
pytest test/test_chase.py        # 5 passed in 0.02s
```

**Phần 4. Chạy.**

```text
$ ros2 launch my_robot hunt.launch.py
[turtle_hunter]: caught turtle16, 21 so far, 1 waiting
[turtle_hunter]: caught turtle23, 22 so far, 2 waiting
[turtle_hunter]: caught turtle25, 23 so far, 1 waiting
[turtle_hunter]: caught turtle24, 24 so far, 1 waiting
```

24 con trong 35 giây: đúng bằng nhịp đẻ (\(35/1.5\approx23\)). Muốn biết giới hạn thật thì tăng nhịp: `every:=0.5`, xem hàng đợi có luôn đầy 5 con không.

??? question "Bài tập 1. Mỗi con rùa mới đang nằm yên. Cho chúng bò vòng tròn, và `turtle1` vẫn phải bắt được."
    Giờ vị trí thay đổi, nên phải nghe `/<tên>/pose` của **từng** con: tạo subscription trong `add_done_callback`, và **hủy** nó bằng `destroy_subscription` khi bắt được. Quên hủy thì sau một giờ node ôm cả nghìn subscription. Dùng `lambda m, n=name: ...` chứ không phải `lambda m: ...name...`, vì nếu không mọi callback đều dùng tên của con cuối cùng.

??? question "Bài tập 2. Bắt con gần nhất có phải là nhanh nhất không?"
    Không. Đó là cách tham lam: rẻ, không cần nghĩ xa, và thường không tệ hơn nhiều. Cách tốt nhất là bài toán người bán hàng, thử mọi thứ tự ghé: 5 con có \(5!=120\) thứ tự, 15 con đã hơn một nghìn tỉ. Robot lau sàn ở [[phu-san]] dùng đúng quy tắc tham lam này.

??? question "Bài tập 3. Nhân đôi `gain_w` thành 12, rồi 40. Đoán trước, rồi thử."
    Với nhịp 0.05 s, mỗi nhịp quay được \(k\cdot0.05\) lần sai góc. \(k=12\): quay 60 % mỗi nhịp, vẫn ổn. \(k=40\): quay 200 %, tức vọt qua đúng bằng chỗ đang lệch, rùa lắc đầu mãi không dứt. Ranh giới lắc là \(k=1/0.05=20\), và mất ổn định từ \(k=40\). Đó là lần đầu bạn thấy **chu kỳ lấy mẫu giới hạn độ lợi**; chương 8 và 10 nói kỹ.

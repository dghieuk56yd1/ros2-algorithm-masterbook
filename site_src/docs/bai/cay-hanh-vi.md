# 17.3. Cây hành vi: ai quyết định bước tiếp theo

## 17.3.1. Tại sao cần {#tai-sao-can}

"Vạch đường, bám đường. Mỗi giây vạch lại. Kẹt thì xóa costmap thử lại, vẫn kẹt thì lùi, vẫn kẹt thì xoay. Có đích mới thì bỏ hết, làm lại từ đầu." Viết đoạn đó bằng `if` lồng nhau, bạn được 200 dòng không ai dám sửa.

Nav2 viết nó bằng một **cây hành vi** trong file XML. Đổi hành vi của robot là sửa file, không biên dịch lại gì. Bài này đọc cây mặc định, rồi viết một cây của riêng bạn và thử nó bằng cách chặn cửa.

## 17.3.2. Hình dung {#hinh-dung}

Cây hành vi giống danh sách việc của một người trực ca, và cứ 10 ms lại có người hỏi "xong chưa?" (gọi là một **tick**). Câu hỏi đi từ gốc xuống, câu trả lời đi ngược lên. Chỉ có ba câu trả lời: **SUCCESS**, **FAILURE**, **RUNNING**.

```mermaid
flowchart TB
    R["RecoveryNode<br/>thử lại tối đa 4 lần"] --> N["PipelineSequence<br/>đi tới đích"]
    R --> F["ReactiveFallback<br/>gỡ kẹt"]
    N --> RC["RateController 1 Hz"] --> CP["ComputePathToPose"]
    N --> FP["FollowPath"]
    F --> GU["GoalUpdated?"]
    F --> RR["RoundRobin<br/>mỗi lần kẹt thử một cách"]
    RR --> A1["quên vật cản"]
    RR --> A2["chờ 3 s"]
    RR --> A3["lùi 15 cm"]
    RR --> A4["xoay 90°"]
```

## 17.3.3. Giải phẫu {#giai-phau}

**Lá** làm việc thật: gọi một action server (`ComputePathToPose`, `FollowPath`, `Spin`) hay trả lời một câu hỏi (`GoalUpdated`). **Nút trong** chỉ quyết định thứ tự:

| Nút | Cách làm việc | Đọc là |
| --- | --- | --- |
| `Sequence` | chạy con từ trái sang phải, một con thất bại là dừng | "rồi ... rồi ..." |
| `Fallback` | thử con đầu, thất bại thì thử con sau | "không được thì ..." |
| `ReactiveFallback` | như trên, nhưng **mỗi tick hỏi lại từ con đầu** | "... trừ khi ..." |
| `PipelineSequence` | như `Sequence`, nhưng vẫn tick lại các con đứng trước khi con sau đang chạy | "vừa ... vừa ..." |
| `RecoveryNode` | hai con: việc chính và cách gỡ. Việc chính hỏng thì gỡ, rồi làm lại | "thử lại N lần" |
| `RoundRobin` | mỗi lần được gọi thì chuyển sang con kế tiếp | "lần này cách khác" |
| `RateController` | cho tick đi qua tối đa N lần mỗi giây | "mỗi giây một lần" |

Bốn nút cuối là của riêng Nav2, không có trong thư viện BehaviorTree.CPP gốc.

`PipelineSequence` là chìa khóa: nhờ nó mà robot **vừa chạy vừa vạch lại đường**. Dùng `Sequence` thường thì đường chỉ được vạch một lần, trước khi chạy.

**Bảng đen.** Các lá trao đổi qua biến trong ngoặc nhọn: `ComputePathToPose` ghi vào `{path}`, `FollowPath` đọc `{path}`. Sai một chữ trong ngoặc là hai lá không nhìn thấy nhau, và không có lỗi cú pháp nào báo.

**Cây của sách:**

```xml title="docs/scripts/my_robot_ws/src/my_robot_bringup/behavior_trees/careful.xml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/behavior_trees/careful.xml"
```

Khác cây mặc định ở ba điểm, mỗi điểm có lý do:

1. **Chờ trước, lùi sau.** Trong nhà, thứ chặn đường thường là người, và người sẽ tự đi. Cây mặc định xoay trước khi chờ.
2. **Lùi 15 cm thay vì 30 cm.** Xe này không có cảm biến phía sau ở tầm thấp.
3. **Xoay là cách cuối cùng.** Xoay trong khe hẹp dễ quệt nhất.

## 17.3.4. Làm từng bước {#vi-du-so}

**Bước 1. Chạy với cây riêng:**

```bash
ros2 launch my_robot_bringup sim.launch.py
ros2 launch my_robot_bringup nav.launch.py rviz:=true \
  tree:=$(ros2 pkg prefix my_robot_bringup)/share/my_robot_bringup/behavior_trees/careful.xml
```

**Bước 2. Đi thử khi đường thông.** Bếp: 27 s, 0 lần phục hồi. Nhánh gỡ kẹt không hề được gọi.

**Bước 3. Chặn cửa.** Trong Gazebo, đặt một khối hộp lấp kín cửa giữa phòng khách và bếp, rồi gửi lại đích đó. Đây là nhật ký thật, đã bỏ mốc giờ:

```text
[planner_server]: GridBased: failed to create plan with tolerance 0.25.
[planner_server]: Planning algorithm GridBased failed to generate a valid path to (5.40, 3.20)
[planner_server]: [compute_path_to_pose] [ActionServer] Aborting handle.
      (quên vật cản: xóa hai costmap, thử lại, vẫn không có đường)
[behavior_server]: Running wait            ← chờ 3 s
[behavior_server]: Running backup          ← lùi 15 cm
[behavior_server]: Running spin            ← xoay 90°
[bt_navigator]:    [navigate_to_pose] [ActionServer] Aborting handle.
[bt_navigator]:    Goal failed
[patrol]:          kitchen: FAILED, 15.4 s, 5 recoveries
```

Đúng thứ tự trong XML, và sau 15 s thì **báo thất bại rõ ràng** thay vì xoay mãi giữa phòng. Biết thua đúng lúc cũng là một hành vi cần thiết kế.

**Bước 4. Theo dấu một tick.** Cửa bị chặn, đi từ gốc:

1. `RecoveryNode` tick con thứ nhất, `PipelineSequence`.
2. `RateController` cho qua, `ComputePathToPose` trả **FAILURE**: không có đường.
3. `PipelineSequence` trả FAILURE. `RecoveryNode` chuyển sang con thứ hai.
4. `ReactiveFallback` hỏi `GoalUpdated`: không có đích mới, FAILURE, thử con sau.
5. `RoundRobin` gọi cách thứ nhất, xóa costmap, SUCCESS.
6. `RecoveryNode` quay lại con thứ nhất. Đếm: 1/4.

Lần kẹt kế tiếp, bước 5 gọi **cách thứ hai**. Hết bốn lần thì cả cây trả FAILURE.

**Bước 5. Bỏ khối hộp ra giữa lúc robot đang chờ 3 s.** Lần thử kế tiếp có đường, robot đi tiếp như chưa có gì. Cách "chờ" vừa cứu một chuyến đi.

**Bước 6. Tự sửa một dòng.** Đổi `RateController hz` từ 1.0 thành 0.2 rồi đặt vật cản bất ngờ. Robot nhận ra đường mới chậm hơn tới 5 s, và trong lúc đó chỉ còn controller giữ cho nó khỏi đâm.

## 17.3.5. Bẫy hay gặp {#bay-hay-gap}

| Triệu chứng | Nguyên nhân | Cách sửa |
| --- | --- | --- |
| `bt_navigator` không lên `active` | Lỗi XML, hoặc tên nút không có trong `plugin_lib_names` | Kiểm tra XML bằng `xmllint`; Humble cần liệt kê plugin nếu bạn tự khai danh sách |
| Cây chạy mà xe không nhúc nhích | Tên biến `{path}` hai bên khác nhau | So từng chữ |
| Đổi XML mà hành vi vẫn cũ | Humble đọc file một lần lúc khởi động | Bật lại `bt_navigator` |
| Xoay liên tục tại chỗ | Cây thử lại quá nhiều lần, mỗi lần lại xoay | Giảm `number_of_retries`, đưa `Spin` xuống cuối |
| Lùi đâm vào vật phía sau | `BackUp` chỉ nhìn local costmap, chỗ xe chưa thấy là "trống" | Lùi ngắn, hoặc bỏ hẳn |
| `"spin" action server not available after waiting for ...` | `behavior_server` không có plugin đó | Thêm vào `behavior_plugins` |
| Cây lấy từ bài viết cho Jazzy không nạp được | Jazzy dùng BehaviorTree.CPP bản 4, có `BTCPP_format="4"` và vài thẻ đổi tên | Xem [bài 28.8](doi-ban-ros.md) |

## 17.3.6. Tự kiểm tra {#tu-kiem-tra}

<details markdown="1">
<summary>1. Đổi <code>ReactiveFallback</code> thành <code>Fallback</code> thường. Robot đang lùi thì bạn gửi đích mới. Khác gì?</summary>

`Fallback` nhớ là đang chạy con thứ hai và không hỏi lại `GoalUpdated`. Robot lùi cho xong rồi mới theo đích mới. `ReactiveFallback` hỏi lại ở mỗi tick, nên bỏ dở ngay.
</details>

<details markdown="1">
<summary>2. Vì sao <code>GoalUpdated</code> đặt ở con <strong>đầu</strong> của nhánh gỡ kẹt?</summary>

`Fallback` dừng ở con đầu tiên thành công. Có đích mới thì `GoalUpdated` trả SUCCESS, cả nhánh gỡ kẹt coi như xong mà chưa làm gì, và `RecoveryNode` lập tức thử đi tới đích mới.
</details>

<details markdown="1">
<summary>3. Bài tập: viết nhánh "pin dưới 20 % thì về trạm sạc".</summary>

Đặt trước nhánh đi tới đích: một `ReactiveFallback` có con đầu là `<Inverter><IsBatteryLow min_battery="0.2" battery_topic="/battery"/></Inverter>` (pin còn đủ thì SUCCESS), con sau là `NavigateToPose` tới trạm. Pin yếu thì `Inverter` trả FAILURE, robot đi về trạm. Trạm là một đích cố định nên ghi sẵn vào bảng đen hoặc để chương trình ngoài gửi; [bài 17.4](nav2-python.md) làm theo cách thứ hai và ngắn hơn.
</details>

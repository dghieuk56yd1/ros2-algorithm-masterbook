# Làm thêm: những thứ một launch file lớn cần đến

Launch file ở trên bật hai node. Launch file của một robot đầy đủ còn phải: gọi launch file khác, bật có điều kiện, chờ cái này xong mới bật cái kia. Bảng dưới là phần lớn những gì bạn sẽ gặp; cột cuối chỉ chỗ dùng thật trong workspace của sách để mở ra đọc.

| Cần gì | Viết gì | Xem trong `my_robot_bringup/launch/` |
| --- | --- | --- |
| Gọi launch file khác, truyền tham số | `IncludeLaunchDescription(file, launch_arguments={...}.items())` | `all.launch.py` |
| Chỉ bật khi `rviz:=true` | `condition=IfCondition(LaunchConfiguration("rviz"))` | `sim.launch.py` |
| Bật B **sau khi A xong** | `RegisterEventHandler(OnProcessExit(target_action=A, on_exit=[B]))` | `sim.launch.py` |
| Chạy một lệnh rồi lấy kết quả làm tham số | `Command(["xacro ", file])` | `sim.launch.py` |
| Tính toán bằng Python với giá trị thật của tham số | `OpaqueFunction(function=ham)` | `nav.launch.py` |
| Đặt một tham số cho mọi node | `SetParameter("use_sim_time", True)` | `sim.launch.py` |
| Thêm họ `/amr1` cho cả nhóm | `GroupAction([PushRosNamespace("amr1"), ...])` | `fleet.launch.py` |
| Giới hạn giá trị được nhận | `DeclareLaunchArgument("mode", choices=["nav", "slam"])` | `all.launch.py` |

**Hai thời điểm.** Đây là chỗ mọi người mới đều vấp. `generate_launch_description()` chạy **trước** khi các giá trị được điền. Lúc đó `LaunchConfiguration("rviz")` là một tờ giấy ghi "điền số vào đây", chưa phải chữ `"true"`. Nên câu này không bao giờ đúng:

```python
if LaunchConfiguration("rviz") == "true":      # so sánh tờ giấy với chữ: luôn False
    nodes.append(rviz)
```

Dùng `IfCondition` cho trường hợp đơn giản. Cần `if`, vòng lặp, đọc file thì bọc vào `OpaqueFunction`: hàm đó chạy ở thời điểm sau, `LaunchConfiguration("rviz").perform(context)` khi ấy cho ra chữ thật.

**Xem một launch file nhận những gì, trước khi chạy:**

```bash
ros2 launch my_robot_bringup all.launch.py --show-args
```

**Đọc một ví dụ thật.** Sau [[nav2-kien-truc]] bạn sẽ có đủ mọi thứ để chạy file này; bây giờ chỉ cần đọc và chỉ ra dòng nào làm việc gì trong bảng trên:

```python title="docs/scripts/my_robot_ws/src/my_robot_bringup/launch/all.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_bringup/launch/all.launch.py"
```

??? question "Bài tập 1. Viết launch file bật robot giả `fake_esp32_base.py` và cổng an toàn cùng lúc, có tham số `gate:=false` để bỏ cổng."
    ```python
    return LaunchDescription([
        DeclareLaunchArgument("gate", default_value="true"),
        DeclareLaunchArgument("fake", description="path of fake_esp32_base.py"),
        ExecuteProcess(cmd=["python3", LaunchConfiguration("fake")], output="screen"),
        Node(package="my_robot", executable="safety_gate", output="screen",
             condition=IfCondition(LaunchConfiguration("gate"))),
    ])
    ```

    `ExecuteProcess` chạy một lệnh bất kỳ, không cần là node trong package. `fake` không có giá trị mặc định nên quên nó thì launch báo ngay `missing required argument 'fake'`, tốt hơn là chạy nửa vời.

??? question "Bài tập 2. Vì sao dùng `TimerAction(period=5.0, ...)` để “chờ robot sẵn sàng” là ý tồi?"
    5 giây đủ trên laptop của bạn, thiếu trên Raspberry Pi vừa bật, và thừa ở mọi lần còn lại. Chờ **sự kiện** (`OnProcessExit`, `OnProcessStart`), hoặc để chính node tự chờ điều kiện của nó: `wait_for_service`, chờ TF, chờ message đầu tiên. Node tự chờ là tốt nhất, vì khi đó bật theo thứ tự nào cũng chạy.

# Làm thêm: soi chiếc xe của bạn

Các lệnh trên minh họa bằng tay máy của repo C. Đây là cùng những lệnh đó trên xe mẫu, không cần gì ngoài mô phỏng:

```bash
ros2 launch my_robot_bringup sim.launch.py drive:=control
```

```text
$ ros2 control list_controllers
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster  active
diff_drive_controller   diff_drive_controller/DiffDriveController      active

$ ros2 control list_hardware_interfaces
command interfaces
	left_wheel_joint/velocity [available] [claimed]
	right_wheel_joint/velocity [available] [claimed]
state interfaces
	left_wheel_joint/position
	left_wheel_joint/velocity
	right_wheel_joint/position
	right_wheel_joint/velocity
```

So với tay máy: lệnh là `velocity` chứ không phải `position`, vì bánh xe cần tốc độ. Trạng thái có cả hai: vị trí để tính odometry, vận tốc để báo cáo.

**Thí nghiệm.** Trong lúc xe đang chạy theo `ros2 topic pub -r 20 /cmd_vel ...`, làm lần lượt và **đoán trước** mỗi lần:

1. `ros2 control set_controller_state diff_drive_controller inactive`
2. Gửi `/cmd_vel` tiếp. Có gì trên `/odom`?
3. `ros2 control set_controller_state diff_drive_controller active`

??? question "Đáp án"
    1. Xe dừng: controller được tắt sẽ ghi vận tốc 0 cho bánh trước khi nhả khớp.
    2. Không gì cả. `/odom` do chính controller này phát, nên tắt nó là mất cả lái lẫn định vị. RViz báo thiếu TF từ `odom`.
    3. Chạy lại **ngay lập tức**, vì lệnh vẫn đang tới. Trên xe thật, dừng nguồn lệnh trước khi bật lại controller.

??? question "Bài tập. Bạn đổi `wheel_radius` trong `controllers.yaml` khi robot đang chạy. Cần làm gì để có tác dụng, mà không tắt cả launch?"
    Tham số được đọc khi controller **cấu hình**, không phải khi chạy. Gỡ và nạp lại nó: đặt `inactive`, `ros2 control unload_controller diff_drive_controller`, rồi `ros2 run controller_manager spawner diff_drive_controller`. `controller_manager` giữ giá trị YAML từ lúc launch, nên nếu sửa file thì thêm `-p đường_dẫn.yaml` cho `spawner`. Khởi động lại cả launch thường nhanh hơn; biết đường này để dùng khi xe đang ở giữa phòng.

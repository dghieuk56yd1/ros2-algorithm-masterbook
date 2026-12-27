# Làm thêm: từ hộp ESP32 tới topic đầu tiên

Phần trên giả định agent đã cài và firmware đã nạp. Đây là hai bước đó, dành cho lần đầu.

**Bước 1. Cài agent.** Có Docker thì dùng luôn lệnh `docker run` ở trên. Muốn cài thẳng thì build từ nguồn, mất vài phút:

```bash
mkdir -p ~/uros_ws/src && cd ~/uros_ws
git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
source /opt/ros/humble/setup.bash
rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
```

Thêm `source ~/uros_ws/install/local_setup.bash` vào `~/.bashrc`, **sau** dòng của `/opt/ros/humble`.

**Bước 2. Firmware nhỏ nhất.** Tạo project PlatformIO cho `esp32dev`, khung Arduino:

```ini title="platformio.ini"
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
board_microros_distro = humble
board_microros_transport = serial
lib_deps = https://github.com/micro-ROS/micro_ros_platformio
```

```cpp title="src/main.cpp"
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/int32.h>

const int LED = 2;                               // đèn trên đa số bo ESP32 DevKit; bo khác thì tra sơ đồ chân

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_publisher_t publisher;
std_msgs__msg__Int32 msg;

void check(rcl_ret_t code) {                     // không bỏ qua mã lỗi: đèn nháy nhanh là có lỗi
  if (code == RCL_RET_OK) return;
  while (true) { digitalWrite(LED, !digitalRead(LED)); delay(100); }
}

void setup() {
  pinMode(LED, OUTPUT);
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
  while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {}        // chờ tới khi agent sống
  allocator = rcl_get_default_allocator();
  check(rclc_support_init(&support, 0, NULL, &allocator));
  check(rclc_node_init_default(&node, "first_esp32", "", &support));
  check(rclc_publisher_init_default(&publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "counter"));
}

void loop() {
  check(rcl_publish(&publisher, &msg, NULL));
  msg.data++;
  delay(100);
}
```

```bash
pio run -t upload
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 -v4
ros2 topic hz /counter          # terminal khác
```

Phải thấy khoảng 10 Hz. Chưa thấy thì nhấn nút **EN** trên board, rồi dùng bảng "Dừng ở dòng nào" ở trên.

!!! note "Mức kiểm chứng"
    Tên hàm và cấu hình đối chiếu với [ví dụ chính thức của micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio). Sách không có ESP32 trong tay nên chưa nạp đoạn này lên mạch. Đèn trên board nằm ở chân khác thì đổi số 2.

**Ba điều không được mang sang firmware thật:** gọi `rcl_publish` thẳng trong vòng điều khiển, dừng hẳn khi có lỗi, và chỉ kết nối một lần lúc bật. Lý do và cách làm đúng ở [[micro-ros]].

??? question "Bài tập. Rút dây USB rồi cắm lại, agent vẫn chạy. Vì sao `/counter` không trở lại, và cần thêm gì?"
    Trên phần lớn board, cắm lại USB làm ESP32 khởi động lại, nên topic trở lại sau khi nó chào agent. Nhưng nếu chỉ **agent** bị tắt rồi bật, ESP32 không khởi động lại và vẫn dùng phiên cũ mà agent mới không biết: topic mất hẳn. Cần một vòng canh: cứ mỗi giây `rmw_uros_ping_agent`, hỏng vài lần liên tiếp thì hủy mọi thứ (`rclc_support_fini`, ...) và làm lại từ `rclc_support_init`. Repo A làm đúng như vậy bằng một máy trạng thái.

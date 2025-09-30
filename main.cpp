// m5stack
#include <M5Unified.h>

// micro-ROS
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>
#include "esp_timer.h"   // clock_gettime代替に使用

// 定数
const int ROS_SERIAL_CONNECT_MODE = 0;
const int ROS_WIFI_CONNECT_MODE   = 1;

// WiFi設定（今回はシリアルなので使わないが残しておく）
String WIFI_SSID = "*********";
String WIFI_PASS = "*********";
String ROS_AGENT_IP_ADDRESS = "*********";
uint ROS_AGENT_PORT = 8888;

// ROS2の接続モード（今回はシリアル接続）
int ros_connect_mode = ROS_SERIAL_CONNECT_MODE;

// ROS2関連の変数
rcl_publisher_t publisher_imu;
sensor_msgs__msg__Imu imu_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// IMUデータ用変数
float accX = 0.0F, accY = 0.0F, accZ = 0.0F;
float gyroX = 0.0F, gyroY = 0.0F, gyroZ = 0.0F;

// clock_gettime の代替
void fill_timespec(struct timespec *ts) {
  int64_t us = esp_timer_get_time();
  ts->tv_sec = us / 1000000;
  ts->tv_nsec = (us % 1000000) * 1000;
}

// エラーループ
void error_loop(){
  while(1){
    Serial.printf("ros2 error\n");
    delay(100);
  }
}

// WiFi接続（今回は未使用）
void wifi_connect(const char *ssid, const char *password)
{
  unsigned long connect_start_time = millis();
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED)
  {
    M5.Display.printf("WiFi connecting...\n");
    delay(500);
    if (millis() - connect_start_time > 10000)
    {
      M5.Display.clear();
      M5.Display.printf("WiFi connection failed\n");
      delay(1000);
      return;
    }
  }
  M5.Display.clear();
}

void setup()
{
  // M5Stack初期化
  auto cfg = M5.config();
  M5.begin(cfg);

  M5.Display.setTextSize(2);

  // imu初期化
  M5.Imu.begin();

  // シリアル初期化
  Serial.begin(115200);

  // 通信モードに応じて設定
  if(ros_connect_mode == ROS_SERIAL_CONNECT_MODE) {
    set_microros_transports();
  } else if(ros_connect_mode == ROS_WIFI_CONNECT_MODE) {
    set_microros_wifi_transports(
      (char*)WIFI_SSID.c_str(),
      (char*)WIFI_PASS.c_str(),
      (char*)ROS_AGENT_IP_ADDRESS.c_str(),
      ROS_AGENT_PORT
    );
  }

  // ROS2初期化
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // ノード作成
  RCCHECK(rclc_node_init_default(&node, "micro_ros_arduino_node", "", &support));

  // Publisher作成（IMUデータ用）
  RCCHECK(rclc_publisher_init_default(
    &publisher_imu,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "/imu"
  ));

  // orientationは未使用のため -1をセット
  imu_msg.orientation_covariance[0] = -1;
}

void loop()
{
  M5.Display.setCursor(0, 0);

  // IMUデータ取得
  M5.Imu.getGyroData(&gyroX,&gyroY,&gyroZ);
  M5.Imu.getAccelData(&accX,&accY,&accZ); 

  // deg/s → rad/s
  gyroX *= 0.0174533F;
  gyroY *= 0.0174533F;
  gyroZ *= 0.0174533F;

  // G → m/s^2
  accX *= 9.8F;
  accY *= 9.8F;
  accZ *= 9.8F;

  // 時刻取得
  timespec ts;
  fill_timespec(&ts);

  // メッセージにセット
  imu_msg.angular_velocity.x = (double)gyroX;
  imu_msg.angular_velocity.y = (double)gyroY;
  imu_msg.angular_velocity.z = (double)gyroZ;
  imu_msg.linear_acceleration.x = (double)accX;
  imu_msg.linear_acceleration.y = (double)accY;
  imu_msg.linear_acceleration.z = (double)accZ;
  imu_msg.header.stamp.nanosec = ts.tv_nsec;
  imu_msg.header.stamp.sec = ts.tv_sec;

  // publish
  RCSOFTCHECK(rcl_publish(&publisher_imu, &imu_msg, NULL));

  // デバッグ表示
  M5.Display.printf("gyroX: %f\n", gyroX);
  M5.Display.printf("gyroY: %f\n", gyroY);
  M5.Display.printf("gyroZ: %f\n", gyroZ);
  M5.Display.printf("accX: %f\n", accX);
  M5.Display.printf("accY: %f\n", accY);
  M5.Display.printf("accZ: %f\n", accZ);

  delay(10);
}

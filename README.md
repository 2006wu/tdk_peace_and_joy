# TDK 機器人工作區

這個儲存庫是 TDK 機器人系列的入口，包含 ROS 2 相機與導航、ROS 1 序列通訊，以及各工作區的 Docker 設定。

| 目錄 | 內容 |
| --- | --- |
| [ros2_ws/src](ros2_ws/src) | ROS 2 Humble 工作區，包含相機、RealSense 及導航套件。 |
| [catkin_ws/src](catkin_ws/src) | ROS 1 Noetic 工作區，包含 rosserial 套件與 STM32 bridge。 |
| [docker](docker) | ROS 1、ROS 2、bridge 和 RealSense 的映像與 Compose 設定。 |

## 相關儲存庫

以下保留各工作區的原始碼與開發歷史。

- [tdk_machine_v1](https://github.com/2006wu/tdk_machine_v1) 是早期 ROS 2 原型，保有 `rospi_pre` 底盤服務、序列埠橋接工具與曲線路徑追蹤程式。
- [tdk_communication](https://github.com/2006wu/tdk_communication) 包含獨立通訊工作區、ROS 1／ROS 2 bridge 與 Flask／ESP8266 元件。
- [tdk_slam_ws](https://github.com/2006wu/tdk_slam_ws) 是 SLAM／Nav2 整合的 fork，包含地圖及啟動設定。後續上游開發見 [原始儲存庫](https://github.com/wang-hsiu-cheng/tdk_slam_ws)。

使用 [Docker Compose 設定](docker/compose.yml) 前，請依主機調整掛載路徑、裝置和網路設定。ROS 1 與 ROS 2 套件分別在各自的工作區建置。

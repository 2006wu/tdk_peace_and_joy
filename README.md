# TDK 機器人工作區

這個儲存庫是 TDK 機器人系列的入口，包含 ROS 2 相機與導航、ROS 1 序列通訊，以及各工作區的 Docker 設定。

| 目錄 | 內容 |
| --- | --- |
| [ros2_ws/src](ros2_ws/src) | ROS 2 Humble 工作區，包含相機、RealSense 及導航套件。 |
| [catkin_ws/src](catkin_ws/src) | ROS 1 Noetic 工作區，包含 rosserial 套件與 STM32 bridge。 |
| [docker](docker) | ROS 1、ROS 2、bridge 和 RealSense 的映像與 Compose 設定。 |

## 使用環境

使用 [Docker Compose 設定](docker/compose.yml) 前，請依主機調整掛載路徑、裝置和網路設定。ROS 1 與 ROS 2 套件分別在各自的工作區建置。

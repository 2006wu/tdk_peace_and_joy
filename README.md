# TDK 機器人工作區

TDK 機器人的相機、導航和板端通訊工作區，包含 ROS 1 Noetic、ROS 2 Humble 及其橋接設定。

| 位置 | 內容 | Compose 服務 |
| --- | --- | --- |
| [catkin_ws/src](catkin_ws/src) | ROS 1 Noetic 的 rosserial、STM32 連線和訊息接收。 | `ros-core`、`ros1` |
| [ros2_ws/src](ros2_ws/src) | ROS 2 Humble 的相機、RealSense 和導航套件。 | `ros2`、`realsense` |
| [docker/bridge.yml](docker/bridge.yml) | ROS 1／ROS 2 對接的主題及訊息型別。 | `ros1-bridge` |
| [docker/compose.yml](docker/compose.yml) | 各服務的映像、工作區掛載、網路及裝置設定。 | |

## 開發入口

從儲存庫根目錄檢查 Compose 設定：

```bash
docker compose -f docker/compose.yml config
```

預設從目前 checkout 掛載工作區。若工作區另有位置，可以用 `TDK_CATKIN_WS` 或 `TDK_ROS2_WS` 指定。ROS 1 與 ROS 2 工作區請分別在對應的發行版下使用 `catkin_make`、`colcon build`。

這份 Compose 預期 Linux 主機與實際 USB／序列埠。啟動前請核對裝置、顯示和網路設定。橋接依 [bridge.yml](docker/bridge.yml) 的主題清單執行。

## 橋接設定檢查

在裝有 PyYAML 的環境執行 `python3 scripts/check_bridge.py`，核對主題名稱、重複項目、訊息型別及佇列設定。載入 ROS 2 Humble 後加上 `--ros2`，可以另外檢查訊息介面是否已安裝。兩項檢查都可在未連接裝置時執行。

執行 `./scripts/smoke_bridge.sh` 可在沒有對外網路和硬體的 amd64 Docker 容器中，用兩個測試主題核對 ROS 1 到 ROS 2 和反向傳遞。腳本使用固定版本的通訊映像，可用 `TDK_BRIDGE_IMAGE` 指定相容映像。

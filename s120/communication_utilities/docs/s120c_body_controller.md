# S120C 上装与灯光控制器

`s120c_body_controller` 是独立的上装/灯光 CAN 控制程序。它不增加新的 ROS/中间件消息类型，只使用现有的标准 `Float64MultiArray`。

## CAN 与自动驾驶条件

程序使用配置中的 `can_name`，当前配置通常为 `can1`。

程序监听 `0x240 CDCU_VehState`：

```text
data[0] bit 7..4 = 3       自动驾驶模式
data[7]           = 校验和
```

只有在以下条件同时满足时，程序才会周期发送控制帧：

```text
车辆状态帧有效
车辆状态帧未超时（200 ms）
CDCU_Veh_RunMode == 3
无严重故障、急停、碰撞和 CAN bus-off 状态
```

自动驾驶退出时，程序发送一次安全关闭帧，然后停止周期发送。这样可以通过 `ADCU_LampCmd_Active` 的下降沿取消灯光控制，也可以关闭风机、水泵和油泵。

## 话题

### `/s120c/body_command`

消息类型：`std_msgs/msg/Float64MultiArray`

数组长度必须为 13：

| 下标 | 内容 | 数值 |
|---:|---|---:|
| 0 | 前大灯 | 0/1 |
| 1 | 双闪 | 0/1 |
| 2 | 左转灯 | 0/1 |
| 3 | 右转灯 | 0/1 |
| 4 | 倒车灯 | 0/1 |
| 5 | 蜂鸣器 | 0/1 |
| 6 | 喇叭 | 0/1 |
| 7 | 行车灯 | 0/1 |
| 8 | 制动灯 | 0/1 |
| 9 | 雾灯 | 0/1 |
| 10 | 示宽灯 | 0/1 |
| 11 | 雨刷 | 0/1 |
| 12 | 充电盖 | 0 保持，1 打开，2 关闭 |

对应 CAN：`0x115 ADCU_BodyCmd`，周期 100 ms。

`ADCU_LampCmd_Active` 不由话题输入，而由车辆自动驾驶状态自动设置为 1。

### `/s120c/upper_command`

消息类型：`std_msgs/msg/Float64MultiArray`

数组长度必须为 12：

| 下标 | 内容 |
|---:|---|
| 0 | 风机开关 |
| 1 | 风机控制模式 |
| 2 | 风机档位 |
| 3 | 风机目标转速 rpm |
| 4 | 水泵开关 |
| 5 | 水泵控制模式 |
| 6 | 水泵档位 |
| 7 | 水泵目标转速 rpm |
| 8 | 油泵开关 |
| 9 | 油泵控制模式 |
| 10 | 油泵档位 |
| 11 | 油泵目标转速 rpm |

开关值：

```text
0 = KEEP
1 = ON
2 = OFF
```

控制模式：

```text
0 = 档位控制
1 = 转速控制
2 = 禁用
```

档位：

```text
0 = 中速，约 3000 rpm
1 = 低速，约 2800 rpm
2 = 高速，约 3200 rpm
3 = 禁用
```

目标转速范围为 2000～3500 rpm，CAN 分辨率为 10 rpm。对应 CAN：`0x158 CBCU_SweepCmd2`，周期 100 ms。

## 发送安全策略

- 话题超过 500 ms 没有更新时，灯光全部关闭。
- 话题超时时，风机、水泵和油泵发送 OFF/DISABLE。
- 车辆非自动驾驶时，不发送周期控制帧。
- 从自动驾驶退出时，发送一次安全关闭帧。
- 双闪、左右转向灯同时打开时不在 CAN 层自动仲裁，建议上游只发送合法组合。
- 每个 CAN 帧独立维护 4 bit Roll Counter。
- 校验为 `Sum(Byte0...Byte6) ^ 0xFF`。

## 编译与运行

```bash
cd ~/autonomous/communication_utilities
cmake --build build -j2 --target s120c_body_controller
./build/s120c_body_controller
```

如果现有 `build` 的 CMake 缓存来自其他路径，应重新配置一个新构建目录：

```bash
cmake -S . -B build_s120c_body
cmake --build build_s120c_body -j2 --target s120c_body_controller
./build_s120c_body/s120c_body_controller
```

## 示例

打开前大灯、行车灯和示宽灯：

```bash
ros2 topic pub /s120c/body_command std_msgs/msg/Float64MultiArray \
  "{data: [1,0,0,0,0,0,0,1,0,0,1,0,0]}"
```

风机和水泵使用转速控制，油泵关闭：

```bash
ros2 topic pub /s120c/upper_command std_msgs/msg/Float64MultiArray \
  "{data: [1,1,0,3000, 1,1,0,2800, 2,2,3,2000]}"
```

上述话题只在程序收到有效的自动驾驶状态 `0x240` 后才会产生周期 CAN 控制帧。

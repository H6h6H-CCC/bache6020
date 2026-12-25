# Bache6020

STM32F407 驱动一台 GM6020，支持转速闭环、机械编码器角度定位和 USB 虚拟串口上位机。

## 硬件设置

- C 板为 STM32F407IGHx。
- GM6020 接 CAN1，波特率为 1 Mbps，电机拨码 ID 设为 1。
- 电机反馈帧为 `0x205`，控制帧为 `0x1FF`。
- 目标转速范围为 -4.000 至 +4.000 转/秒。

## 编译固件

需要 STM32Cube CMake、Ninja 和 Arm GNU 工具链，并将它们加入 `PATH`。在项目根目录运行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

固件文件位于 `build/Debug/bache6020.hex`。通过 CMSIS-DAP 下载时，在项目根目录运行：

```powershell
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg -c "program build/Debug/bache6020.hex verify reset exit"
```

## 使用上位机

运行 `Host/Bache6020.exe`，选择 C 板的 USB 虚拟串口并连接。填写转速、选择正反转，然后点击“启动 / 应用”。“停止”按钮发送停止指令。

USB 断开或上位机关闭时，电机继续按最后有效指令运行。重新连接后上位机显示 C 板当前状态。CAN 电机反馈超过 100 ms 未更新时，C 板将输出清零并解除运行，重新收到有效的启动指令后才会转动。

## USB 串口协议

每条 ASCII 指令以换行符结束，转速单位为毫转/秒，角度单位为毫度。

| 指令 | 作用 |
| --- | --- |
| `START 1500` | 以 +1.500 转/秒运行 |
| `START -1500` | 以 -1.500 转/秒运行 |
| `START 0` 或 `STOP` | 输出归零并停止 |
| `ANGLE 280000` | 沿当前旋转方向定位到编码器绝对角度 280°，之后恢复原速度继续转动 |
| `STATUS` | 请求当前状态 |

角度定位只在目标位于当前转动方向时接受。若角度处于反方向，C 板忽略该命令。定位误差进入 ±1° 后或编码器沿当前方向越过目标后，C 板恢复原有转速闭环。

定位段目标转速在启动时设定的连续转速与其 3 倍之间变化，接近目标时保持连续转速，避免减速过度后停转。定位结束后继续按启动时设定的连续转速运行。

C 板状态格式如下，角度目标为 `-1` 时表示当前没有角度定位任务。

```text
STATE running online target_mrps actual_rpm mode angle_target_mdeg actual_angle_mdeg
```

其中 `mode` 为 `0` 代表转速控制，为 `1` 代表角度定位。实际角度是 GM6020 单圈机械编码器绝对角度，范围为 0° 至 360°。

## 板载 RGB 指示灯

- 蓝色表示电机待机。
- 绿色表示转速闭环运行。
- 黄色表示角度定位中。
- 红灯闪烁表示电机反馈中断或 CAN 故障。

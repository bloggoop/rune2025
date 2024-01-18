# Serial
RoboMaster 视觉系统与电控系统的串口通讯模块

<img src="docs/rm_vision.svg" alt="rm_vision" width="200" height="200">

该项目由 [rm_vision](https://github.com/chenjunnn/rm_vision) 的子模块 rm_serial_driver 修改而成

## 使用指南

安装依赖 `sudo apt install ros-humble-serial-driver`

更改 [serial_driver.yaml](config/serial_driver.yaml) 中的参数以匹配与电控通讯的串口

启动串口模块 `ros2 launch rm_serial_driver serial_driver.launch.py`

## 发送和接收

详情请参考 [packet.hpp](include/rm_serial_driver/packet.hpp)


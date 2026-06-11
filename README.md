# class_simulator

`class_simulator` 是一个用于RoboMaster
无人机反制的仿真器。

## 主要内容

- `launch/sim.launch.py`：仿真启动入口
- `scripts/start.sh`：一键启动脚本
- `src/`：Gazebo 插件实现
- `models/`：Gazebo 模型资源
- `urdf/lidar_stand_v2.urdf.xacro`：激光雷达支架的 URDF/Xacro 描述
- `worlds/`：场景文件

## 环境要求

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic

## 启动

推荐直接使用仓库里的启动脚本：

```bash
./src/class_simulator/scripts/start.sh
```



也可以直接启动 launch 文件,但是需要去除对其它包的依赖：

```bash
ros2 launch class_simulator sim.launch.py
```

## 当前默认场景

`launch/sim.launch.py` 目前会：

- 启动 Gazebo Classic
- 设置 `GAZEBO_MODEL_PATH`
- 设置 `GAZEBO_PLUGIN_PATH`
- 在场景中生成：
  - `lidar_stand_v2`
  - `drone`
  - `rmua19_standard_robot`
- 启动对应的键盘遥控与调试节点

## 资源出处与致谢

本仓库包含原创代码，也包含来自其他开源项目的资源。代码部分在
`package.xml` 中声明为 `Apache-2.0`；第三方模型、场地、贴图、网格和参考资源仍遵循其原作者的
许可证或授权说明。

### rmoss_gz_resources

- 上游仓库：https://github.com/SMBU-PolarBear-Robotics-Team/rmoss_gz_resources
- 上游许可证：Apache License 2.0
- 上游维护者信息：Zhenpeng Ge, zhenpeng.ge@qq.com
- 本仓库中使用或改编的资源包括：
  - `models/rm21_armor_module`
  - `models/rm21_light_indicator_module`
  - `models/rm21_speed_monitor_module`
  - `models/rmua19_standard_robot`

感谢 RoboMaster OSS 与 SMBU PolarBear Robotics Team 维护者开放这些可复用的
RoboMaster Gazebo 模型资源。

### PB_RM_Simulation

- 上游仓库：https://gitee.com/SMBU-POLARBEAR/pb_rmsimulation
- 上游许可证：MIT
- 本仓库参考或使用的方向包括：
  - RoboMaster 仿真环境组织方式
  - RMUC/RMUL 仿真资源约定

感谢 SMBU PolarBear Robotics Team 对 RoboMaster 导航仿真生态的开源贡献。


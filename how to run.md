# Visual-IMU-Leg 项目运行指南

## 第一步：环境准备（Ubuntu 16.04 / 18.04 + ROS Kinetic / Melodic）

```bash
# 1. 安装基础依赖
sudo apt-get update
sudo apt-get install -y libsuitesparse-dev libeigen3-dev libboost-all-dev libopencv-dev

# 2. 确认 ROS 已安装并 source
source /opt/ros/kinetic/setup.bash    # 如果用 Melodic 则换成 melodic
```

## 第二步：创建 catkin 工作空间并复制源码

```bash
# 3. 创建工作空间目录
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

# 4. 将本项目的 src 目录下的三个包复制到工作空间
#    (假设本项目位于 ~/visual-imu-leg)
cp -r ~/visual-imu-leg/src/cheetah_msgs .
cp -r ~/visual-imu-leg/src/ocs2_msgs .
cp -r ~/visual-imu-leg/src/MSCKF_comments .

# 5. 验证目录结构
ls ~/catkin_ws/src/
# 应看到: cheetah_msgs  ocs2_msgs  MSCKF_comments
```

## 第三步：编译

```bash
# 6. 回到工作空间根目录，先编译无依赖的消息包
cd ~/catkin_ws
catkin_make --pkg cheetah_msgs ocs2_msgs

# 7. 编译主包（Release 模式）
catkin_make --pkg msckf_vio --cmake-args -DCMAKE_BUILD_TYPE=Release

# 8. Source 工作空间环境
source ~/catkin_ws/devel/setup.bash
```

> **建议将 source 命令加入 `~/.bashrc`，避免每次新开终端手动 source：**
> ```bash
> echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
> ```

## 第四步：标定文件准备

项目已提供多套标定参数，位于 `src/MSCKF_comments/config/`：

| 标定文件 | 用途 |
|---------|------|
| `camchain-imucam-euroc.yaml` | Euroc 标准数据集 |
| `camchain-imucam-euroc-noextrinsics.yaml` | Euroc 在线估计外参 |
| `camchain-imucam-fla.yaml` | FLA 快速飞行数据集 |
| `dog_imu_stere.yaml` | 四足机器人 IMU + 双目相机 |
| `d435-imucam-stero.yaml` | Intel RealSense D435 深度相机 |
| `xsense_imu_stere.yaml` | XSENSE 高精度 IMU + 双目 |

**如果用你自己的传感器，需使用 Kalibr 标定工具重新标定并生成 YAML 文件：**

```bash
# 安装 Kalibr（参考 https://github.com/ethz-asl/kalibr）
# 标定后生成类似 dog_imu_stere.yaml 格式的 YAML 文件，放到 config/ 目录下
```

## 第五步：运行系统

根据使用场景，选择相应的 launch 文件：

### 场景 A：Euroc 公开数据集测试

```bash
# ===== 终端1：启动 MSCKF VIO =====
roslaunch msckf_vio msckf_vio_euroc.launch
# 该命令启动: ImageProcessorNodelet(前端) + MsckfVioNodelet(后端)

# ===== 终端2：播放数据集 rosbag =====
rosbag play /path/to/V1_01_easy.bag
# 注意：rosbag 的前 200 条 IMU 消息内，机器人必须处于静止状态以完成初始化
```

Euroc 数据集下载：
```bash
wget http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/vicon_room1/V1_01_easy/V1_01_easy.bag
```

### 场景 B：无外参标定时在线估计

```bash
roslaunch msckf_vio msckf_vio_euroc_noextrinsics.launch
# 在滤波器内部在线估计 IMU-相机外参变换
```

### 场景 C：FLA 快速飞行数据集

```bash
roslaunch msckf_vio msckf_vio_fla.launch
# 配置了 40Hz 帧率、较高传感器噪声参数
```

### 场景 D：四足机器人实机 — 室内

```bash
roslaunch msckf_vio msckf_vio_quadruped_indoor.launch
# 启用: 腿部运动学融合、ESO动态扰动观测、鲁棒估计
# 禁用: 视觉跟踪丢失处理
# 话题映射: IMU -> /dog/imu_data, 特征 -> image_processor/features
# 同时启动 RViz 可视化
```

### 场景 E：四足机器人实机 — 室外

```bash
roslaunch msckf_vio msckf_vio_quadruped_outdoor.launch
# 使用更大的运动学噪声协方差和更保守的 ESO 参数
```

## 第六步：查看运行结果

```bash
# 1. 查看正在运行的话题
rostopic list

# 2. 查看里程计输出
rostopic echo /firefly_sbx/vio/odom
# 输出 nav_msgs/Odometry，包含位姿和协方差

# 3. 查看特征点云
rostopic echo /firefly_sbx/vio/feature_point_cloud

# 4. RViz 可视化（如果 launch 文件中没启动 RViz，可手动启动）
rviz -d $(rospack find msckf_vio)/rviz/rviz_euroc.rviz
```

## 第七步：在线重置滤波器

如果实验中需要重新初始化滤波器：

```bash
rosservice call /firefly_sbx/vio/reset
# 或使用提供的 launch 文件
roslaunch msckf_vio reset.launch
```

## 第八步：实验评估（离线分析）

运行结束后，日志中会生成 TUM 格式的轨迹文件，用项目中提供的 Python 脚本分析：

```bash
cd ~/visual-imu-leg/src/MSCKF_comments/output/

# 室内结果评估（APE/RPE）
python ape_real_indoor.py
python plot_indoor.py
python traj_3d.py

# 室外结果评估
python outdoor/ape_real_outdoor.py
python outdoor/plot_outdoor.py
```

---

## 整体数据流

```
物理传感器 / rosbag
        │
        ├── 双目图像 (/camera/infra1/image_rect_raw, /camera/infra2/image_rect_raw)
        │       │
        │       ▼
        │   ImageProcessorNodelet (图像前端)
        │       ├── FAST 角点检测 → KLT 光流跟踪 → 2点RANSAC外点剔除 → 双目匹配
        │       │
        │       ▼ 发布 /features (CameraMeasurement)
        │
        ├── IMU 数据 (/dog/imu_data)
        │       │
        │       ▼
        │   MsckfVioNodelet (核心滤波器)
        │       ├── IMU 预积分 (processModel)
        │       ├── 状态增广 (stateAugmentation)
        │       ├── 特征观测处理 (addFeatureObservations)
        │       ├── EKF 测量更新 (measurementUpdate)
        │       ├── 腿部运动学更新 (kinematic_update)  ← 来自 cheetah_msgs 话题
        │       └── ESO 扰动观测 (Dynamic_observer_ESO)
        │
        │       ▼ 发布 /odom (nav_msgs/Odometry)
        │       ▼ 发布 /feature_point_cloud
        │
        └── 腿部运动学数据 (/leg_states 等 cheetah_msgs 话题)
                └── 用于 kinematic_update 和 ESO
```

---

## 关键注意事项

1. **静止初始化**：rosbag 的前 200 条 IMU 消息必须在静止状态下采集，滤波器用这段时间估计陀螺仪偏置、加速度计偏置和初始重力方向。
2. **硬件时间同步**：双目相机和 IMU 需要硬件同步（相同的外部触发信号）才能达到最佳效果。
3. **标定精度**：相机内参、双目外参、IMU-相机外参直接影响融合精度，建议用 Kalibr 等专业工具离线标定。
4. **话题重映射**：实机部署时注意修改 launch 文件中的 `<remap>` 标签，确保 IMU 和图像话题名与实际传感器发布的话题匹配。
5. **编译顺序**：必须先编译 `cheetah_msgs` 和 `ocs2_msgs` 再编译 `msckf_vio`，因为后者依赖前两者生成的消息头文件。

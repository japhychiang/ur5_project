# 工具层 utils 使用说明

---

## 一、概述

`utils/` 目录是项目的工具层，提供通用的配置管理、日志记录和数学计算功能，为上层服务提供基础支撑。

### 目录结构

```
utils/
├── __init__.py          # 包初始化文件
├── config.py            # 全局配置管理
├── logger.py            # 日志系统（单例模式）
└── math_utils.py        # 数学工具（坐标转换、姿态计算、拟合算法）
```

---

## 二、config.py - 配置管理

### 2.1 功能说明

`Config` 类是一个静态配置类，集中管理系统所有配置参数，便于统一修改和维护。

### 2.2 配置项列表

| 配置项 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| **机器人配置** | | | |
| `ROBOT_IP` | str | `"192.168.1.100"` | 机器人控制器IP地址 |
| `ROBOT_RTDE_PORT` | int | `30002` | 机器人RTDE通信端口 |
| **视觉系统配置** | | | |
| `VISION_IP` | str | `"127.0.0.1"` | 视觉系统IP地址 |
| `VISION_PORT` | int | `50000` | 视觉系统TCP端口 |
| **手眼标定外参** | | | |
| `CAMERA_TO_FLANGE_POSE` | list | `[0.118718, 0.040764, 0.085525, 0.707883, -0.010377, -0.009907, 0.706184]` | 相机到法兰的变换位姿 `[x, y, z, qw, qx, qy, qz]`，单位：米 |
| **软限位配置** | | | |
| `SOFT_LIMIT_X_MIN` | float | `-0.8` | X轴最小软限位（米） |
| `SOFT_LIMIT_X_MAX` | float | `0.8` | X轴最大软限位（米） |
| `SOFT_LIMIT_Y_MIN` | float | `-0.8` | Y轴最小软限位（米） |
| `SOFT_LIMIT_Y_MAX` | float | `0.8` | Y轴最大软限位（米） |
| `SOFT_LIMIT_Z_MIN` | float | `0.1` | Z轴最小软限位（米） |
| `SOFT_LIMIT_Z_MAX` | float | `1.2` | Z轴最大软限位（米） |
| **重试配置** | | | |
| `MAX_CONNECT_RETRIES` | int | `3` | 最大连接重试次数 |
| `RETRY_INTERVAL` | int | `5` | 重试间隔（秒） |
| `MAX_VISION_RETRIES` | int | `3` | 视觉触发最大重试次数 |
| `VISION_RETRY_INTERVAL` | int | `3` | 视觉重试间隔（秒） |
| **日志配置** | | | |
| `LOG_LEVEL` | str | `"INFO"` | 日志级别（DEBUG/INFO/WARNING/ERROR/CRITICAL） |
| `LOG_FILE` | str | `"application.log"` | 日志文件路径 |

### 2.3 使用示例

```python
from utils.config import Config

# 获取机器人IP
robot_ip = Config.ROBOT_IP

# 获取手眼标定外参
pose = Config.CAMERA_TO_FLANGE_POSE

# 获取软限位
x_min = Config.SOFT_LIMIT_X_MIN
```

---

## 三、logger.py - 日志系统

### 3.1 功能说明

`Logger` 类是一个单例模式的日志系统，支持同时输出到文件和控制台，统一处理中文编码问题。

### 3.2 特性

- **单例模式**：全局只有一个日志实例，避免重复创建
- **双输出**：同时输出到文件和控制台
- **UTF-8编码**：解决Windows环境中文乱码问题
- **分级记录**：支持DEBUG、INFO、WARNING、ERROR、CRITICAL五个级别

### 3.3 方法列表

| 方法 | 功能 | 使用场景 |
|------|------|----------|
| `debug(message)` | 调试信息 | 详细的调试日志，开发阶段使用 |
| `info(message)` | 一般信息 | 正常运行状态信息 |
| `warning(message)` | 警告信息 | 异常但不影响运行的情况 |
| `error(message)` | 错误信息 | 运行错误，需要关注 |
| `critical(message)` | 严重错误 | 致命错误，系统可能崩溃 |

### 3.4 使用示例

```python
from utils.logger import Logger

# 获取日志实例（单例）
logger = Logger()

# 记录不同级别的日志
logger.debug("详细调试信息")
logger.info("系统启动完成")
logger.warning("数据验证失败，已跳过")
logger.error("连接失败")
logger.critical("系统崩溃")
```

### 3.5 日志格式

```
2026-07-08 17:00:00,000 - utils.logger - INFO - 坐标转换服务初始化完成
```

格式说明：`时间戳 - 模块名 - 级别 - 消息`

### 3.6 日志文件

- **文件路径**：`application.log`（与项目根目录同级）
- **编码格式**：UTF-8
- **输出级别**：根据 `Config.LOG_LEVEL` 配置

---

## 四、math_utils.py - 数学工具

### 4.1 功能说明

`math_utils.py` 提供坐标转换、姿态计算、数据验证、最小二乘拟合等核心数学运算功能，是视觉定位和坐标转换的基础。

### 4.2 函数列表

| 函数名 | 功能 | 所属算法阶段 |
|--------|------|--------------|
| `get_transform_matrix(pose_data)` | 从位姿数据构建4x4变换矩阵 | 通用 |
| `validate_vision_data(vision_data, min_required)` | 验证视觉检测数据有效性 | 通用 |
| `calculate_workpiece_orientation(vision_data)` | 基于4个特征点计算工件姿态旋转矩阵 | 阶段一 |
| `calculate_point_center_pose(vision_data)` | 计算多个特征点的中心点位姿 | 阶段一/二 |
| `least_squares_fit(center_poses)` | 使用最小二乘法拟合综合装配基准中心 | 阶段二 |
| `transform_pose(camera_pose, T_flange_cam)` | 相机坐标系→法兰坐标系位姿转换 | 通用 |
| `rotation_matrix_to_euler_deg(R_matrix)` | 将旋转矩阵转换为欧拉角（度） | 通用 |

### 4.3 函数详细说明

#### 4.3.1 get_transform_matrix

```python
def get_transform_matrix(pose_data):
    """
    从位姿数据构建4x4齐次变换矩阵
    
    参数：
        pose_data: 位姿数据列表 [x, y, z, qw, qx, qy, qz]
                   位置单位：米(m)，四元数顺序：qw(实部), qx, qy, qz(虚部)
    
    返回：
        tuple: (变换矩阵T, 旋转矩阵R, 平移向量t)
               T: 4x4齐次变换矩阵
               R: 3x3旋转矩阵
               t: 3x1平移向量
    """
```

**使用示例**：

```python
from utils.math_utils import get_transform_matrix

pose = [0.1, 0.2, 0.3, 0.707, 0.0, 0.0, 0.707]
T, R, t = get_transform_matrix(pose)
```

**变换矩阵结构**：

```
T = [R | t]
    [0 | 1]
    
其中 R 是3x3旋转矩阵，t 是3x1平移向量
```

---

#### 4.3.2 validate_vision_data

```python
def validate_vision_data(vision_data, min_required=4):
    """
    验证视觉检测数据的有效性
    
    参数：
        vision_data: 视觉检测数据列表，每组数据为 [x, y, z, qw, qx, qy, qz]
        min_required: 最小有效数据数量，默认4（阶段一需要4个特征孔）
    
    返回：
        tuple: (有效数据列表, 是否有效, 消息)
    """
```

**验证规则**：

| 检查项 | 处理方式 |
|--------|----------|
| 数据为空或None | 返回无效 |
| 单组数据为None | 跳过，继续处理后续数据 |
| 数据长度≠7 | 跳过，记录警告日志 |
| 位置包含NaN/Inf | 跳过，记录警告日志 |
| 四元数非单位化 | 自动归一化，记录日志 |
| 有效数据不足 | 返回无效，提示需要数量 |

**使用示例**：

```python
from utils.math_utils import validate_vision_data

vision_data = [
    [0.1, 0.2, 0.3, 0.707, 0, 0, 0.707],
    [0.1, 0.2, 0.3, 0.707, 0, 0, 0.707],
    [0.1, 0.2, 0.3, 0.707, 0, 0, 0.707],
    [0.1, 0.2, 0.3, 0.707, 0, 0, 0.707]
]

valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=4)
if is_valid:
    print("数据验证通过")
else:
    print(f"数据验证失败: {msg}")
```

---

#### 4.3.3 calculate_workpiece_orientation

```python
def calculate_workpiece_orientation(vision_data):
    """
    基于4个特征点计算工件姿态旋转矩阵
    
    参数：
        vision_data: 4组视觉检测数据，每组为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        np.ndarray: 3x3旋转矩阵
    """
```

**算法原理**：

假设4个点构成矩形，顺序为：左上角(P1)、右上角(P2)、左下角(P3)、右下角(P4)

```
P1 -------- P2
|            |
|            |
P3 -------- P4
```

1. `edge1 = P2 - P1`（上边向量，作为X轴方向）
2. `edge2 = P4 - P1`（左边向量）
3. `normal = cross(edge1, edge2)`（平面法线，作为Z轴方向）
4. `y_axis = cross(normal, x_axis)`（Y轴方向）
5. `z_axis = cross(x_axis, y_axis)`（确保正交的Z轴）

**使用示例**：

```python
from utils.math_utils import calculate_workpiece_orientation

vision_data = [
    [-0.135, 0.008, 0.384, -0.756, -0.070, 0.037, 0.649],
    [-0.146, 0.080, 0.387, -0.756, -0.070, 0.037, 0.649],
    [-0.063, 0.019, 0.396, -0.070, 0.037, 0.649, -0.756],
    [-0.074, 0.091, 0.398, -0.756, -0.070, 0.037, 0.649]
]

R_matrix = calculate_workpiece_orientation(vision_data)
```

---

#### 4.3.4 calculate_point_center_pose

```python
def calculate_point_center_pose(vision_data):
    """
    计算多个特征点的中心点位姿
    
    参数：
        vision_data: 多组视觉检测数据，每组为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        list: 中心点位姿 [x, y, z, qw, qx, qy, qz]
    """
```

**算法原理**：

- **位置**：所有特征点位置的平均值
- **姿态**：所有特征点四元数的平均值（归一化后）

**使用示例**：

```python
from utils.math_utils import calculate_point_center_pose

vision_data = [
    [0.1, 0.2, 0.3, 0.707, 0, 0, 0.707],
    [0.11, 0.21, 0.31, 0.707, 0, 0, 0.707]
]

center_pose = calculate_point_center_pose(vision_data)
# center_pose = [0.105, 0.205, 0.305, 0.707, 0, 0, 0.707]
```

---

#### 4.3.5 least_squares_fit

```python
def least_squares_fit(center_poses):
    """
    使用最小二乘法拟合综合装配基准中心
    
    参数：
        center_poses: 多个点位的中心位姿列表，每个元素为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        dict: 包含拟合结果的字典
    """
```

**算法原理**：

1. 计算所有中心点的几何均值
2. 计算协方差矩阵
3. 对协方差矩阵进行特征值分解，找到数据分布的主方向
4. 将所有点投影到主方向上
5. 取投影点的最小位置和最大位置的中点作为拟合中心
6. 根据主方向构建姿态矩阵

**返回值结构**：

```python
{
    'fitted_center': [x, y, z, qw, qx, qy, qz],  # 拟合后的综合装配基准中心
    'fit_error': 0.001,                           # 拟合误差（米）
    'centers': [...],                             # 输入的中心点列表
    'projections': [...],                         # 各点在主方向上的投影
    'direction_vector': [dx, dy, dz]              # 主方向向量
}
```

**使用示例**：

```python
from utils.math_utils import least_squares_fit

center_poses = [
    [0.1, 0.2, 0.3, 0.707, 0, 0, 0.707],
    [0.11, 0.21, 0.31, 0.707, 0, 0, 0.707],
    [0.09, 0.19, 0.29, 0.707, 0, 0, 0.707],
    [0.12, 0.22, 0.32, 0.707, 0, 0, 0.707]
]

fit_result = least_squares_fit(center_poses)
fitted_center = fit_result['fitted_center']
fit_error = fit_result['fit_error']
```

---

#### 4.3.6 transform_pose

```python
def transform_pose(camera_pose, T_flange_cam):
    """
    位姿坐标转换：相机坐标系 → 法兰坐标系
    
    参数：
        camera_pose: 相机坐标系中的位姿 [x, y, z, qw, qx, qy, qz]
        T_flange_cam: 相机到法兰的变换矩阵（4x4）
    
    返回：
        list: 法兰坐标系中的位姿 [x, y, z, qw, qx, qy, qz]
    """
```

**转换公式**：

- **位置**：`P_flange = T_flange_cam * P_camera`（齐次坐标变换）
- **姿态**：`R_flange = R_flange_cam * R_camera`（旋转矩阵相乘）

**使用示例**：

```python
from utils.math_utils import transform_pose, get_transform_matrix
from utils.config import Config

# 获取手眼标定外参
T_flange_cam, _, _ = get_transform_matrix(Config.CAMERA_TO_FLANGE_POSE)

# 相机坐标系中的位姿
camera_pose = [0.1, 0.2, 0.3, 0.707, 0, 0, 0.707]

# 转换到法兰坐标系
flange_pose = transform_pose(camera_pose, T_flange_cam)
```

---

#### 4.3.7 rotation_matrix_to_euler_deg

```python
def rotation_matrix_to_euler_deg(R_matrix):
    """
    将旋转矩阵转换为欧拉角（单位：度）
    
    参数：
        R_matrix: 3x3旋转矩阵
    
    返回：
        list: 欧拉角 [rx, ry, rz]（度），旋转顺序：XYZ
    """
```

**使用示例**：

```python
from utils.math_utils import rotation_matrix_to_euler_deg

# 3x3旋转矩阵
R_matrix = np.array([
    [1, 0, 0],
    [0, 0.866, -0.5],
    [0, 0.5, 0.866]
])

euler_deg = rotation_matrix_to_euler_deg(R_matrix)
# euler_deg = [0, 30, 0]（绕Y轴旋转30度）
```

---

## 五、综合使用示例

### 5.1 完整的视觉坐标转换流程

```python
from utils.config import Config
from utils.logger import Logger
from utils.math_utils import (
    get_transform_matrix,
    validate_vision_data,
    calculate_workpiece_orientation,
    calculate_point_center_pose,
    least_squares_fit,
    transform_pose,
    rotation_matrix_to_euler_deg
)

# 初始化日志
logger = Logger()

# 加载手眼标定外参
T_flange_cam, _, _ = get_transform_matrix(Config.CAMERA_TO_FLANGE_POSE)
logger.info("手眼标定外参加载完成")

# ========== 阶段一：姿态对齐 ==========
vision_data_phase1 = [
    [-0.135, 0.008, 0.384, -0.756, -0.070, 0.037, 0.649],
    [-0.146, 0.080, 0.387, -0.756, -0.070, 0.037, 0.649],
    [-0.063, 0.019, 0.396, -0.070, 0.037, 0.649, -0.756],
    [-0.074, 0.091, 0.398, -0.756, -0.070, 0.037, 0.649]
]

# 数据验证
valid_data, is_valid, msg = validate_vision_data(vision_data_phase1)
if not is_valid:
    logger.error(f"阶段一数据验证失败: {msg}")
    exit()

# 计算4孔中心
center_pose = calculate_point_center_pose(vision_data_phase1)
logger.info(f"4孔中心位置: {center_pose[:3]}")

# 计算工件姿态
R_matrix = calculate_workpiece_orientation(vision_data_phase1)
euler_deg = rotation_matrix_to_euler_deg(R_matrix)
logger.info(f"工件姿态: {euler_deg}")

# 转换到法兰坐标系
flange_pose = transform_pose(center_pose, T_flange_cam)
logger.info(f"法兰位姿: {flange_pose}")

# ========== 阶段二：中心拟合 ==========
vision_data_list = [vision_data_phase1] * 4  # 模拟4个点位

# 计算每个点位的中心
center_poses = []
for idx, vision_data in enumerate(vision_data_list):
    valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=2)
    if not is_valid:
        logger.warning(f"点位{idx+1}数据验证失败: {msg}")
        continue
    center_pose = calculate_point_center_pose(vision_data)
    center_poses.append(center_pose)

# 最小二乘拟合
fit_result = least_squares_fit(center_poses)
fitted_center = fit_result['fitted_center']
fit_error = fit_result['fit_error']

logger.info(f"拟合中心: {fitted_center[:3]}")
logger.info(f"拟合误差: {fit_error * 1000:.3f} mm")

# 转换到法兰坐标系
flange_pose = transform_pose(fitted_center, T_flange_cam)
logger.info(f"法兰相对移动: {np.array(flange_pose[:3]) * 1000} mm")
```

---

## 六、依赖说明

| 依赖库 | 版本要求 | 用途 |
|--------|----------|------|
| numpy | 1.20+ | 矩阵运算、数值计算 |
| scipy | 1.6+ | 旋转矩阵、四元数处理 |

---

**文档版本**：v1.0  
**更新时间**：2026-07-09
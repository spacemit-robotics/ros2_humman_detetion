# human_detection



## 项目简介

ROS2 人体检测节点，使用 YOLOv8 + COCO 数据集，专注于检测人体目标（仅保留 person 类别）。

## 功能特性

- 支持实时人体检测
- 基于 YOLOv8 模型
- 过滤非人类目标
- 输出标准 Detection2DArray 格式
- 不支持：人体属性识别、姿态估计

## 快速开始

### 环境准备

- ROS2 Humble 或更高版本
- 已编译的 `components/model_zoo/vision` 组件
- 对应的模型文件

### 构建编译

```bash
colcon build --packages-select human_detection
source install/setup.bash
```

### 运行示例

```bash
ros2 launch human_detection human_detection.launch.py
```

## 详细使用

### 依赖

- `components/model_zoo/vision`：提供 `libvision.so` 与 `vision_service.h`
- YOLOv8 模型与对应配置文件

### 话题

| 类型 | 话题（默认） | 说明 |
|------|--------------|------|
| 订阅 | `/camera/image_raw` | 输入图像 |
| 发布 | `/perception/humans` | vision_msgs/Detection2DArray（class_id 固定为 "person"） |
| 发布 | `/human_detection/boxes` | Float32MultiArray，每人 7 个数：x1,y1,x2,y2,score,label,track_id |
| 发布 | `/human_detection/debug_image` | 可视化图（模型原图，含所有类别框） |

### 配置

- `person_label_id`：COCO 中 person 的类别 ID，默认 0。
- 常用配置位于包内 `config/` 目录，例如模型路径、阈值、输入输出话题等


默认配置为 `config/yolov8.yaml`。

## 常见问题

- 若没有输出，先确认输入图像话题上有图像
- 若检测结果类别异常，检查 `person_label_id` 是否与当前模型标签定义一致

## 版本与发布

当前版本：1.0.0

变更记录：
- 初始版本发布

## 贡献方式

欢迎提交 Issue 和 Pull Request。

贡献者与维护者名单见：`CONTRIBUTORS.md`（如有）

## License

本组件源码文件头声明为 Apache-2.0，最终以本目录 `LICENSE` 文件为准。

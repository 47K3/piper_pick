# 真机 rosbag 图像清理审计

- 日期：2026-08-11
- 范围：`experiment_results/` 下全部可识别真机 rosbag
- 删除类型：`sensor_msgs/msg/Image`、`sensor_msgs/msg/CompressedImage`、
  `theora_image_transport/msg/Packet`
- 结果：24组真机 bag 已不含图像或视频消息；35个结果目录图像和6个 `/tmp`
  临时真机截图已删除

## 统计

- 删除 rosbag 图像/视频消息：`147,364`
- 清理前24组载荷：`19,535,151,606 bytes`
- 清理后24组载荷：`390,147,517 bytes`
- 释放空间：`19,145,004,089 bytes`（约17.83 GiB）
- 删除独立真机图像：35个，`3,192,569 bytes`
- 删除临时真机截图：6个，`2,224,469 bytes`

仿真批量实验的 MP4/PNG 不属于真机实验记录，未作修改。

## 安全替换方法

每组 bag 均使用 ROS 2 `ros2 bag convert` 只写出非图像话题，并执行以下检查后才
原子替换旧目录、删除含图像备份：

1. 新旧所有非图像话题的消息计数逐项完全一致；
2. `compression_mode=FILE`、`compression_format=zstd`；
3. 每个 `.db3.zstd` 均通过 `zstd -t`；
4. 每组均可被 `ros2 bag info` 正常读取；
5. 不存在未压缩 `.db3`、临时目录或含图像备份目录。

最终全局扫描确认不存在上述三类图像消息。`camera_info`、ArUco/提手坐标、关节、
机械臂状态、TF、搜索状态和任务结果均保留。

## 后续记录策略

统一真机记录入口已改为不记录任何 D435 原始、压缩或视频图像话题，仅保留
`camera_info` 和非图像遥测，并继续使用文件级 zstd 与1 GiB分片。实时
`rqt_image_view` 保持可用，但画面不会写入实验记录。

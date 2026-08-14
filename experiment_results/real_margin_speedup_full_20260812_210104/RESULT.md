# 真机完整实验结果

- 时间：2026-08-12 21:01（Asia/Shanghai）
- 结果：失败后安全保持；现场支撑后释放并归零
- 图像记录：未写入 rosbag，相机仅通过 `rqt_image_view` 实时观察
- rosbag：`rosbag_0.db3.zstd`，8.7 MiB；`ros2 bag info` 与 `zstd -t` 均通过

## 已完成阶段

- READY 监听器先于上层流程启动，自动执行请求在 READY 后约 13 ms 发出，未出现目标过期监管错误。
- 提手中心约为 `(0.4753, -0.3392, 0.3363) m`，抓取、提升、动态携带和 10 s 稳定保持成功。
- 携带阶段 joint6 从约 `1.284 rad` 到 `1.570 rad`，变化约 `0.286 rad`。
- 平台在低位第三个 joint1 扫描姿态识别成功，顶面中心约为 `(0.4988, 0.3062, 0.1672) m`。

## 中止原因与安全状态

平台识别后、执行任何预放置动作之前，全部放置候选均被安全筛选拒绝：
`release_orientation=0, footprint=8, workspace=0, IK=13, margin=2, planning=0, stability=1`。
因此程序以 `FAILED_HOLDING/platform_found_but_complete_pre_place_path_unsafe` 中止，夹爪继续保持袋体。

现场确认支撑后，夹爪由约 `0.00014 m` 单调打开到约 `0.01925 m`，机械臂关节未发生可见运动；
随后通过 MoveIt 以 119 点轨迹回到安全位，终态约为
`[0.0000, 0.09985, -0.10234, 0.0000, 0.34872, 0.0000] rad`。
本次恢复无需失能机械臂。

# 真机 rosbag 压缩与原始数据清理审计

> 历史说明：本审计记录 2026-08-10 的压缩工作。其末尾“记录 D435 JPEG”策略已在
> 2026-08-11 被“所有真机记录不保存任何相机图像”取代；当前策略以
> `REAL_ROSBAG_IMAGE_REMOVAL_AUDIT_20260811.md` 和真机手册为准。

- 日期：2026-08-10
- 范围：`experiment_results/` 下全部 15 组可识别真机 rosbag
- 判定：包含 `/d435/...`、`/arm_status` 或 `/joint_states_feedback` 真机话题
- 结果：所有真机 bag 的 `metadata.yaml` 均已声明 zstd；未压缩真机 bag 数为 0

## 本次转换与删除

| 记录 | 原始字节 | 压缩字节 | 验证后释放字节 |
|---|---:|---:|---:|
| `full_search_grasp_carry_20260810_182905` | 5,936,099,328 | 2,050,565,003 | 3,885,534,325 |
| `real_alignment_only_20mm_20260810_164332` | 3,974,103,040 | 1,857,304,323 | 2,116,798,717 |
| `real_alignment_only_fixed_pitch_lift_20260810_170815` | 3,163,152,384 | 1,580,390,693 | 1,582,761,691 |
| `real_full_search_pick_split_open_20260809_181831` 遗留副本 | 539,058,176 | 435,980,786 | 103,077,390 |
| 合计 | 13,612,412,928 | 5,924,240,805 | 7,688,172,123 |

合计释放约 `7.16 GiB`。前三组压缩目录已恢复为原 `rosbag/` 路径，引用该目录的
实验说明不需要改路径。第四组原文件是已存在 zstd 归档的重复解压副本。

## 删除前验证

1. 三组新转换 bag 的起始时间、持续时间、总消息数和逐话题消息计数与原 bag
   完全一致；消息数分别为 `670375`、`436419`、`347929`。
2. 三个新 zstd 文件和第四组既有 zstd 文件均通过 `zstd --test`。
3. 第四组未压缩副本与 zstd 解压流的 SHA-256 均为
   `3b3858d3f2b0d7e0307fbee02f3af6c7ed936789ad59ac78d5266b88ef40db21`。
4. 删除并恢复路径后，四组均再次通过 `ros2 bag info`。
5. 最终对现存 14 个文件级 zstd 真机归档全部执行 `zstd --test`，均通过；另 1 组
   为消息级 zstd。15 组共 `10,439,890` 条消息，均可被 `ros2 bag info` 读取。

删除的原始 SQLite 文件本身不可恢复；保留的 zstd 是经上述校验的无损等价归档，
可直接由 `ros2 bag info`、`ros2 bag play` 读取，也可用 zstd 解压。

## 后续真机记录策略

统一使用：

```bash
ros2 run piper_takeaway_real_demo takeaway_record_real_experiment \
  --output \
  /home/zyw/piper_pick_ws/experiment_results/REAL_TRIAL_TIMESTAMP/rosbag
```

该入口记录 D435 JPEG 压缩传输话题，再进行文件级 zstd，并将工作分片限制为
1 GiB；它会拒绝误加连续原始 RGB 话题。实时相机观察仍使用原始图像话题。

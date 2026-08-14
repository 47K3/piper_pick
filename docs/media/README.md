# README 媒体文件

此目录只保存 README 使用的小型封面图、流程图或压缩预览图，不保存完整真机实验视频。

完整视频请转为 H.264 MP4 后上传到 GitHub Release，再在仓库 README 中使用本目录的
封面图链接到 Release 资产。具体的 `ffmpeg`、`gh release create` 和 Markdown 示例见
[真机手册第 13 节](../../src/piper_takeaway_real_demo/README_ZH.md#13-数据readme-视频和发布建议)。

建议命名：

```text
real_takeaway_pick_place_poster.jpg
gazebo_takeaway_pick_place_poster.jpg
real_pick_place_short_preview.gif
```

当前前两张 JPEG 分别对应 GitHub Release `real-takeaway-showcase-v1` 中的真机和 Gazebo
展示视频。替换视频时请同步替换相应封面，并检查 README 中的 Release 文件名。

提交前确认封面不包含人员隐私、终端密钥或不应公开的实验环境信息。

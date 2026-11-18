# 地图

任务中不加载预先建好的地图（RQ4.1）：每次运行都由 slam_toolbox 从零开始建图。

这个目录只用来存放调试时保存的地图，方便复盘：

```bash
ros2 run nav2_map_server map_saver_cli -f maps/<日期>_<场景>
```

请把 YAML 和图像一起提交，并记录地点、日期、对应的 Git 提交和参数版本。这些地图不会在任务中加载。

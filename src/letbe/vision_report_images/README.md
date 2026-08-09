# 视觉调试输出

`vision_debug.launch` 按 Enter 保存当前帧的阶段图，通常包括 raw、working、kmeans、gray、
Otsu、inverted、final mask、top-face 和 annotated。该目录只作为可选本地输出位置；生成
图片不是运行依赖，也不应默认提交。

推荐把临时调试输出写到 `/tmp/letbe_debug`。视觉链路说明见
[`docs/05-vision.md`](../../../docs/05-vision.md)。

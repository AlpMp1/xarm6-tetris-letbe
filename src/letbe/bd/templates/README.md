# 模板说明

这里的模板只负责“给你一个标准表头和一组空位”，不建议直接在模板文件本体上记录现场数据。

推荐做法：

1. 先复制到你自己的运行目录
2. 再填写实际数据

例如：

```bash
mkdir -p $(rospack find letbe)/bd/runtime
cp $(rospack find letbe)/bd/templates/pick_pairs_template.csv \
  $(rospack find letbe)/bd/runtime/pick_pairs.csv
```

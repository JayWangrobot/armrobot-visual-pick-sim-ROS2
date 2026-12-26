# 棋盘格角点检测汇总

共处理 30 帧。28 帧成功参与手眼标定，2 帧角点检测失败，0 帧检测成功但未参与标定。每个图像链接打开对应的标注 PNG。

检测目标为 7×5 个棋盘格内角点。表中的重投影 RMS 是估计出的棋盘格角点投回图像后，与实测像素位置之间的均方根误差。参与标定的状态来自本次手眼标定输出。

## 成功参与标定

| 标注图 | 关节角文件 | 重投影 RMS（px） |
| --- | --- | ---: |
| [camera_20261226_134330_999.png](corner_detection_results/camera_20261226_134330_999.png) | `joints_20261226_134330_999.txt` | 0.052 |
| [camera_20261226_134415_328.png](corner_detection_results/camera_20261226_134415_328.png) | `joints_20261226_134415_328.txt` | 0.047 |
| [camera_20261226_134446_893.png](corner_detection_results/camera_20261226_134446_893.png) | `joints_20261226_134446_893.txt` | 0.039 |
| [camera_20261226_134540_213.png](corner_detection_results/camera_20261226_134540_213.png) | `joints_20261226_134540_213.txt` | 0.049 |
| [camera_20261226_134606_779.png](corner_detection_results/camera_20261226_134606_779.png) | `joints_20261226_134606_779.txt` | 0.046 |
| [camera_20261226_134700_684.png](corner_detection_results/camera_20261226_134700_684.png) | `joints_20261226_134700_684.txt` | 0.038 |
| [camera_20261226_134721_563.png](corner_detection_results/camera_20261226_134721_563.png) | `joints_20261226_134721_563.txt` | 0.025 |
| [camera_20261226_134731_714.png](corner_detection_results/camera_20261226_134731_714.png) | `joints_20261226_134731_714.txt` | 0.050 |
| [camera_20261226_134758_409.png](corner_detection_results/camera_20261226_134758_409.png) | `joints_20261226_134758_409.txt` | 0.092 |
| [camera_20261226_134818_185.png](corner_detection_results/camera_20261226_134818_185.png) | `joints_20261226_134818_185.txt` | 0.057 |
| [camera_20261226_134923_938.png](corner_detection_results/camera_20261226_134923_938.png) | `joints_20261226_134923_938.txt` | 0.119 |
| [camera_20261226_134947_103.png](corner_detection_results/camera_20261226_134947_103.png) | `joints_20261226_134947_103.txt` | 0.052 |
| [camera_20261226_135012_438.png](corner_detection_results/camera_20261226_135012_438.png) | `joints_20261226_135012_438.txt` | 0.099 |
| [camera_20261226_135053_181.png](corner_detection_results/camera_20261226_135053_181.png) | `joints_20261226_135053_181.txt` | 0.038 |
| [camera_20261226_135103_277.png](corner_detection_results/camera_20261226_135103_277.png) | `joints_20261226_135103_277.txt` | 0.048 |
| [camera_20261226_135118_653.png](corner_detection_results/camera_20261226_135118_653.png) | `joints_20261226_135118_653.txt` | 0.049 |
| [camera_20261226_135217_667.png](corner_detection_results/camera_20261226_135217_667.png) | `joints_20261226_135217_667.txt` | 0.056 |
| [camera_20261226_135252_374.png](corner_detection_results/camera_20261226_135252_374.png) | `joints_20261226_135252_374.txt` | 0.108 |
| [camera_20261226_135404_571.png](corner_detection_results/camera_20261226_135404_571.png) | `joints_20261226_135404_571.txt` | 0.031 |
| [camera_20261226_135445_186.png](corner_detection_results/camera_20261226_135445_186.png) | `joints_20261226_135445_186.txt` | 0.112 |
| [camera_20261226_135515_673.png](corner_detection_results/camera_20261226_135515_673.png) | `joints_20261226_135515_673.txt` | 0.032 |
| [camera_20261226_135531_977.png](corner_detection_results/camera_20261226_135531_977.png) | `joints_20261226_135531_977.txt` | 0.164 |
| [camera_20261226_135555_577.png](corner_detection_results/camera_20261226_135555_577.png) | `joints_20261226_135555_577.txt` | 0.086 |
| [camera_20261226_135609_345.png](corner_detection_results/camera_20261226_135609_345.png) | `joints_20261226_135609_345.txt` | 0.170 |
| [camera_20261226_135641_349.png](corner_detection_results/camera_20261226_135641_349.png) | `joints_20261226_135641_349.txt` | 0.191 |
| [camera_20261226_135707_740.png](corner_detection_results/camera_20261226_135707_740.png) | `joints_20261226_135707_740.txt` | 0.238 |
| [camera_20261226_135735_072.png](corner_detection_results/camera_20261226_135735_072.png) | `joints_20261226_135735_072.txt` | 0.043 |
| [camera_20261226_135747_006.png](corner_detection_results/camera_20261226_135747_006.png) | `joints_20261226_135747_006.txt` | 0.044 |

## 角点检测失败，未参与标定

| 标注图 | 关节角文件 | 原因 |
| --- | --- | --- |
| [camera_20261226_134931_887.png](corner_detection_results/camera_20261226_134931_887.png) | `joints_20261226_134931_887.txt` | 未检测到完整的 7×5 内角点 |
| [camera_20261226_135503_465.png](corner_detection_results/camera_20261226_135503_465.png) | `joints_20261226_135503_465.txt` | 未检测到完整的 7×5 内角点 |

# Pig Body Measurement Pipeline

这个目录封装猪体体尺计算流程。当前已经整理成一个完整项目，主工程方案为：

```text
PigBodyMeasurement.sln
```

一键批量运行：

```powershell
cd E:\PTv3_300_4leg_4ear_body_measure\keypoint_detection
.\scripts\run_full_pipeline_batch.ps1 -InputRoot E:\PTV3_1_temp_unified_xyz
```

单样本完整运行：

```powershell
.\scripts\run_full_pipeline_one.ps1 -SampleDir E:\PTV3_1_temp_unified_xyz\150
```

当前包含五个模块：

```text
1. B1-B8 关键点检测
2. 基于 B1-B8 三次 B 样条曲线的体长计算
3. 基于中心竖直曲面的胸宽、腹宽、臀宽计算
4. 基于切片投影和闭合 NURBS 曲线的胸围、腹围、臀围计算
5. 基于四腿最低点地面平面的肩高、腹高、臀高计算
```

后续胸深、胸围、体高等下游脚本可以继续放在这个工程目录里开发。

## 目录结构

```text
keypoint_detection/
  PigBodyMeasurement.sln          Visual Studio 总方案
  PROJECT_STRUCTURE.md            项目结构和模块说明
  BKeypoints_B1_B8.vcxproj       Visual Studio/MSBuild 工程
  BodyLength_BSpline.vcxproj     体长 B 样条计算工程
  BodyWidth_CenterSurface.vcxproj
  BodyGirth_Nurbs.vcxproj
  BodyHeight_GroundPlane.vcxproj
  src/BKeypoints_B1_B8.cpp       关键点检测 C++ 源码
  src/BodyLength_BSpline.cpp     体长曲线和弧长 C++ 源码
  src/BodyWidth_CenterSurface.cpp
  src/BodyGirth_Nurbs.cpp
  src/BodyHeight_GroundPlane.cpp
  build/pcl_1.13.props           PCL/Eigen/VTK 依赖配置
  scripts/build.ps1              编译所有工具
  scripts/setup_env.ps1           配置 PCL 运行时路径
  scripts/run_full_pipeline_batch.ps1
  scripts/run_full_pipeline_one.ps1
  scripts/run_batch.ps1          批量运行脚本
  scripts/run_one.ps1            单样本运行脚本
  scripts/run_body_length_batch.ps1
  scripts/run_body_length_one.ps1
  scripts/run_body_width_batch.ps1
  scripts/run_body_width_one.ps1
  scripts/run_body_girth_batch.ps1
  scripts/run_body_girth_one.ps1
  scripts/run_body_height_batch.ps1
  scripts/run_body_height_one.ps1
  bin/                           编译后的 exe
  obj/                           编译中间文件
  logs/                          批量运行日志
```

## 输入数据要求

默认输入根目录是：

```text
E:\PTV3_1_temp_unified_xyz
```

每个样本目录需要包含：

```text
Annotations/head_1.txt
Annotations/frontpart_1.txt
Annotations/middlepart_1.txt
Annotations/ass_1.txt
Annotations/tail_1.txt
Annotations/leftear_1.txt
Annotations/rightear_1.txt
```

每个 txt 文件格式统一为纯坐标：

```text
x y z
```

如果根目录下存在 `_complete_samples.txt`，批处理会优先读取这个文件中的样本路径。

## 编译所有工具

```powershell
cd E:\PTv3_300_4leg_4ear_body_measure\keypoint_detection
.\scripts\build.ps1
```

默认依赖：

```text
Visual Studio 2022 MSBuild:
E:\Microsoft\VisualStudio\2022\MSBuild\Current\Bin\amd64\MSBuild.exe

PCL:
E:\PCL 1.13.0
```

## 批量运行关键点检测

```powershell
cd E:\PTv3_300_4leg_4ear_body_measure\keypoint_detection
.\scripts\run_batch.ps1 -InputRoot E:\PTV3_1_temp_unified_xyz -CandidateCount 10
```

输出会写回每个样本目录：

```text
B_keypoints.csv
B_keypoints.xyz
B_keypoints.pcd
B_keypoints_red.pcd
debug/
```

`B_keypoints_red.pcd` 是亮红色关键点，方便叠加到原点云中检查。

## 单样本运行

```powershell
.\scripts\run_one.ps1 -SampleDir E:\PTV3_1_temp_unified_xyz\150
```

## 批量运行体长计算

体长计算读取每个样本目录中的 `B_keypoints.csv`，按 B1 到 B8 做三次 B 样条曲线插值，然后对曲线采样并累加弧长。

```powershell
.\scripts\run_body_length_batch.ps1 -InputRoot E:\PTV3_1_temp_unified_xyz -Samples 300
```

每个样本目录会输出：

```text
body_length_measurement.csv
body_length_curve.csv
body_length_curve.xyz
body_length_curve.pcd
body_length_curve_blue.pcd
body_length_bspline_controls.csv
```

输入根目录会输出总表：

```text
body_length_measurements_bspline.csv
```

## 单样本体长计算

```powershell
.\scripts\run_body_length_one.ps1 -SampleDir E:\PTV3_1_temp_unified_xyz\150 -Samples 300
```

## 批量运行体宽计算

体宽计算读取 `B_keypoints.csv`，用 B1-B8 重新拟合三次 B 样条背线。不同部位使用不同的曲线区间：

```text
胸宽: frontpart_1.txt, B2-B4 曲线区间
腹宽: middlepart_1.txt, B4-B6 曲线区间
臀宽: ass_1.txt, B6-B8 曲线区间
```

算法把曲线投影到 XOY 平面，并沿 Z 方向生成竖直中心曲面。该曲面把部件点云分成左右两侧；每个点到曲面的垂直距离等价于点在 XOY 平面到中心曲线投影的最短距离。左右两侧各取最大距离，左右相加得到对应宽度。

```powershell
.\scripts\run_body_width_batch.ps1 -InputRoot E:\PTV3_1_temp_unified_xyz -CurveSamples 160
```

每个样本目录会输出：

```text
body_width_measurement.csv
body_width_extreme_points_red_green.pcd
body_width_center_surfaces_green.pcd
width_debug/
```

`width_debug/` 中每个宽度部位都会保存中心曲线和竖直曲面：

```text
chest_width_center_curve_blue.pcd
chest_width_center_surface_green.pcd
belly_width_center_curve_blue.pcd
belly_width_center_surface_green.pcd
hip_width_center_curve_blue.pcd
hip_width_center_surface_green.pcd
```

输入根目录会输出总表：

```text
body_width_measurements.csv
```

## 单样本体宽计算

```powershell
.\scripts\run_body_width_one.ps1 -SampleDir E:\PTV3_1_temp_unified_xyz\150 -CurveSamples 160 -SurfaceLayers 80
```

## 批量运行围度计算

围度计算包含胸围、腹围、臀围：

```text
胸围: frontpart/middlepart 边界拟合超平面，在 B4 点沿朝向 B5 的方向单侧切片
腹围: middlepart 在 B5 点切片，切片方向垂直于 B4-B5-B6 曲线在 B5 处的切线
臀围: middlepart/ass 边界拟合超平面，在 B6 点沿朝向 B5 的方向单侧切片
```

切片点云投影到 YOZ 平面后，先按角度提取外轮廓，再对闭合轮廓做平滑处理。随后只取少量控制点，使用闭合三次 NURBS 生成平滑围度曲线，避免逐点贴合噪声。

```powershell
.\scripts\run_body_girth_batch.ps1 -InputRoot E:\PTV3_1_temp_unified_xyz -SliceThickness 0.005 -AngleBins 240 -NurbsControlPoints 64 -SmoothWindow 5 -CurveSamples 720
```

每个样本目录会输出：

```text
body_girth_measurement.csv
girth_debug/
```

`girth_debug/` 中保存切片、YOZ 投影、外轮廓和拟合曲线：

```text
chest_girth_slice.pcd
chest_girth_projection_yz.csv
chest_girth_boundary_yz.csv
chest_girth_smooth_nurbs_controls_yz.csv
chest_girth_smooth_nurbs_curve_magenta.pcd
belly_girth_...
hip_girth_...
```

输入根目录会输出总表：

```text
body_girth_measurements.csv
```

## 单样本围度计算

```powershell
.\scripts\run_body_girth_one.ps1 -SampleDir E:\PTV3_1_temp_unified_xyz\150
```

## 批量运行体高计算

体高计算读取四条腿点云：

```text
frontleg_a_1.txt
frontleg_b_1.txt
behindleg_a_1.txt
behindleg_b_1.txt
```

每条腿取 Z 最低点，四点拟合地面平面。若四点平面相对 XOY 平面倾斜超过阈值，则自动尝试任意三条腿组合，选取倾斜角较小且满足阈值的平面作为地面。若某个样本腿部标注少于三条，程序会用已有腿最低点的中位 Z 建立平行 XOY 的兜底地面，并在 `used_legs` 中标记 `horizontal_xoy_fallback`。

```powershell
.\scripts\run_body_height_batch.ps1 -InputRoot E:\PTV3_1_temp_unified_xyz -MaxGroundTiltDeg 15
```

输出：

```text
body_height_measurement.csv
height_debug/ground_foot_points_red.pcd
height_debug/ground_plane_green.pcd
height_debug/height_vertical_lines.csv
height_debug/height_vertical_lines_yellow.pcd
height_debug/withers_B4_vertical_line_yellow.pcd
height_debug/belly_B5_vertical_line_yellow.pcd
height_debug/hip_B6_vertical_line_yellow.pcd
```

输入根目录会输出总表：

```text
body_height_measurements.csv
```

## 单样本体高计算

```powershell
.\scripts\run_body_height_one.ps1 -SampleDir E:\PTV3_1_temp_unified_xyz\150
```

## 当前关键点规则

程序默认 `--candidate-count 10`，即每个关键点先连续选择 10 个候选点，然后取候选点质心作为最终关键点。

```text
B1: 左右耳 X 小端候选点簇中点的 10 次质心
B2: head/frontpart SVM 切面附近 frontpart 切片，YOZ 规则目标附近 10 点质心
B3: frontpart PCA 后躯干中部目标附近 10 点质心
B4: frontpart/middlepart SVM 切面附近 middlepart 切片，YOZ 规则目标附近 10 点质心
B5: middlepart PCA 后躯干中部目标附近 10 点质心
B6: middlepart/ass SVM 切面附近 middlepart 反向切片，YOZ 规则目标附近 10 点质心
B7: ass PCA 后臀部目标附近 10 点质心
B8: tail 点云中 X 大端前 10 点质心，定位尾根贴近臀部的位置
```

## 当前体长规则

```text
输入点: B1, B2, B3, B4, B5, B6, B7, B8
曲线: 三次 clamped B-spline
参数化: chord length parameterization
控制点: 通过线性方程求解，使曲线插值通过 B1-B8
体长: 默认采样 300 个曲线点，逐段欧氏距离累加
```

## 常用参数

```text
--batch                 批量处理输入根目录
--candidate-count n     候选点数量，默认 10
--no-align              不做内部头部朝 +X 的全局对齐
--z-extreme max|min     选择 Z 极大或极小，默认 max
--ear-radius r          B1 耳部局部点簇半径，默认 0.025
--slice-thickness t     SVM 切片厚度，默认 0.04
```

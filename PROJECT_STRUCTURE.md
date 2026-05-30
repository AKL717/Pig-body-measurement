# Pig Body Measurement Project

## Pipeline

```text
Annotations/*.txt
  -> BKeypoints_B1_B8.exe
  -> BodyLength_BSpline.exe
  -> BodyWidth_CenterSurface.exe
  -> BodyGirth_Nurbs.exe
  -> BodyHeight_GroundPlane.exe
  -> summary CSV files and visual debug PCD files
```

## Modules

```text
BKeypoints_B1_B8
  B1-B8 keypoint localization.

BodyLength_BSpline
  Cubic B-spline through B1-B8; curve length is body length.

BodyWidth_CenterSurface
  Chest, belly, and hip widths from vertical center surfaces.

BodyGirth_Nurbs
  Chest, belly, and hip girths from thin slices and smooth closed NURBS curves.

BodyHeight_GroundPlane
  Withers, belly, and hip heights from leg-derived ground plane.
```

## Main Entry Points

```powershell
.\scripts\build.ps1
.\scripts\run_full_pipeline_batch.ps1 -InputRoot E:\PTV3_1_temp_unified_xyz
.\scripts\run_full_pipeline_one.ps1 -SampleDir E:\PTV3_1_temp_unified_xyz\150
```

## Visual Debug Files

```text
B_keypoints_red.pcd
body_length_curve_blue.pcd
body_width_center_surfaces_green.pcd
body_width_extreme_points_red_green.pcd
girth_debug/*_smooth_nurbs_curve_magenta.pcd
height_debug/ground_plane_green.pcd
height_debug/height_vertical_lines_yellow.pcd
```

## Summary Files

```text
body_length_measurements_bspline.csv
body_width_measurements.csv
body_girth_measurements.csv
body_height_measurements.csv
```

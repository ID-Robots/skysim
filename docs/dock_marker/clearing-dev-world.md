# Dock markers on dev's world, before and after TASK-3069

World: `s3://skyhub-dev-assets/skysim-world/plovdiv.tgz` (842 tiles, origin 42.140389, 24.764549), what dev loads.
Pictures: `render_probe --raster --size 1920x1080 --fov 81 --pitch -90 --dock N,E`, the camera at the height
given and offset from the dock as given (the RTL approach). Detection: cv2.aruco 4.6.0, DICT_7X7_250, default
DetectorParameters, as aruco_landing builds it. Before: origin/main 40cb0aa. After: this branch.

| dock | camera | before | after |
|---|---|---|---|
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 30 m up, 0 m N, 0 m E of it | no marker | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 10 m up, 0 m N, 0 m E of it | no marker | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 3 m up, 0 m N, 0 m E of it | 228 decoded | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 30 m up, 12 m N, 0 m E of it | no marker | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 30 m up, 0 m N, 15 m E of it | no marker | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 30 m up, -12 m N, 0 m E of it | no marker | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 30 m up, 0 m N, -15 m E of it | no marker | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 30 m up, 10.6 m N, 10.6 m E of it | no marker | 228 decoded |
| dock 1 (#4, #5), 42.140389, 24.764549: N 0, E 0 | 30 m up, -10.6 m N, -10.6 m E of it | no marker | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 30 m up, 0 m N, 0 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 10 m up, 0 m N, 0 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 3 m up, 0 m N, 0 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 30 m up, 12 m N, 0 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 30 m up, 0 m N, 15 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 30 m up, -12 m N, 0 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 30 m up, 0 m N, -15 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 30 m up, 10.6 m N, 10.6 m E of it | 228 decoded | 228 decoded |
| Nexus (#6), 42.16099550, 24.76729105: N 2293.892, E 226.301 | 30 m up, -10.6 m N, -10.6 m E of it | 228 decoded | 228 decoded |

At dock 1 an 8 m block (a map footprint extruded flat, roof at 8.00 m, about 170 x 110 m) stands over the dock (it is not in `plovdiv-20260728-before-scan24.tgz`):
from 30 m and 10 m the camera sees its roof. From 3 m the camera is inside the block, under the roof, and sees
the marker. Nexus has no building on it. After, the block keeps its roof but for an 11.5 m square over the dock; the sun reaches the dock through it.

| | before | after |
|---|---|---|
| dock 1, 30 m straight down | ![](clearing_dock1_30m_before.jpg) | ![](clearing_dock1_30m_after.jpg) |
| dock 1, 10 m straight down | ![](clearing_dock1_10m_before.jpg) | ![](clearing_dock1_10m_after.jpg) |
| dock 1, 30 m up and 15 m east of it | ![](clearing_dock1_30m_east15_before.jpg) | ![](clearing_dock1_30m_east15_after.jpg) |

The block from 150 m straight above the dock, before:

![](clearing_dock1_150m_before.jpg)

# 独立Ray仿真

scene.py从config/standard_lidar.yaml生成flat/stone/pothole/void/dropoff/range_wall场景及独立离线真值。坑口无覆盖平面，四周路面和降低的坑底均为真实碰撞box。
ray_bridge.cpp从原生LaserScanStamped读取噪声后快照，发布完整ScanFrame和有组织PointCloud2。每束保留索引、角度、量程、状态；无效XYZ为NaN。
标准CPU ray为360×128；Gazebo诊断回读实际物理射线数、安装位姿和原生/桥接计数。此插件不发布控制，不执行检测。
本机墙钟性能和256线内存限制见reports/PHASE2_SENSOR_VALIDATION_REPORT.md；配置10 Hz不能代替实测频率。

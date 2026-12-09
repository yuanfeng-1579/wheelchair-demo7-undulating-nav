# temporal_fusion

temporal.py：单帧/最多三帧独立模式，≤300ms采样窗口，完整位姿补偿，断序/缺TF重置。融合点与最新束格独立，静态重复扫描不增加真实空间覆盖。实际8段同源序列及动态0.5m/s结果、回退比例和排队延迟见PHASE5_TEMPORAL_REPORT。

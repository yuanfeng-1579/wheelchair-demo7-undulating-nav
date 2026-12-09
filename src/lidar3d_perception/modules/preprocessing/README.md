# preprocessing

cloud.py/geometry.py：按声明字段、端序和行步长读取完整XYZ及束格；无效回波方向/索引保留；使用采样stamp TF完整旋转/平移。缺变换时不猜坐标，检测不可靠、地图UNKNOWN。

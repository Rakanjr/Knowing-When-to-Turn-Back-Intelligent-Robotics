
import numpy as np
import matplotlib.pyplot as plt

# 模拟一张 64 m × 44 m 的地图
resolution = 0.05
width = 1280
height = 880

map_grid = np.full((height, width), 0.5)

# 模拟一些已探测的空闲区域
map_grid[400:450, 500:700] = 0.0

# 模拟障碍物
map_grid[420:440, 600:620] = 1.0
map_grid[350:370, 550:570] = 1.0

# 显示地图
plt.figure(figsize=(12, 8))

plt.imshow(
    map_grid,
    cmap="gray_r",
    origin="lower",
    extent=[
        -32, 32,
        -22, 22
    ],
    vmin=0,
    vmax=1
)

plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Occupancy Grid Map")
plt.colorbar(label="Occupancy Probability")

plt.grid(False)
plt.axis("equal")
plt.show()

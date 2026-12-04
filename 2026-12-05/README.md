# Gouraud Shading (Per-Vertex Interpolation)

## 编译运行
```bash
g++ main.cpp -o output -std=c++17 -O2 -Wall -Wextra
./output
```

## 输出结果
![Gouraud 着色结果](gouraud.png)
![Flat 着色对比](flat.png)

## 技术要点
- **Gouraud 着色**：在顶点处计算光照（Blinn-Phong），三角形内部通过重心坐标对顶点颜色做双线性插值，得到连续平滑的明暗过渡
- **Flat 着色对比**：每个三角形使用单一法向量（面片常量），因此面片内颜色恒定、面片边界出现明显跳变
- **Blinn-Phong 光照模型**：环境光 + 漫反射（Lambert）+ 镜面高光（半程向量 half-vector）
- **量化验证**：
  - 亮度离散化程度：Gouraud 102 个非空亮度桶 vs Flat 仅 5 个（Gouraud 更平滑连续）
  - 亮度集中度：Flat 前 5 桶占 100%（常量面片）vs Gouraud 89.5%
  - 强梯度占比：Flat 0.13%（面片边界跳变）vs Gouraud 0.00%（无跳变）

## 验证结果
```
=== 亮度离散化程度(512-bin 非空桶数) ===
  Flat    5 个非空亮度桶
  Gouraud 102 个非空亮度桶

=== 亮度集中度(前5桶覆盖比例) ===
  Flat    前5桶占 100.0%
  Gouraud 前5桶占 89.5%

=== 梯度幅度分布 ===
  Flat    >0.05占比 0.13%（有面片边界跳变）
  Gouraud >0.05占比 0.00%（连续梯度无跳变）

VERDICT: PASS
```

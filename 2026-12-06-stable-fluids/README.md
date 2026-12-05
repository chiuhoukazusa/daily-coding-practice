# Stable Fluids Smoke Simulation (Eulerian Navier-Stokes)

基于 Jos Stam "Stable Fluids" 论文的 2D 欧拉网格流体烟雾模拟。

## 编译运行
```bash
g++ main.cpp -o output -std=c++17 -O2
./output
```

## 输出结果
- 时序快照 `fluid_XXXX.ppm` / `.png`（10 帧）
- 封面拼图 `cover_montage.png`
- 量化验证报告（stdout）

## 技术要点
- 欧拉网格法（区别于粒子法 SPH），在 96×96 固定网格上离散求解 Navier-Stokes
- 半拉格朗日平流（semi-Lagrangian advection）：无条件下稳定，允许大步长
- 压力投影：Jacobi 迭代解 Poisson 方程，强制速度场散度为零（不可压缩）
- 旋度约束（vorticity confinement）：对抗数值耗散，保持小尺度涡旋
- 被动标量烟雾密度场平流

## 量化验证
- 质量守恒：源关闭后 final/at-source-off = 0.9211（半拉格朗日仅 7.9% 耗散）
- 散度约束：全场最大散度 6.5e-4，均值 1.87e-4（≈0）
- 稳定性：最大速度 0.79 单位/帧，无爆炸

# Poisson Disk Sampling (Bridson's Algorithm)

## 编译运行
```bash
g++ main.cpp -o output -std=c++17 -O2 -Wall -Wextra
./output
```

## 输出结果
![结果](poisson_disk_output.png)

## 技术要点
- **Bridson O(n) 算法**：活跃链表 + 随机邻域候选采样，每个候选点落于活跃点周围 [r, 2r] 圆环
- **空间哈希网格加速**：cellsize = r/√2，邻域检查扩展到 ±2 格（关键 bug 修复：±1 格不足以涵盖 r 距离内的所有点，导致最小距离约束被破坏）
- **蓝噪声特性**：任意两点距离 ≥ r，均匀随机无规律聚集
- **量化验证**：最小点对距离 ≥ r、域内覆盖 100%、卡方均匀性、六角密堆积覆盖率 56.4%
- **对比朴素拒绝采样**：Bridson 1.99ms vs 拒绝采样 68ms（约 34x 加速），且 Bridson 保证终止

## 验证结果
```
min pair dist   : 4.0014  (must be >= 4.00)   ✅
in-bounds frac  : 1.0000  (must be 1.0)       ✅
chi2 uniformity : 20.76  (df=99)
coverage ratio  : 0.5640  (hex packing max = 1.0)
VERDICT: PASS
```

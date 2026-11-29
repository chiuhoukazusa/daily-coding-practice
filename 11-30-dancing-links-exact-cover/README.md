# Algorithm X (Dancing Links) — Exact Cover & Sudoku Solver

**日期**: 2026-11-30
**方向**: 算法 / 回溯 + 精确覆盖

## 技术点

实现 Donald Knuth 的 **Algorithm X** 结合 **Dancing Links (DLX)** 技术，
求解 **精确覆盖（Exact Cover）** 问题，并将其优雅地映射到 **数独求解**。

核心链路：

1. **双向循环链表（Dancing Links）**：用 `L/R/U/D` 四向指针构成的稀疏
   矩阵表示。"Dancing" 的精髓在于 `cover`/`uncover` 操作只修改指针、
   不真正删除节点——回溯时能 O(1) 原地恢复，无需重建。
2. **Algorithm X 递归搜索**：每次用 **MRV 启发式（minimum remaining
   values，选列大小最小的列）** 选择约束列，遍历该列中的每一行作为候选，
   递归覆盖，无解则回溯。
3. **数独 → 精确覆盖映射**：9×9 数独拆成 **4 类约束 × 81 = 324 列**
   （格点 `Cell`、行-数 `Row-Num`、列-数 `Col-Num`、宫-数 `Box-Num`），
   候选行 `729 = 81 格 × 9 数字`。每个候选行精确命中 4 列。

关键设计：`cover`/`uncover` 的严格对称性保证回溯正确，`nodeProc` 计数器
量化了 cover/uncover 操作次数，作为复杂度指标。

## 量化验证（非视觉检查）

```
[ExactCover#1] DLX solutions = 1 | brute-force = 1 | MATCH | nodeOps=9
[ExactCover#2] DLX solutions = 4 | brute-force = 4 | MATCH | nodeOps=13
[Sudoku#1] solutions=1 | solved=yes | valid=yes | nodeOps=324
[Sudoku#2] solutions=1 | solved=yes | valid=yes | nodeOps=324
[Sudoku#3-contradiction] solutions=0 | solved=no (expected)
```

**验证的含义**：

- **精确覆盖正确性**：DLX 计数与 **2^n 暴力枚举** 逐项对比，2 组实例
  解数完全一致，证明 DLX 的覆盖/取消覆盖逻辑正确无符号错误。
- **数独正确性**：求解结果满足行/列/宫唯一性（`valid=yes`）、与给定
  初始数字一致（`solved=yes`）、解数为 1（唯一解）。
- **矛盾检测**：对无解的数独（给定冲突）正确返回 `solutions=0`，
  证明死路检测（`colSize==0`）分支工作正常。

## 文件

- `main.cpp` — DLX 核心 + 精确覆盖计数 + 数独求解 + 量化验证

编译：`g++ main.cpp -o output -std=c++17 -O2 -Wall -Wextra`（0 errors, 0 warnings）

## 输出展示

（本项目为纯算法/数值验证，输出为上述量化指标表，见 `dlx_output.txt`）

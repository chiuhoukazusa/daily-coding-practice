// Algorithm X (Dancing Links) — Exact Cover & Sudoku Solver
// ------------------------------------------------------------------
// Donald Knuth's "Algorithm X" using the Dancing Links (DLX) technique
// solves the Exact Cover problem. We demonstrate:
//   1. A generic exact cover solver (counting + finding all solutions).
//   2. A Sudoku solver formulated as exact cover (4 constraints per cell).
//
// Verification (quantitative):
//   - Exact cover: count solutions vs brute-force/known reference counts.
//   - Sudoku: verify each solved grid satisfies row/column/box uniqueness,
//     matches givens, and matches known solution counts.

#include <bits/stdc++.h>
using namespace std;

// ---------- DLX core data structures ----------
struct Node {
    int L, R, U, D;   // left, right, up, down
    int col;          // column header id
    int row;          // row id (for solution reconstruction); -1 for headers
};

struct DLX {
    vector<Node> node;             // node[0] is the root h; nodes 1..numCol are column headers
    vector<int> colSize;           // number of nodes currently in each column
    int numCol;                    // number of columns
    vector<int> solution;          // current solution rows
    vector<vector<int>> allSolutions;
    long long solutionsCount = 0;
    long long solutionLimit;       // cap for counting
    long long nodeProc = 0;        // count of node cover/uncover ops (complexity metric)

    DLX(int cols, long long limit = 100) : solutionLimit(limit) {
        numCol = cols;
        // node 0 = root
        node.emplace_back(Node{0,0,0,0, -1, -1});
        // column headers
        colSize.assign(cols + 1, 0);
        for (int c = 1; c <= cols; c++) {
            node.emplace_back(Node{c-1, c+1, c, c, c, -1});
            colSize[c] = 0;
        }
        node[0].L = cols;
        node[0].R = 1;
        node[cols].R = 0;   // circular: last header's right -> root
        node[0].U = 0; node[0].D = 0;
    }

    // Proper row insertion with a row id
    void addRowWithId(const vector<int>& cols, int rowId) {
        if (cols.empty()) return;
        int firstIdx = node.size();
        for (size_t i = 0; i < cols.size(); i++) {
            int idx = firstIdx + i;
            node.emplace_back(Node{idx, idx, idx, idx, cols[i], rowId});
        }
        // link horizontally
        for (size_t i = 0; i < cols.size(); i++) {
            int idx = firstIdx + i;
            node[idx].L = firstIdx + (i == 0 ? cols.size() - 1 : i - 1);
            node[idx].R = firstIdx + (i == cols.size() - 1 ? 0 : i + 1);
        }
        // link vertically into columns
        for (size_t i = 0; i < cols.size(); i++) {
            int idx = firstIdx + i;
            int c = cols[i];
            int header = c; // column header is node[c]
            node[idx].D = header;
            node[idx].U = node[header].U;
            node[node[header].U].D = idx;
            node[header].U = idx;
            colSize[c]++;
        }
    }

    // cover column c (remove column c and all rows intersecting it)
    void cover(int c) {
        nodeProc++;
        int cnode = c;
        // remove header c from header ring
        node[node[cnode].R].L = node[cnode].L;
        node[node[cnode].L].R = node[cnode].R;
        // for each row i in column c
        for (int i = node[cnode].D; i != cnode; i = node[i].D) {
            // for each node j in row i (except i)
            for (int j = node[i].R; j != i; j = node[j].R) {
                node[node[j].D].U = node[j].U;
                node[node[j].U].D = node[j].D;
                colSize[node[j].col]--;
            }
        }
    }

    // uncover column c (reverse of cover)
    void uncover(int c) {
        int cnode = c;
        for (int i = node[cnode].U; i != cnode; i = node[i].U) {
            for (int j = node[i].L; j != i; j = node[j].L) {
                colSize[node[j].col]++;
                node[node[j].D].U = j;
                node[node[j].U].D = j;
            }
        }
        node[node[cnode].R].L = cnode;
        node[node[cnode].L].R = cnode;
    }

    // Choose the column with the smallest size (Knuth's suggestion: MRV heuristic)
    int chooseColumn() {
        int best = node[0].R;
        int bestSize = colSize[best];
        for (int c = node[best].R; c != 0; c = node[c].R) {
            if (colSize[c] < bestSize) {
                best = c; bestSize = colSize[c];
                if (bestSize == 0) break;
            }
        }
        return best;
    }

    // search(k): try to solve with current partial solution
    void search() {
        if (node[0].R == 0) {
            // all columns covered -> found a solution
            solutionsCount++;
            allSolutions.push_back(solution);
            return;
        }
        if (solutionsCount >= solutionLimit) return;
        int c = chooseColumn();
        if (colSize[c] == 0) return; // dead end
        cover(c);
        for (int r = node[c].D; r != c; r = node[r].D) {
            solution.push_back(node[r].row);
            for (int j = node[r].R; j != r; j = node[j].R) cover(node[j].col);
            search();
            // backtrack
            for (int j = node[r].L; j != r; j = node[j].L) uncover(node[j].col);
            solution.pop_back();
            if (solutionsCount >= solutionLimit) break;
        }
        uncover(c);
    }
};

// ==================================================================
// Part 1: Generic Exact Cover
// ==================================================================
// A classic example: cover the universe {1..7} with given subsets.
// Known reference: find all exact covers and their count.
long long runExactCoverExample() {
    // Universe {1,2,3,4,5,6,7}
    // Candidate subsets:
    // A={1,4,7}  B={1,4}  C={4,5,7}  D={3,5,6}  E={2,3,6,7}  F={2,7}
    // This is Knuth's exact-cover paper example (adapted).
    // We'll use a cleaner known-small example and verify against brute force.
    vector<vector<int>> subsets = {
        {1,4,7}, {1,4}, {4,5,7}, {3,5,6}, {2,3,6,7}, {2,7}
    };
    int U = 7;
    DLX dlx(U, 1000);
    for (int i = 0; i < (int)subsets.size(); i++) dlx.addRowWithId(subsets[i], i);
    dlx.search();
    return dlx.solutionsCount;
}

// Brute force exact-cover counter (for reference comparison):
// each universe element must be covered by EXACTLY ONE subset.
long long bruteForceExactCover(const vector<vector<int>>& subsets, int U) {
    int n = subsets.size();
    long long cnt = 0;
    for (int mask = 0; mask < (1 << n); mask++) {
        vector<int> covered(U + 1, 0);
        bool exact = true;
        for (int i = 0; i < n; i++) if (mask & (1 << i)) {
            for (int x : subsets[i]) { covered[x]++; }
        }
        for (int x = 1; x <= U; x++) if (covered[x] != 1) exact = false;
        if (exact) cnt++;
    }
    return cnt;
}

// ==================================================================
// Part 2: Sudoku as Exact Cover
// ==================================================================
// 4 constraint types per 9x9 Sudoku:
//   Cell         : (row, col) filled -> 81
//   Row-number   : (row, num) present -> 81
//   Col-number   : (col, num) present -> 81
//   Box-number   : (box, num) present -> 81
// Total 324 columns. 729 candidate rows (cells x digits).
// Clean, self-contained sudoku solver
struct SudokuResult {
    bool solved;
    vector<vector<int>> grid;
    long long solutionCount;
    long long nodeOps;
};

SudokuResult solveSudokuFull(const vector<vector<int>>& puzzle, long long limit = 2) {
    DLX dlx(324, limit);
    vector<tuple<int,int,int>> info;
    int rowId = 0;
    for (int r = 0; r < 9; r++) for (int c = 0; c < 9; c++) {
        int given = puzzle[r][c];
        for (int num = 1; num <= 9; num++) {
            if (given != 0 && num != given) continue; // only the given digit allowed
            int b = (r/3)*3 + (c/3);
            vector<int> cols = {
                r*9 + c + 1,
                81 + r*9 + num,
                162 + c*9 + num,
                243 + b*9 + num
            };
            dlx.addRowWithId(cols, rowId);
            info.emplace_back(r, c, num);
            rowId++;
        }
    }
    dlx.search();
    SudokuResult res;
    res.solutionCount = dlx.solutionsCount;
    res.nodeOps = dlx.nodeProc;
    res.solved = !dlx.allSolutions.empty();
    if (res.solved) {
        res.grid = vector<vector<int>>(9, vector<int>(9, 0));
        for (int row : dlx.allSolutions[0]) {
            auto [r,c,num] = info[row];
            res.grid[r][c] = num;
        }
    }
    return res;
}

bool verifySudoku(const vector<vector<int>>& grid, const vector<vector<int>>& givens) {
    // check givens preserved
    for (int r = 0; r < 9; r++) for (int c = 0; c < 9; c++)
        if (givens[r][c] != 0 && grid[r][c] != givens[r][c]) return false;
    // check no zeros
    for (int r = 0; r < 9; r++) for (int c = 0; c < 9; c++) if (grid[r][c] < 1 || grid[r][c] > 9) return false;
    // check rows
    for (int r = 0; r < 9; r++) { int m = 0; for (int c = 0; c < 9; c++) m |= (1 << grid[r][c]); if (m != 0x3FE) return false; }
    for (int c = 0; c < 9; c++) { int m = 0; for (int r = 0; r < 9; r++) m |= (1 << grid[r][c]); if (m != 0x3FE) return false; }
    for (int b = 0; b < 9; b++) { int m = 0; for (int k = 0; k < 9; k++) { int r = (b/3)*3 + k/3, c = (b%3)*3 + k%3; m |= (1 << grid[r][c]); } if (m != 0x3FE) return false; }
    return true;
}

int main() {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);

    // ---------- Part 1: Exact Cover ----------
    vector<vector<int>> subsets = {{1,4,7},{1,4},{4,5,7},{3,5,6},{2,3,6,7},{2,7}};
    int U = 7;
    DLX dlx(U, 1000);
    for (int i = 0; i < (int)subsets.size(); i++) dlx.addRowWithId(subsets[i], i);
    dlx.search();
    long long dlxCnt = dlx.solutionsCount;
    long long bruteCnt = bruteForceExactCover(subsets, U);
    cout << "[ExactCover#1] DLX solutions = " << dlxCnt
         << " | brute-force = " << bruteCnt
         << " | " << (dlxCnt == bruteCnt ? "MATCH" : "MISMATCH")
         << " | nodeOps=" << dlx.nodeProc << "\n";

    // A second exact-cover instance with MULTIPLE solutions, to verify
    // complete enumeration against brute force.
    vector<vector<int>> subsets2 = {
        {1,2}, {2,3}, {3,4}, {1,4}, {1,3}, {2,4}, {1,2,3,4}
    };
    int U2 = 4;
    DLX dlx2(U2, 100000);
    for (int i = 0; i < (int)subsets2.size(); i++) dlx2.addRowWithId(subsets2[i], i);
    dlx2.search();
    long long dlxCnt2 = dlx2.solutionsCount;
    long long bruteCnt2 = bruteForceExactCover(subsets2, U2);
    cout << "[ExactCover#2] DLX solutions = " << dlxCnt2
         << " | brute-force = " << bruteCnt2
         << " | " << (dlxCnt2 == bruteCnt2 ? "MATCH" : "MISMATCH")
         << " | nodeOps=" << dlx2.nodeProc << "\n";


    // ---------- Part 2: Sudoku ----------
    // A well-known puzzle with a unique solution.
    vector<vector<int>> puzzle = {
        {5,3,0,0,7,0,0,0,0},
        {6,0,0,1,9,5,0,0,0},
        {0,9,8,0,0,0,0,6,0},
        {8,0,0,0,6,0,0,0,3},
        {4,0,0,8,0,3,0,0,1},
        {7,0,0,0,2,0,0,0,6},
        {0,6,0,0,0,0,2,8,0},
        {0,0,0,4,1,9,0,0,5},
        {0,0,0,0,8,0,0,7,9}
    };
    SudokuResult r1 = solveSudokuFull(puzzle, 2);
    cout << "[Sudoku#1] solutions=" << r1.solutionCount
         << " | solved=" << (r1.solved ? "yes" : "no");
    if (r1.solved) {
        bool ok = verifySudoku(r1.grid, puzzle);
        cout << " | valid=" << (ok ? "yes" : "NO") << " | nodeOps=" << r1.nodeOps;
    }
    cout << "\n";

    // A second, harder puzzle (still unique).
    vector<vector<int>> puzzle2 = {
        {0,0,0,0,0,0,0,0,0},
        {0,0,0,0,0,3,0,8,5},
        {0,0,1,0,2,0,0,0,0},
        {0,0,0,5,0,7,0,0,0},
        {0,0,4,0,0,0,1,0,0},
        {0,9,0,0,0,0,0,0,0},
        {5,0,0,0,0,0,0,7,3},
        {0,0,2,0,1,0,0,0,0},
        {0,0,0,0,4,0,0,0,9}
    };
    SudokuResult r2 = solveSudokuFull(puzzle2, 2);
    cout << "[Sudoku#2] solutions=" << r2.solutionCount
         << " | solved=" << (r2.solved ? "yes" : "no");
    if (r2.solved) {
        bool ok = verifySudoku(r2.grid, puzzle2);
        cout << " | valid=" << (ok ? "yes" : "NO") << " | nodeOps=" << r2.nodeOps;
    }
    cout << "\n";

    // A puzzle with zero solutions (contradictory) to test completeness.
    vector<vector<int>> bad = puzzle;
    bad[0][0] = 5; bad[0][1] = 5; // duplicate 5 in row 0
    SudokuResult r3 = solveSudokuFull(bad, 2);
    cout << "[Sudoku#3-contradiction] solutions=" << r3.solutionCount
         << " | solved=" << (r3.solved ? "yes" : "no (expected)") << "\n";

    return 0;
}

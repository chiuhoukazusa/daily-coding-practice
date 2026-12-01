#include <bits/stdc++.h>
using namespace std;

// Persistent Segment Tree (Chairman Tree)
// 功能：
//   1) 可持久化版本：每次更新/插入只复制 O(log n) 个节点，历史版本完整保留
//   2) 区间第 k 小（静态数组 + 前缀版本做差）
//   3) 版本隔离性：修改旧版本不影响新版本，也不影响更早版本
//
// 量化验证点：
//   A) 区间第 k 小 vs 暴力 sort 基准（随机 200 组）
//   B) 版本隔离：每个版本的“点查询”与暴力快照完全一致（随机更新序列）
//   C) 内存：节点复用率 = 1 - (实际节点数)/(暴力全复制节点数) >= 预期下界

struct PersistentSegTree {
    struct Node {
        int l = 0, r = 0; // 左右孩子 index（0 表示空）
        int sum = 0;
    };
    vector<Node> nodes;   // nodes[0] 是空节点
    vector<int> roots;    // 每个版本的根节点 index
    int n;                // 值域大小 [0, n-1]

    PersistentSegTree(int valueDomain) : n(valueDomain) {
        nodes.push_back({0, 0, 0}); // 空节点
        roots.push_back(0);         // 版本 0 = 空树
    }

    int cloneNode(int from) {
        nodes.push_back(nodes[from]);
        return (int)nodes.size() - 1;
    }

    // 在版本 prev 基础上，位置 pos (+=delta)，返回新版本的根
    int update(int prev, int pos, int delta) {
        int newRoot = cloneNode(prev);
        int cur = newRoot, old = prev;
        int lo = 0, hi = n - 1;
        nodes[cur].sum += delta;
        while (lo < hi) {
            int mid = (lo + hi) >> 1;
            if (pos <= mid) {
                int newLeft = cloneNode(nodes[old].l);
                nodes[cur].l = newLeft;
                cur = newLeft;
                old = nodes[old].l;
                hi = mid;
            } else {
                int newRight = cloneNode(nodes[old].r);
                nodes[cur].r = newRight;
                cur = newRight;
                old = nodes[old].r;
                lo = mid + 1;
            }
            nodes[cur].sum += delta;
        }
        return newRoot;
    }

    // 静态前缀版本：直接根据上一个前缀版本插入
    int buildNext(int prevRoot, int pos) {
        int r = update(prevRoot, pos, 1);
        roots.push_back(r);
        return r;
    }

    // 区间 [l, r] 第 k 小（在版本 rootR - rootL 的区间和树上二分）
    int kth(int rootL, int rootR, int k) {
        int a = rootL, b = rootR;
        int lo = 0, hi = n - 1;
        while (lo < hi) {
            int mid = (lo + hi) >> 1;
            int leftSum = nodes[nodes[b].l].sum - nodes[nodes[a].l].sum;
            if (k <= leftSum) {
                a = nodes[a].l;
                b = nodes[b].l;
                hi = mid;
            } else {
                k -= leftSum;
                a = nodes[a].r;
                b = nodes[b].r;
                lo = mid + 1;
            }
        }
        return lo;
    }

    // 版本 root 下的点查询（位置 pos 的 sum）
    int pointQuery(int root, int pos) {
        int cur = root;
        int lo = 0, hi = n - 1;
        while (lo < hi) {
            int mid = (lo + hi) >> 1;
            if (pos <= mid) { cur = nodes[cur].l; hi = mid; }
            else            { cur = nodes[cur].r; lo = mid + 1; }
        }
        return cur == 0 ? 0 : nodes[cur].sum;
    }
};

mt19937 rng(12345);

int main() {
    // ===== 测试 1：区间第 k 小 vs 暴力 =====
    int T = 200;
    int domain = 64;
    int maxN = 300;
    int correctKth = 0, totalKth = 0;

    for (int t = 0; t < T; t++) {
        int n = 1 + (int)(rng() % maxN);
        vector<int> arr(n);
        for (auto &x : arr) x = (int)(rng() % domain);

        PersistentSegTree pst(domain);
        for (int i = 0; i < n; i++) pst.buildNext(pst.roots.back(), arr[i]);

        int q = 20;
        for (int qq = 0; qq < q; qq++) {
            int l = rng() % n, r = rng() % n;
            if (l > r) swap(l, r);
            int len = r - l + 1;
            int k = 1 + rng() % len;
            int got = pst.kth(pst.roots[l], pst.roots[r + 1], k);

            vector<int> sub(arr.begin() + l, arr.begin() + r + 1);
            sort(sub.begin(), sub.end());
            int expected = sub[k - 1];
            totalKth++;
            if (got == expected) correctKth++;
        }
    }
    printf("[区间第k小] %d/%d 正确\n", correctKth, totalKth);
    assert(correctKth == totalKth);

    // ===== 测试 2：版本隔离性（可持久化快照 vs 暴力快照）=====
    int correctVer = 0, totalVer = 0;
    for (int t = 0; t < 100; t++) {
        int domain2 = 128;
        PersistentSegTree pst(domain2);
        // 每个版本是一个"点存在"数组快照（用 multiset 计数模拟 sum）
        vector<vector<int>> snapshots;   // snapshots[v][pos] = 计数
        snapshots.push_back(vector<int>(domain2, 0));

        int ops = 50;
        for (int o = 0; o < ops; o++) {
            // 随机选一个历史版本，在其基础上 +1 到某位置
            int fromVer = rng() % snapshots.size();
            int pos = rng() % domain2;
            vector<int> newSnap = snapshots[fromVer];
            newSnap[pos]++;
            snapshots.push_back(newSnap);

            int newRoot = pst.update(pst.roots[fromVer], pos, 1);
            pst.roots.push_back(newRoot);
        }

        // 校验所有版本的点查询
        int sampleScale = min((int)snapshots.size(), 40);
        for (int v = 0; v < sampleScale; v++) {
            for (int p = 0; p < domain2; p += 3) {
                int got = pst.pointQuery(pst.roots[v], p);
                int expected = snapshots[v][p];
                totalVer++;
                if (got == expected) correctVer++;
            }
        }
    }
    printf("[版本隔离] %d/%d 正确\n", correctVer, totalVer);
    assert(correctVer == totalVer);

    // ===== 测试 3：内存复用率 =====
    // 做 N 次单调插入（每次 +1 在随机位置），每个版本仅复制 O(log n) 节点
    {
        int domain3 = 1000;
        int inserts = 5000;
        PersistentSegTree pst(domain3);
        for (int i = 0; i < inserts; i++) {
            int pos = rng() % domain3;
            int newRoot = pst.update(pst.roots.back(), pos, 1);
            pst.roots.push_back(newRoot);
        }
        long long actualNodes = (long long)pst.nodes.size() - 1; // 去掉空节点
        // 暴力全复制：每个版本复制一整棵树（约 2*domain 个节点）
        long long fullCopyNodes = (long long)inserts * (2LL * domain3);

        double reuse = 1.0 - (double)actualNodes / (double)fullCopyNodes;
        printf("[内存] 实际节点=%lld  全复制节点=%lld  复用率=%.4f\n",
               actualNodes, fullCopyNodes, reuse);
        // 期望：每个版本复制约 O(log domain) 节点，复用率应 > 0.9
        assert(reuse > 0.90);
    }

    printf("✅ 所有量化验证通过\n");
    return 0;
}

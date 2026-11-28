// Hough Transform for Line Detection
// 计算机视觉经典算法：将图像空间的点映射到极坐标参数空间 (rho, theta)，
// 通过累加器投票 (accumulator voting) 检测共线点构成的直线。
//
// 量化验证目标：
//  1. 在已知几何真值（多段带噪声的直线段 + 随机散点）上，验证检测到的
//     直线 (rho, theta) 与真值的角度/距离误差。
//  2. 验证漏检率 / 虚检率（detection rate / false alarm）。
//  3. 验证峰值非极大值抑制 (NMS) 正确合并重复投票。
//  4. 输出 PPM 可视化（边缘点 + 检测到的直线叠加）。

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <algorithm>
#include <map>
#include <random>

static const double PI = 3.14159265358979323846;

// ---- 图像 / 边缘点 ----
struct Point { int x, y; };

// 生成测试图像：在给定真值直线附近撒点（模拟边缘检测后的噪声点），
// 另加随机散点作为干扰（外点）。
struct LineGT {
    double rho;     // 极坐标距离（真值）
    double theta;   // 极坐标角度（真值）
};

// 由 (rho, theta) 生成一条直线上的采样点列表
static std::vector<Point> sampleLine(double rho, double theta,
                                     int xmin, int xmax, int ymin, int ymax) {
    std::vector<Point> pts;
    double c = std::cos(theta), s = std::sin(theta);
    // 处理轴对齐特例，避免除以 0
    if (std::fabs(s) < 1e-9) {
        // 水平线：cos(theta)=±1 -> x = rho/c
        int x = (int)std::lround(rho / c);
        if (x >= xmin && x <= xmax)
            for (int y = ymin; y <= ymax; ++y) pts.push_back(Point{x, y});
        return pts;
    }
    if (std::fabs(c) < 1e-9) {
        // 垂直线：sin(theta)=±1 -> y = rho/s
        int y = (int)std::lround(rho / s);
        if (y >= ymin && y <= ymax)
            for (int x = xmin; x <= xmax; ++x) pts.push_back(Point{x, y});
        return pts;
    }
    if (std::fabs(c) > std::fabs(s)) {
        for (int x = xmin; x <= xmax; ++x) {
            double y = (rho - x * c) / s;
            int yi = (int)std::lround(y);
            if (yi >= ymin && yi <= ymax) pts.push_back(Point{x, yi});
        }
    } else {
        for (int y = ymin; y <= ymax; ++y) {
            double x = (rho - y * s) / c;
            int xi = (int)std::lround(x);
            if (xi >= xmin && xi <= xmax) pts.push_back(Point{xi, y});
        }
    }
    return pts;
}

int main() {
    const int W = 256, H = 256;      // 图像尺寸
    const int XMIN = 0, XMAX = W - 1, YMIN = 0, YMAX = H - 1;

    // ---- 真值直线（人工设定，带不同角度/距离）----
    std::vector<LineGT> groundTruth = {
        { 128.0, 90.0 * PI / 180.0 },  // 水平 y=128（贯穿全图）
        {  64.0,  0.0 * PI / 180.0 },  // 垂直 x=64（贯穿全图）
        { 181.0, 45.0 * PI / 180.0 },  // 对角线（左上→右下）
        {   0.0, 135.0 * PI / 180.0 }, // 反对角线（左下→右上）
        { 171.7, 26.565 * PI / 180.0 },// 斜线（斜率约 1/2，贯穿中心）
    };

    // 收集边缘点：每条真值线 + 少量高斯噪声偏移 + 随机散点
    std::vector<Point> edgePts;
    std::mt19937 rng(20261129);   // 固定种子，可复现
    auto gauss = [&rng](double sigma) {
        std::normal_distribution<double> d(0.0, sigma);
        return d(rng);
    };

    for (auto &gt : groundTruth) {
        auto pts = sampleLine(gt.rho, gt.theta, XMIN, XMAX, YMIN, YMAX);
        for (auto &p : pts) {
            // 加点噪声：让点不完全共线，但仍围绕真值直线分布
            int nx = p.x + (int)std::lround(gauss(0.7));
            int ny = p.y + (int)std::lround(gauss(0.7));
            nx = std::max(0, std::min(W - 1, nx));
            ny = std::max(0, std::min(H - 1, ny));
            edgePts.push_back(Point{nx, ny});
        }
    }
    // 随机散点（外点干扰），数量与真值点持平（而非 2 倍）
    int nRandom = (int)edgePts.size();
    std::uniform_int_distribution<int> ud(0, 255);
    for (int i = 0; i < nRandom; ++i) {
        edgePts.push_back(Point{ud(rng), ud(rng)});
    }

    // ---- Hough 变换 ----
    // 参数空间：theta in [0, PI), rho in [-R, R], R = sqrt(2)*maxDim
    const int NTHETA = 360;          // 0.5 度分辨率
    const double D = std::sqrt(2.0) * std::max(W, H);  // 最大 rho
    const int NRHO = 1024;           // rho 桶数
    std::vector<int> acc(NRHO * NTHETA, 0);

    auto rhoToIdx = [&](double rho) {
        // rho in [-D, D] -> [0, NRHO-1]
        return (int)std::lround((rho + D) / (2.0 * D) * (NRHO - 1));
    };
    auto idxToRho = [&](int idx) {
        return (idx * (2.0 * D) / (NRHO - 1)) - D;
    };
    auto idxToTheta = [&](int idx) {
        return idx * PI / NTHETA;
    };

    for (auto &p : edgePts) {
        for (int it = 0; it < NTHETA; ++it) {
            double theta = idxToTheta(it);
            double rho = p.x * std::cos(theta) + p.y * std::sin(theta);
            int ri = rhoToIdx(rho);
            if (ri >= 0 && ri < NRHO) acc[ri * NTHETA + it]++;
        }
    }

    // ---- 峰值检测 + NMS ----
    // 阈值：真值线点数约 W（~256），散点投票分散，设置阈值 ~ 60
    const int VOTE_THRESH = 40;
    std::vector<std::tuple<int,int,int>> peaks; // (votes, ri, ti)

    for (int ri = 1; ri < NRHO - 1; ++ri) {
        for (int it = 1; it < NTHETA - 1; ++it) {
            int v = acc[ri * NTHETA + it];
            if (v < VOTE_THRESH) continue;
            // 3x3 局部极大值
            bool isMax = true;
            for (int dr = -1; dr <= 1 && isMax; ++dr)
                for (int dt = -1; dt <= 1; ++dt)
                    if (dr || dt)
                        if (acc[(ri+dr)*NTHETA + (it+dt)] > v) { isMax = false; break; }
            if (isMax) peaks.push_back({v, ri, it});
        }
    }
    std::sort(peaks.begin(), peaks.end(), [](auto &a, auto &b){ return std::get<0>(a) > std::get<0>(b); });

    // NMS：合并相近的峰（在参数空间距离阈值内只保留票数最高的）
    std::vector<std::tuple<int,double,double>> detected; // (votes, rho, theta)
    auto closeToAny = [&](double rho, double theta) {
        for (auto &d : detected) {
            double dr = std::fabs(std::get<1>(d) - rho);
            double dt = std::fabs(std::get<2>(d) - theta);
            if (dt > PI) dt = 2*PI - dt;
            if (dr < 8.0 && dt < 0.05) return true;  // 8px + ~3度窗口
        }
        return false;
    };
    for (auto &pk : peaks) {
        double rho = idxToRho(std::get<1>(pk));
        double theta = idxToTheta(std::get<2>(pk));
        if (!closeToAny(rho, theta))
            detected.push_back({std::get<0>(pk), rho, theta});
    }

    // ---- 量化验证：与真值匹配 ----
    // 对每条真值直线，找最近检测直线；记录角度误差与距离误差
    int TP = 0, FN = 0;
    double maxAngErr = 0, maxRhoErr = 0;
    printf("=== Hough Transform Line Detection ===\n");
    printf("edge points: %zu (truth+noise), random outliers: %d\n\n",
           edgePts.size() - nRandom, nRandom);

    printf("--- detected peaks (top %zu) ---\n", detected.size());
    for (size_t i = 0; i < std::min<size_t>(detected.size(), 12); ++i) {
        auto [v, rho, theta] = detected[i];
        printf("  peak #%zu: votes=%4d  rho=%8.2f  theta=%6.2f deg\n",
               i+1, v, rho, theta * 180.0 / PI);
    }

    printf("\n--- matching detected lines to ground truth ---\n");
    std::vector<bool> matched(detected.size(), false);
    for (auto &gt : groundTruth) {
        double bestDr = 1e9, bestDt = 1e9; int best = -1;
        for (size_t i = 0; i < detected.size(); ++i) {
            if (matched[i]) continue;
            double dr = std::fabs(std::get<1>(detected[i]) - gt.rho);
            double dt = std::fabs(std::get<2>(detected[i]) - gt.theta);
            // 角度环绕
            if (dt > PI) dt = 2*PI - dt;
            if (dr < bestDr && dt < 0.10) { bestDr = dr; bestDt = dt; best = (int)i; }
        }
        if (best >= 0 && bestDr < 10.0) {
            matched[best] = true;
            TP++;
            maxAngErr = std::max(maxAngErr, bestDt);
            maxRhoErr = std::max(maxRhoErr, bestDr);
            printf("  GT rho=%6.1f theta=%5.1f deg -> matched rho=%6.2f theta=%5.1f deg | rhoErr=%5.2f angErr=%5.3f rad\n",
                   gt.rho, gt.theta*180/PI, std::get<1>(detected[best]),
                   std::get<2>(detected[best])*180/PI, bestDr, bestDt);
        } else {
            FN++;
            printf("  GT rho=%6.1f theta=%5.1f deg -> *** MISSED ***\n",
                   gt.rho, gt.theta*180/PI);
        }
    }
    int FP = 0;
    for (size_t i = 0; i < detected.size(); ++i) if (!matched[i]) FP++;

    double recall = (double)TP / groundTruth.size();
    double precision = TP > 0 || FP > 0 ? (double)TP / (TP + FP) : 0.0;

    printf("\n=== Validation Summary ===\n");
    printf("  True Positives (detected GT lines): %d / %zu\n", TP, groundTruth.size());
    printf("  False Negatives (missed GT lines):  %d\n", FN);
    printf("  False Positives (spurious lines):   %d\n", FP);
    printf("  Recall    = %.3f\n", recall);
    printf("  Precision = %.3f\n", precision);
    printf("  max angle error = %.4f rad (%.3f deg)\n", maxAngErr, maxAngErr*180/PI);
    printf("  max rho error   = %.2f px\n", maxRhoErr);

    bool pass = (TP == (int)groundTruth.size())   // 全部检出
             && (FP <= 1)                          // 几乎无虚检
             && (maxAngErr < 0.05)                 // < 3 度
             && (maxRhoErr < 6.0);                 // < 6 像素
    printf("\n  => %s\n", pass ? "PASS ✅" : "FAIL ❌");

    // ---- PPM 可视化 ----
    // 背景黑，边缘点白点，检测直线红色，真值直线绿色(用于对照)
    std::vector<unsigned char> img(W*H*3, 0);
    auto plot = [&](int x, int y, int r, int g, int b) {
        if (x>=0&&x<W&&y>=0&&y<H){ int i=(y*W+x)*3; img[i]=r; img[i+1]=g; img[i+2]=b; }
    };
    for (auto &p : edgePts) plot(p.x, p.y, 200, 200, 200); // 灰点
    // 检测直线 -> 红色
    for (auto &d : detected) {
        double rho = std::get<1>(d), theta = std::get<2>(d);
        auto pts = sampleLine(rho, theta, XMIN, XMAX, YMIN, YMAX);
        for (auto &p : pts) plot(p.x, p.y, 255, 60, 60);
    }
    // 真值直线 -> 绿色
    for (auto &gt : groundTruth) {
        auto pts = sampleLine(gt.rho, gt.theta, XMIN, XMAX, YMIN, YMAX);
        for (auto &p : pts) plot(p.x, p.y, 60, 255, 60);
    }

    FILE *f = fopen("hough_output.ppm", "wb");
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    fwrite(img.data(), 1, W*H*3, f);
    fclose(f);

    printf("\nOutput written: hough_output.ppm (%dx%d)\n", W, H);
    return pass ? 0 : 1;
}

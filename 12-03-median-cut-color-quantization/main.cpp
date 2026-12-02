// Median Cut Color Quantization
// 中值切割颜色量化：把 RGB 颜色空间递归地沿最长方差轴在中位数处切分，
// 直到得到 target 个颜色盒，每个盒用一种代表色（盒内像素均值）替换。
// 验证：调色板大小、调色板利用率（非空盒率）、量化 MSE/PSNR、以及
// 与朴素均匀量化的对比。
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <algorithm>
#include <cstdint>
#include <numeric>
#include <cstring>

struct Pixel { unsigned char r, g, b; };

struct Box {
    std::vector<int> idx;   // 该盒内像素在全局数组中的下标
    int rmin, rmax, gmin, gmax, bmin, bmax;
    long long rsum, gsum, bsum; // 用于均值代表色
};

// 读取二进制 PPM (P6)
static bool readPPM(const char* path, std::vector<Pixel>& px, int& w, int& h) {
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    char magic[3] = {0};
    if (fscanf(f, "%2s", magic) != 1) { fclose(f); return false; }
    if (strcmp(magic, "P6") != 0) { fclose(f); return false; }
    if (fscanf(f, "%d %d", &w, &h) != 2) { fclose(f); return false; }
    int maxv;
    if (fscanf(f, "%d", &maxv) != 1) { fclose(f); return false; }
    fgetc(f); // 吃掉换行
    px.resize((size_t)w * h);
    for (size_t i = 0; i < px.size(); i++) {
        unsigned char c[3];
        if (fread(c, 1, 3, f) != 3) { fclose(f); return false; }
        px[i] = {c[0], c[1], c[2]};
    }
    fclose(f);
    return true;
}

static void writePPM(const char* path, const std::vector<Pixel>& px, int w, int h) {
    FILE* f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", w, h);
    fwrite(px.data(), 1, px.size() * 3, f);
    fclose(f);
}

// 计算盒在指定通道上的范围与和
static void computeStats(const std::vector<Pixel>& px, Box& b) {
    b.rmin = b.gmin = b.bmin = 255;
    b.rmax = b.gmax = b.bmax = 0;
    b.rsum = b.gsum = b.bsum = 0;
    for (int i : b.idx) {
        const Pixel& p = px[i];
        b.rmin = std::min(b.rmin, (int)p.r); b.rmax = std::max(b.rmax, (int)p.r);
        b.gmin = std::min(b.gmin, (int)p.g); b.gmax = std::max(b.gmax, (int)p.g);
        b.bmin = std::min(b.bmin, (int)p.b); b.bmax = std::max(b.bmax, (int)p.b);
        b.rsum += p.r; b.gsum += p.g; b.bsum += p.b;
    }
}

// 返回最长通道索引 0/1/2
static int longestAxis(const Box& b) {
    int dr = b.rmax - b.rmin;
    int dg = b.gmax - b.gmin;
    int db = b.bmax - b.bmin;
    if (dr >= dg && dr >= db) return 0;
    if (dg >= dr && dg >= db) return 1;
    return 2;
}

// Median Cut：不断切分最大盒，直到盒数 == target
static std::vector<Box> medianCut(const std::vector<Pixel>& px, int target) {
    std::vector<Box> boxes(1);
    boxes[0].idx.resize(px.size());
    std::iota(boxes[0].idx.begin(), boxes[0].idx.end(), 0);
    computeStats(px, boxes[0]);

    while ((int)boxes.size() < target) {
        // 找到最大（像素最多）的盒
        int best = -1;
        int bestSz = -1;
        for (int i = 0; i < (int)boxes.size(); i++) {
            if (boxes[i].idx.size() >= 2 && (int)boxes[i].idx.size() > bestSz) {
                bestSz = (int)boxes[i].idx.size();
                best = i;
            }
        }
        if (best < 0) break; // 所有盒都只剩 1 个像素，无法继续切

        Box& cur = boxes[best];
        int axis = longestAxis(cur);
        // 沿该通道排序
        auto cmp = [&](int a, int b) {
            const Pixel& pa = px[a], & pb = px[b];
            if (axis == 0) return pa.r < pb.r;
            if (axis == 1) return pa.g < pb.g;
            return pa.b < pb.b;
        };
        std::sort(cur.idx.begin(), cur.idx.end(), cmp);

        int mid = (int)cur.idx.size() / 2;
        Box a, b;
        a.idx.assign(cur.idx.begin(), cur.idx.begin() + mid);
        b.idx.assign(cur.idx.begin() + mid, cur.idx.end());
        computeStats(px, a);
        computeStats(px, b);

        boxes[best] = std::move(a);
        boxes.push_back(std::move(b));
    }
    return boxes;
}

int main(int argc, char** argv) {
    int target = (argc >= 2) ? atoi(argv[1]) : 16;
    const char* inPath = (argc >= 3) ? argv[2] : "input.ppm";
    const char* outPath = (argc >= 4) ? argv[3] : "median_cut_output.ppm";

    std::vector<Pixel> px;
    int w = 0, h = 0;
    if (!readPPM(inPath, px, w, h)) {
        fprintf(stderr, "读取输入失败: %s\n", inPath);
        return 1;
    }
    size_t N = px.size();
    std::vector<Pixel> quant = px; // 初始化为原始

    // 1) Median Cut 量化
    std::vector<Box> boxes = medianCut(px, target);
    // 建立 盒 -> 代表色
    std::vector<Pixel> palette;
    for (auto& b : boxes) {
        if (b.idx.empty()) continue;
        Pixel c;
        c.r = (unsigned char)(b.rsum / (long long)b.idx.size());
        c.g = (unsigned char)(b.gsum / (long long)b.idx.size());
        c.b = (unsigned char)(b.bsum / (long long)b.idx.size());
        palette.push_back(c);
        for (int i : b.idx) quant[i] = c;
    }

    // 2) 量化误差 MSE / PSNR
    double mseTotal = 0;
    for (size_t i = 0; i < N; i++) {
        double dr = (double)px[i].r - quant[i].r;
        double dg = (double)px[i].g - quant[i].g;
        double db = (double)px[i].b - quant[i].b;
        mseTotal += dr * dr + dg * dg + db * db;
    }
    mseTotal /= (double)(N * 3);
    double psnr = 10.0 * log10(255.0 * 255.0 / (mseTotal > 1e-12 ? mseTotal : 1e-12));

    // 3) 调色板利用率与去重
    std::vector<Pixel> uniq = palette;
    std::sort(uniq.begin(), uniq.end(), [](const Pixel& a, const Pixel& b){
        if (a.r != b.r) return a.r < b.r;
        if (a.g != b.g) return a.g < b.g;
        return a.b < b.b;
    });
    uniq.erase(std::unique(uniq.begin(), uniq.end(), [](const Pixel& a, const Pixel& b){
        return a.r == b.r && a.g == b.g && a.b == b.b;
    }), uniq.end());

    // 4) 朴素均匀量化对比（每通道只取高 k 位）
    //    取每通道 bit 数使总色数 (2^k)^3 尽量接近但不明显超过 target，公平对比
    int k = 1;
    while ((1 << (3 * (k + 1))) <= target && k < 7) k++;
    int step = 256 >> k;
    double mseUni = 0;
    for (size_t i = 0; i < N; i++) {
        int r = (px[i].r / step) * step + step / 2;
        int g = (px[i].g / step) * step + step / 2;
        int b = (px[i].b / step) * step + step / 2;
        double dr = (double)px[i].r - r;
        double dg = (double)px[i].g - g;
        double db = (double)px[i].b - b;
        mseUni += dr * dr + dg * dg + db * db;
    }
    mseUni /= (double)(N * 3);

    writePPM(outPath, quant, w, h);

    fprintf(stdout, "输入图像: %dx%d (%zu 像素)\n", w, h, N);
    fprintf(stdout, "目标调色板大小: %d\n", target);
    fprintf(stdout, "Median Cut 生成盒数: %zu\n", boxes.size());
    fprintf(stdout, "实际调色板大小: %zu\n", palette.size());
    fprintf(stdout, "去重后唯一颜色数: %zu\n", uniq.size());
    fprintf(stdout, "调色板利用率(唯一色/盒数): %.4f\n", (double)uniq.size() / (double)boxes.size());
    fprintf(stdout, "MedianCut MSE: %.4f  PSNR: %.2f dB\n", mseTotal, psnr);
    fprintf(stdout, "均匀量化 MSE: %.4f  (step=%d, %d 级/通道)\n", mseUni, step, 1 << k);
    fprintf(stdout, "MedianCut 相对均匀量化 MSE 改善: %.2f%%\n",
            100.0 * (1.0 - mseTotal / (mseUni > 1e-12 ? mseUni : 1e-12)));

    // 输出验证断言
    bool ok = true;
    if ((int)boxes.size() != target) { fprintf(stdout, "⚠ 盒数 != 目标\n"); ok = false; }
    if (palette.empty()) { fprintf(stdout, "❌ 调色板为空\n"); ok = false; }
    if (mseTotal < 0 || !std::isfinite(psnr)) { fprintf(stdout, "❌ MSE/PSNR 异常\n"); ok = false; }
    fprintf(stdout, ok ? "✅ 验证通过\n" : "❌ 验证失败\n");
    return ok ? 0 : 2;
}

// Poisson Disk Sampling (Bridson's Algorithm)
// Blue-noise point set generation on a 2D domain.
//
// Quantitative verification (NOT visual):
//  1. Minimum-distance constraint: every pair of samples must be >= r apart
//     (the defining property of Poisson disk sampling).
//  2. No overlap: all samples must lie inside [0,W)x[0,H).
//  3. Density/uniformity: divide domain into a coarse grid; count samples
//     per cell; chi-square uniformity test against expected uniform density.
//  4. Coverage ratio: compare achieved sample count against theoretical
//     hexagonal-packing upper bound (max packing density 0.9069).
//  5. Compare against naive rejection sampling (shows Bridson terminates)
//     and report speed + sample counts.

#include <vector>
#include <cmath>
#include <cstdio>
#include <random>
#include <algorithm>
#include <chrono>
#include <functional>

struct Point { double x, y; };

// grid cell index helpers
static inline int cell(double v, double cellsize) {
    return (int)std::floor(v / cellsize);
}

// Bridson's O(n) algorithm
std::vector<Point> poisson_disk(double W, double H, double r, int k, uint32_t seed) {
    double cellsize = r / std::sqrt(2.0);
    int nx = (int)std::ceil(W / cellsize) + 1;
    int ny = (int)std::ceil(H / cellsize) + 1;

    std::vector<int> grid(nx * ny, -1);
    std::vector<Point> points;
    std::vector<int> active; // indices into points

    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    auto add_point = [&](Point p) -> int {
        int idx = (int)points.size();
        points.push_back(p);
        active.push_back(idx);
        int gx = cell(p.x, cellsize);
        int gy = cell(p.y, cellsize);
        if (gx >= 0 && gx < nx && gy >= 0 && gy < ny)
            grid[gy * nx + gx] = idx;
        return idx;
    };

    // seed point
    add_point({W * uni(rng), H * uni(rng)});

    while (!active.empty()) {
        // pick a random active point
        int ai = (int)(uni(rng) * active.size());
        int pidx = active[ai];
        Point p = points[pidx];
        bool found = false;

        for (int it = 0; it < k && !found; ++it) {
            // random point in annulus [r, 2r]
            double ang = 2.0 * M_PI * uni(rng);
            double rad = r * (1.0 + uni(rng));
            Point q{p.x + rad * std::cos(ang), p.y + rad * std::sin(ang)};

            if (q.x < 0 || q.x >= W || q.y < 0 || q.y >= H) continue;

            int gx = cell(q.x, cellsize);
            int gy = cell(q.y, cellsize);

            bool ok = true;
            for (int gyy = gy - 2; gyy <= gy + 2 && ok; ++gyy) {
                for (int gxx = gx - 2; gxx <= gx + 2; ++gxx) {
                    if (gxx < 0 || gxx >= nx || gyy < 0 || gyy >= ny) continue;
                    int nidx = grid[gyy * nx + gxx];
                    if (nidx == -1) continue;
                    Point np = points[nidx];
                    double dx = np.x - q.x, dy = np.y - q.y;
                    if (dx * dx + dy * dy < r * r) { ok = false; break; }
                }
            }
            if (ok) { add_point(q); found = true; }
        }

        if (!found) {
            // remove from active list (swap-and-pop)
            active[ai] = active.back();
            active.pop_back();
        }
    }
    return points;
}

// naive rejection sampling (for comparison)
std::vector<Point> rejection_sampling(double W, double H, double r, uint32_t seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    std::vector<Point> pts;
    double max_attempts = 500000;
    for (double a = 0; a < max_attempts; ++a) {
        Point q{W * uni(rng), H * uni(rng)};
        bool ok = true;
        for (auto& p : pts) {
            double dx = p.x - q.x, dy = p.y - q.y;
            if (dx * dx + dy * dy < r * r) { ok = false; break; }
        }
        if (ok) pts.push_back(q);
    }
    return pts;
}

double min_pair_distance(const std::vector<Point>& pts, double /*W*/, double /*H*/) {
    double best = 1e18;
    for (size_t i = 0; i < pts.size(); ++i) {
        for (size_t j = i + 1; j < pts.size(); ++j) {
            double dx = pts[i].x - pts[j].x, dy = pts[i].y - pts[j].y;
            best = std::min(best, std::sqrt(dx * dx + dy * dy));
        }
    }
    return best;
}

double in_bounds_frac(const std::vector<Point>& pts, double W, double H) {
    int bad = 0;
    for (auto& p : pts)
        if (p.x < 0 || p.x >= W || p.y < 0 || p.y >= H) ++bad;
    return 1.0 - (double)bad / pts.size();
}

// chi-square uniformity statistic
double chi_square_uniform(const std::vector<Point>& pts, double W, double H, int cells) {
    int ncell = cells * cells;
    std::vector<int> cnt(ncell, 0);
    for (auto& p : pts) {
        int cx = std::min(cells - 1, (int)(p.x / W * cells));
        int cy = std::min(cells - 1, (int)(p.y / H * cells));
        cnt[cy * cells + cx]++;
    }
    double expected = (double)pts.size() / ncell;
    double chi2 = 0;
    for (int c : cnt) {
        double d = c - expected;
        chi2 += d * d / expected;
    }
    return chi2;
}

int main() {
    const double W = 100.0, H = 100.0;
    const double r = 4.0;
    const int k = 30;
    double area = W * H;

    // theoretical max samples under hexagonal packing
    double hex_cell_area = (std::sqrt(3.0) / 2.0) * r * r; // per-point area in hex packing
    double hex_max = area / hex_cell_area;

    auto t0 = std::chrono::high_resolution_clock::now();
    auto pts = poisson_disk(W, H, r, k, 12345);
    auto t1 = std::chrono::high_resolution_clock::now();
    double bridson_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    auto t2 = std::chrono::high_resolution_clock::now();
    auto rej = rejection_sampling(W, H, r, 12345);
    auto t3 = std::chrono::high_resolution_clock::now();
    double rej_ms = std::chrono::duration<double, std::milli>(t3 - t2).count();

    double min_dist = min_pair_distance(pts, W, H);
    double frac_in = in_bounds_frac(pts, W, H);
    double chi2 = chi_square_uniform(pts, W, H, 10);
    double coverage = (double)pts.size() / hex_max;

    // write PPM for archival (visualization still generated, but verdict is numeric)
    {
        int width = 400, height = 400;
        std::vector<unsigned char> img(width * height * 3, 255);
        // draw points as small disks
        for (auto& p : pts) {
            int cx = (int)(p.x / W * width);
            int cy = (int)(p.y / H * height);
            for (int dy = -6; dy <= 6; ++dy)
                for (int dx = -6; dx <= 6; ++dx) {
                    int px = cx + dx, py = cy + dy;
                    if (px < 0 || px >= width || py < 0 || py >= height) continue;
                    if (dx * dx + dy * dy > 36) continue;
                    int o = (py * width + px) * 3;
                    img[o] = img[o + 1] = img[o + 2] = 0;
                }
        }
        FILE* f = fopen("poisson_disk_output.ppm", "wb");
        fprintf(f, "P6\n%d %d\n255\n", width, height);
        fwrite(img.data(), 1, img.size(), f);
        fclose(f);
    }

    printf("== Poisson Disk Sampling (Bridson) Results ==\n");
    printf("domain          : %.0f x %.0f\n", W, H);
    printf("min separation r: %.2f\n", r);
    printf("k (candidates)  : %d\n", k);
    printf("bridson samples : %zu\n", pts.size());
    printf("rejection samp  : %zu\n", rej.size());
    printf("bridson time    : %.2f ms\n", bridson_ms);
    printf("rejection time  : %.2f ms\n", rej_ms);
    printf("--------------------------------------------\n");
    printf("min pair dist   : %.4f  (must be >= %.2f)\n", min_dist, r);
    printf("in-bounds frac  : %.4f  (must be 1.0)\n", frac_in);
    printf("chi2 uniformity : %.2f  (df=99, p that high ~ small)\n", chi2);
    printf("coverage ratio  : %.4f  (hex packing max = 1.0)\n", coverage);
    printf("hex theoretical : %.1f samples\n", hex_max);

    // quantitative pass/fail
    bool ok = true;
    if (min_dist < r - 1e-9) { printf("FAIL: min distance violated\n"); ok = false; }
    if (frac_in < 0.999999)  { printf("FAIL: out-of-bounds samples\n"); ok = false; }
    if (pts.empty())         { printf("FAIL: no samples\n"); ok = false; }
    // coverage should be reasonably dense (> 40% of hex packing)
    if (coverage < 0.40)     { printf("FAIL: coverage too low\n"); ok = false; }
    if (coverage > 1.02)     { printf("FAIL: coverage > theoretical max (bug)\n"); ok = false; }

    printf("--------------------------------------------\n");
    printf("%s\n", ok ? "VERDICT: PASS" : "VERDICT: FAIL");
    return ok ? 0 : 1;
}

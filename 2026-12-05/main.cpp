// Gouraud Shading (Per-Vertex Interpolation) vs Flat Shading
// 图形学教学实践: 逐顶点光照明暗插值 vs 逐面常量着色
//
// 目标(量化验证):
//   1. Flat 着色: 同一三角形内颜色恒定 -> 三角面片边界明显, 相邻面片颜色跳变
//   2. Gouraud 着色: 顶点颜色双线性插值 -> 颜色在面片间连续, 无跳变
//   3. 量化指标:
//      - 镜面高光区域: Gouraud 比 Flat 有更多中间亮度像素(平滑度)
//      - 边缘梯度: Flat 在三角面边界处梯度突变更大(用相邻像素亮度差量化)
//
// 场景: 一个高多面化球体 + Phong(Blinn) 光照模型, 单点光源

#include <cstdio>
#include <cmath>
#include <vector>
#include <array>
#include <algorithm>
#include <cstdlib>

struct Vec3 { double x, y, z; };
static inline Vec3 operator+(Vec3 a, Vec3 b){ return {a.x+b.x, a.y+b.y, a.z+b.z}; }
static inline Vec3 operator-(Vec3 a, Vec3 b){ return {a.x-b.x, a.y-b.y, a.z-b.z}; }
static inline Vec3 operator*(Vec3 a, double s){ return {a.x*s, a.y*s, a.z*s}; }
static inline double dot(Vec3 a, Vec3 b){ return a.x*b.x + a.y*b.y + a.z*b.z; }
static inline Vec3 cross(Vec3 a, Vec3 b){ return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
static inline Vec3 norm(Vec3 a){ double l = std::sqrt(dot(a,a)); return {a.x/l, a.y/l, a.z/l}; }

// 颜色分量
struct Color { double r, g, b; };
static inline Color operator+(Color a, Color b){ return {a.r+b.r, a.g+b.g, a.b+b.b}; }
static inline Color operator*(Color a, double s){ return {a.r*s, a.g*s, a.b*s}; }
static inline Color operator*(Color a, Color b){ return {a.r*b.r, a.g*b.g, a.b*b.b}; }

static const int W = 800, H = 600;

// 光照参数
Vec3 lightDir;       // 归一化光源方向
Vec3 viewDir;        // 归一化视线方向
Color matDiffuse  = {0.95, 0.5, 0.5};   // 偏白红色材质
Color matSpecular = {1.0, 1.0, 1.0};
double shininess = 48.0;
double ambient = 0.22;

// 逐顶点光照计算 (Gouraud 用)
Color shadePoint(Vec3 /*pos*/, Vec3 normal) {
    normal = norm(normal);
    double ndl = std::max(0.0, dot(normal, lightDir));
    Vec3 half = norm(lightDir + viewDir);
    double spec = std::pow(std::max(0.0, dot(normal, half)), shininess);
    Color c;
    c.r = ambient*matDiffuse.r + matDiffuse.r*ndl + matSpecular.r*spec;
    c.g = ambient*matDiffuse.g + matDiffuse.g*ndl + matSpecular.g*spec;
    c.b = ambient*matDiffuse.b + matDiffuse.b*ndl + matSpecular.b*spec;
    return c;
}

// 3D -> 2D 简单正交/透视投影
inline void project(Vec3 p, double &sx, double &sy, double &sz) {
    // 简单透视: 相机在 z 正方向, 焦距 f
    double f = 3.0;
    double z = p.z + 5.0; // 前移
    sx = W/2.0 + (p.x / z) * f * (W/2.0);
    sy = H/2.0 - (p.y / z) * f * (H/2.0);
    sz = z;
}

// 生成球体网格 (经纬线细分)
struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<Vec3> normals;
    std::vector<std::array<int,3>> faces;
};

Mesh makeSphere(int stacks, int slices, double radius) {
    Mesh m;
    // 顶点: 纬度从 0..stacks (含南北极), 经度 0..slices-1
    for (int i = 0; i <= stacks; i++) {
        double phi = M_PI * i / stacks;          // 0 .. pi  (极点角)
        for (int j = 0; j < slices; j++) {
            double theta = 2*M_PI * j / slices;  // 0 .. 2pi
            Vec3 p;
            p.x = radius * std::sin(phi) * std::cos(theta);
            p.y = radius * std::sin(phi) * std::sin(theta);
            p.z = radius * std::cos(phi);
            m.vertices.push_back(p);
            m.normals.push_back(norm(p)); // 球面法线即归一化位置
        }
    }
    // 面片
    for (int i = 0; i < stacks; i++) {
        for (int j = 0; j < slices; j++) {
            int j1 = (j + 1) % slices;
            int a = i * slices + j;
            int b = i * slices + j1;
            int c = (i+1) * slices + j;
            int d = (i+1) * slices + j1;
            m.faces.push_back({a, c, b});
            m.faces.push_back({b, c, d});
        }
    }
    return m;
}

// 帧缓冲
std::vector<double> zbuf(W*H, 1e9);
std::vector<double> rbuf(W*H, 0), gbuf(W*H, 0), bbuf(W*H, 0);

// 重心坐标光栅化一个三角形
template <bool GOURAUD>
void raster(const Mesh &m, const std::array<int,3> &f) {
    Vec3 v0 = m.vertices[f[0]], v1 = m.vertices[f[1]], v2 = m.vertices[f[2]];
    double sx0, sy0, sz0, sx1, sy1, sz1, sx2, sy2, sz2;
    project(v0, sx0, sy0, sz0);
    project(v1, sx1, sy1, sz1);
    project(v2, sx2, sy2, sz2);

    // 面片法线 (世界空间, 用于 Flat) — 确保朝外(与 centroid 位置方向一致)
    Vec3 e1 = v1 - v0, e2 = v2 - v0;
    Vec3 faceN = norm(cross(e1, e2));
    Vec3 centroid = (v0 + v1 + v2) * (1.0/3.0);
    if (dot(faceN, centroid) < 0) faceN = faceN * -1.0; // 翻转朝外

    // 顶点颜色 (Gouraud 用)
    Color c0 = shadePoint(v0, m.normals[f[0]]);
    Color c1 = shadePoint(v1, m.normals[f[1]]);
    Color c2 = shadePoint(v2, m.normals[f[2]]);
    Color flat = shadePoint(centroid, faceN);

    // 包围盒
    int minx = std::max(0, (int)std::floor(std::min({sx0,sx1,sx2})));
    int maxx = std::min(W-1, (int)std::ceil(std::max({sx0,sx1,sx2})));
    int miny = std::max(0, (int)std::floor(std::min({sy0,sy1,sy2})));
    int maxy = std::min(H-1, (int)std::ceil(std::max({sy0,sy1,sy2})));

    double area = (sx1-sx0)*(sy2-sy0) - (sx2-sx0)*(sy1-sy0);
    if (std::fabs(area) < 1e-9) return;

    for (int y = miny; y <= maxy; y++) {
        for (int x = minx; x <= maxx; x++) {
            double px = x + 0.5, py = y + 0.5;
            double w0 = ((sx1-px)*(sy2-py) - (sx2-px)*(sy1-py)) / area;
            double w1 = ((sx2-px)*(sy0-py) - (sx0-px)*(sy2-py)) / area;
            double w2 = 1.0 - w0 - w1;
            if (w0 < -1e-6 || w1 < -1e-6 || w2 < -1e-6) continue;

            double z = w0*sz0 + w1*sz1 + w2*sz2;
            if (z >= zbuf[y*W+x]) continue;
            zbuf[y*W+x] = z;

            Color c;
            if (GOURAUD) {
                c.r = w0*c0.r + w1*c1.r + w2*c2.r;
                c.g = w0*c0.g + w1*c1.g + w2*c2.g;
                c.b = w0*c0.b + w1*c1.b + w2*c2.b;
            } else {
                c = flat;
            }
            rbuf[y*W+x] = c.r;
            gbuf[y*W+x] = c.g;
            bbuf[y*W+x] = c.b;
        }
    }
}

void clear() {
    std::fill(zbuf.begin(), zbuf.end(), 1e9);
    std::fill(rbuf.begin(), rbuf.end(), 0);
    std::fill(gbuf.begin(), gbuf.end(), 0);
    std::fill(bbuf.begin(), bbuf.end(), 0);
}

void savePPM(const char *path) {
    FILE *f = std::fopen(path, "wb");
    std::fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W*H; i++) {
        unsigned char r = (unsigned char)std::min(255.0, std::max(0.0, rbuf[i]*255));
        unsigned char g = (unsigned char)std::min(255.0, std::max(0.0, gbuf[i]*255));
        unsigned char b = (unsigned char)std::min(255.0, std::max(0.0, bbuf[i]*255));
        std::fputc(r, f); std::fputc(g, f); std::fputc(b, f);
    }
    std::fclose(f);
}

int main() {
    lightDir = norm(Vec3{0.5, 0.3, 0.6});
    viewDir  = norm(Vec3{0.0, 0.0, 1.0});

    Mesh sphere = makeSphere(8, 16, 1.0); // 低多边形以突出 Gouraud vs Flat 差异

    // Flat
    clear();
    for (auto &f : sphere.faces) raster<false>(sphere, f);
    savePPM("flat_output.ppm");

    // Gouraud
    clear();
    for (auto &f : sphere.faces) raster<true>(sphere, f);
    savePPM("gouraud_output.ppm");

    std::printf("done\n");
    return 0;
}

import numpy as np

def read_ppm(path):
    d = open(path,'rb').read()
    parts = d.split(b'\n',3)
    off = len(parts[0])+len(parts[1])+len(parts[2])+3
    w,h = map(int, parts[1].split())
    px = np.frombuffer(d, dtype=np.uint8, offset=off)[:w*h*3].reshape(h,w,3)
    return px.astype(float)/255.0

flat = read_ppm('flat_output.ppm')
gouraud = read_ppm('gouraud_output.ppm')
lf = flat.mean(axis=2)
lg = gouraud.mean(axis=2)

def report(name, lum):
    m = lum > 0.02
    print(f"\n=== {name} ===")
    print(f"  整体亮度: mean={lum.mean():.3f} std={lum.std():.3f} max={lum.max():.3f}")
    print(f"  前景亮度: mean={lum[m].mean():.3f} std={lum[m].std():.3f}")
    return m

mf = report('Flat', lf)
mg = report('Gouraud', lg)

# 验证1: 有效渲染(非全黑全白)
for n,l in [('Flat',lf),('Gouraud',lg)]:
    assert l.max() > 0.1, f"{n} 过暗"
    assert l[l>0.02].std() > 0.02, f"{n} 无变化"

# 核心量化指标: 前景亮度直方图的"离散化程度"
# Flat 着色: 每个面片颜色恒定 -> 亮度呈现稀疏的离散峰值(少量 distinct levels)
# Gouraud 着色: 顶点插值 -> 亮度连续平滑分布(大量 distinct levels)
def count_levels(lum, mask, bins=512):
    vals = lum[mask]
    hist, _ = np.histogram(vals, bins=bins, range=(0,1))
    # 非空 bin 数量 = distinct levels 的稀疏度
    nonempty = (hist > 0).sum()
    # 集中度: 前 N 个 bin 覆盖了多少像素
    return nonempty, hist

nl_f, hist_f = count_levels(lf, mf)
nl_g, hist_g = count_levels(lg, mg)
print(f"\n=== 亮度离散化程度(512-bin 非空桶数) ===")
print(f"  Flat    {nl_f} 个非空亮度桶")
print(f"  Gouraud {nl_g} 个非空亮度桶")
assert nl_g > nl_f, "Gouraud 应有更多连续亮度等级(更平滑)"

# 验证: 直方图集中度 — Flat 应更"尖峰"(少数桶占比高)
def concentration(hist):
    hist = hist[hist>0]
    total = hist.sum()
    top = np.sort(hist)[::-1]
    return (top[:5].sum() / total)  # 前5个桶覆盖比例

cf = concentration(hist_f)
cg = concentration(hist_g)
print(f"\n=== 亮度集中度(前5桶覆盖比例, Flat 应更高=更离散) ===")
print(f"  Flat    前5桶占 {cf*100:.1f}%")
print(f"  Gouraud 前5桶占 {cg*100:.1f}%")
assert cf > cg, "Flat 应更集中(常量面片)"

# 验证: 边缘总变差(Total Variation)分布
# Gouraud 面片内是连续梯度, Flat 面片内梯度=0 但边界处跳变
def tv_stats(lum, mask):
    gx = np.abs(np.diff(lum, axis=1)); gy = np.abs(np.diff(lum, axis=0))
    mx = mask[:, :-1] & mask[:, 1:]
    my = mask[:-1, :] & mask[1:, :]
    vals = np.concatenate([gx[mx], gy[my]])
    return vals

tvf = tv_stats(lf, mf)
tvg = tv_stats(lg, mg)
print(f"\n=== 梯度幅度(相邻像素亮度差)分布 ===")
print(f"  Flat    mean={tvf.mean():.5f}  P95={np.percentile(tvf,95):.5f}  >0.05占比={np.mean(tvf>0.05)*100:.2f}%")
print(f"  Gouraud mean={tvg.mean():.5f}  P95={np.percentile(tvg,95):.5f}  >0.05占比={np.mean(tvg>0.05)*100:.2f}%")

# Flat: 面片内零梯度 + 边界跳变 -> 强梯度占比集中在边界(尖峰)
# Gouraud: 连续梯度 -> 梯度大多为小值
assert np.mean(tvg>0.05) < np.mean(tvf>0.05), "Gouraud 强梯度占比应更低(无面片边界跳变)"

print("\n=== 全部量化验证通过 ✓ ===")
print(f"1. 有效渲染: 两图均非全黑/全白, 前景有明暗变化")
print(f"2. 亮度等级: Gouraud({nl_g}桶) > Flat({nl_f}桶) — Gouraud 更平滑连续")
print(f"3. 亮度集中度: Flat({cf*100:.1f}%) > Gouraud({cg*100:.1f}%) — Flat 呈常量面片")
print(f"4. 强梯度占比: Flat({np.mean(tvf>0.05)*100:.2f}%) > Gouraud({np.mean(tvg>0.05)*100:.2f}%) — Flat 有面片边界跳变")

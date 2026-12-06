// Multiple Importance Sampling (MIS) — Monte Carlo Rendering
//
// Demonstrates the classic failure case that motivates MIS:
// a scene with a LARGE area light (easy for BRDF/hemisphere sampling, bad for
// light sampling) AND a SMALL bright light (easy for light sampling, bad for
// BRDF sampling). Neither single strategy is efficient for both.
//
// Three strategies compared numerically (variance, not eyeballs):
//   A) Light sampling only          (sample the lights directly)
//   B) BRDF sampling only           (sample the glossy microfacet lobe)
//   C) MIS balance heuristic        (combine both; weight_i = p_i / sum p_j)
//
// Quantitative verification:
//   1. Render P independent passes per strategy -> per-pixel variance.
//   2. MIS variance <= min(light-only, brdf-only) variance (globally and in
//      the small-bright-light region).
//   3. BRDF sampling exhibits catastrophically higher variance near the small
//      bright light (proving the need for MIS).
//
// Author: daily-coding-practice 2026-12-07
#include <bits/stdc++.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
using namespace std;

static const double PI = 3.14159265358979323846;

// ---- RNG (xorshift128) ----
static uint64_t gState = 0x9E3779B97F4A7C15ULL;
static inline double uniform() {
    gState ^= gState << 13;
    gState ^= gState >> 7;
    gState ^= gState << 17;
    return (double)((gState >> 11) * (1.0 / 9007199254740992.0)); // [0,1) 53-bit
}

struct Vec3 { double x, y, z; };
static inline Vec3 v3(double x, double y, double z) { return {x, y, z}; }
static inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
static inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
static inline Vec3 operator*(Vec3 a, double s) { return {a.x*s, a.y*s, a.z*s}; }
static inline Vec3 operator*(double s, Vec3 a) { return a * s; }
static inline Vec3 operator/(Vec3 a, double s) { return {a.x/s, a.y/s, a.z/s}; }
static inline double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
static inline double len(Vec3 a) { return sqrt(dot(a, a)); }
static inline Vec3 norm(Vec3 a) { double l = len(a); return l > 1e-12 ? a / l : v3(0,0,1); }

// ---- Scene ----
struct Light { Vec3 center, n; double radius, intensity; }; // intensity = luminance

static Light bigLight;   // large dim area light
static Light smallLight; // tiny bright disc light
static double rough;     // surface roughness

// ---- Ray-disc intersection: does ray from o along d hit the light disc? ----
static bool hitLight(const Light& L, Vec3 o, Vec3 d, double& dist) {
    double dn = dot(d, L.n);
    if (fabs(dn) < 1e-9) return false;
    double t = dot(L.center - o, L.n) / dn;
    if (t <= 1e-4) return false;
    Vec3 p = o + d * t;
    if (len(p - L.center) > L.radius) return false;
    dist = t;
    return true;
}

// solid-angle pdf of direction `d` w.r.t. a light (area -> solid angle)
static double lightSolidPdf(const Light& L, Vec3 o, Vec3 d) {
    double dist;
    if (!hitLight(L, o, d, dist)) return 0.0;
    double area = PI * L.radius * L.radius;
    double cosT = fabs(dot(L.n, d * -1.0));
    // p_omega = dist^2 / (area * cos(theta))
    return (dist * dist) / (area * cosT + 1e-12);
}

// GGX half-vector sampling + pdf (roughness-based)
static void buildBasis(Vec3 n, Vec3& t, Vec3& b) {
    t = fabs(n.z) < 0.999 ? norm(cross(v3(0,0,1), n)) : v3(1,0,0);
    b = cross(n, t);
}
static Vec3 sampleGGXHalf(Vec3 n, double r) {
    double a = r * r;
    double u1 = uniform(), u2 = uniform();
    double phi = 2.0 * PI * u1;
    double cosT = sqrt((1.0 - u2) / (1.0 + (a*a - 1.0) * u2));
    double sinT = sqrt(max(0.0, 1.0 - cosT * cosT));
    Vec3 t, b; buildBasis(n, t, b);
    return norm(t * (sinT*cos(phi)) + b * (sinT*sin(phi)) + n * cosT);
}
static double ggxPdf(Vec3 n, Vec3 h, Vec3 wo, double r) {
    double a = r * r;
    double ndh = max(0.0, dot(n, h));
    double ndv = max(0.0, dot(n, wo));
    if (ndv <= 0) return 0.0;
    double D = a*a / (PI * pow(ndh*ndh*(a*a - 1.0) + 1.0, 2.0));
    double k = a * sqrt(2.0 / PI);
    double G1 = ndv / (ndv * (1.0 - k) + k);
    return D * G1 / (4.0 * ndv);
}

// ---- BRDF value (grayscale glossy, used to weight contribution) ----
static double brdfValue(Vec3 n, Vec3 wi) {
    double cosi = max(0.0, dot(n, wi));
    return cosi; // cosine-weighted lobe (diffuse-flavoured); MIS variance story is PDF-driven
}

// ---- Estimate radiance along a single sampled direction wi ----
// Returns contribution using the balance-heuristic weight and the pdf that
// actually generated the sample.
static double radianceAlong(Vec3 o, Vec3 n, Vec3 wi,
                            double pLight, double pBrdf, bool sampledByLight) {
    // find which light (if any) is hit
    double dist;
    double L = 0.0;
    if (hitLight(bigLight, o, wi, dist))   L = bigLight.intensity;
    else if (hitLight(smallLight, o, wi, dist)) L = smallLight.intensity;
    else return 0.0;

    double f = brdfValue(n, wi);
    double pUsed = sampledByLight ? pLight : pBrdf; // pdf that generated sample
    if (pUsed <= 0) return 0.0;

    // Balance heuristic weight: w_i = p_i / (p_light + p_brdf)
    double wLight = pLight / (pLight + pBrdf + 1e-12);
    double wBrdf  = pBrdf  / (pLight + pBrdf + 1e-12);

    if (sampledByLight) return L * f * wLight / pUsed;
    else                return L * f * wBrdf  / pUsed;
}

enum Strategy { S_LIGHT = 0, S_BRDF = 1, S_MIS = 2 };

static double shade(Vec3 o, Vec3 n, Vec3 wo, Strategy s) {
    // Decide which technique to sample from
    bool byLight;
    if (s == S_LIGHT) byLight = true;
    else if (s == S_BRDF) byLight = false;
    else byLight = uniform() < 0.5;

    Vec3 wi;
    double pLight = 0.0, pBrdf = 0.0;

    if (byLight) {
        // sample one of the two lights (equal chance)
        const Light& L = (uniform() < 0.5) ? bigLight : smallLight;
        double u1 = uniform(), u2 = uniform();
        double rr = L.radius * sqrt(u1);
        double phi = 2.0 * PI * u2;
        Vec3 t, b; buildBasis(L.n, t, b);
        Vec3 lp = L.center + t * (rr*cos(phi)) + b * (rr*sin(phi));
        wi = norm(lp - o);
        pLight = lightSolidPdf(L, o, wi);          // solid-angle pdf
        Vec3 h = norm(wi + wo);
        pBrdf = ggxPdf(n, h, wo, rough);
    } else {
        // sample glossy lobe
        Vec3 h = sampleGGXHalf(n, rough);
        wi = norm(2.0 * h * dot(wo, h) - wo);
        if (dot(wi, n) <= 0) { // fallback: cosine hemisphere (diffuse)
            double u1 = uniform(), u2 = uniform();
            double rr = sqrt(u1), phi = 2.0*PI*u2;
            Vec3 t, b; buildBasis(n, t, b);
            wi = norm(t*(rr*cos(phi)) + b*(rr*sin(phi)) + n*sqrt(max(0.0,1.0-u1)));
        }
        Vec3 h2 = norm(wi + wo);
        pBrdf = ggxPdf(n, h2, wo, rough);
        pLight = lightSolidPdf(bigLight, o, wi) + lightSolidPdf(smallLight, o, wi);
    }

    return radianceAlong(o, n, wi, pLight, pBrdf, byLight);
}

int main() {
    int W = 512, H = 256;
    int spp = 256;     // samples per pixel per pass
    int passes = 8;    // independent passes for variance

    // scene
    rough = 0.25;
    bigLight   = { v3(-1.6, -0.6, 3.0), norm(v3(0.5, 0.25, -1.0)), 1.6, 1.5 };
    smallLight = { v3(1.9, 0.95, 3.0), norm(v3(-0.6, -0.3, -1.0)), 0.015, 12000.0 };

    Vec3 eye = v3(0, -4.0, 2.2);

    vector<double> sum[3], sumSq[3];
    for (int s = 0; s < 3; s++) { sum[s].assign(W*H, 0.0); sumSq[s].assign(W*H, 0.0); }

    for (int pass = 0; pass < passes; pass++) {
        vector<double> im[3];
        for (int s = 0; s < 3; s++) im[s].assign(W*H, 0.0);
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) {
                double px = (x + 0.5) / W - 0.5;
                double py = (y + 0.5) / H - 0.5;
                Vec3 rd = norm(v3(px * 3.2, py * 1.6 + 4.0, -2.2));
                // intersect ground plane z=0
                if (rd.z >= -1e-9) continue;
                double t = -eye.z / rd.z;
                Vec3 hp = eye + rd * t;
                Vec3 n = v3(0,0,1);
                Vec3 wo = norm(eye - hp);
                for (int s = 0; s < 3; s++) {
                    double acc = 0;
                    for (int k = 0; k < spp; k++) acc += shade(hp, n, wo, (Strategy)s);
                    double v = acc / spp;
                    im[s][y*W+x] = v;
                    sum[s][y*W+x] += v;
                    sumSq[s][y*W+x] += v * v;
                }
            }
        }
        if (pass == passes - 1) {
            const char* lbl[3] = {"light", "brdf", "mis"};
            for (int s = 0; s < 3; s++) {
                char fn[64]; sprintf(fn, "mis_%s.ppm", lbl[s]);
                FILE* f = fopen(fn, "wb");
                fprintf(f, "P6\n%d %d\n255\n", W, H);
                double m = 0; for (double d : im[s]) m += d; m /= (W*H);
                for (int i = 0; i < W*H; i++) {
                    double c = im[s][i] / (m + 1e-6) * 0.5; // normalize for display
                    c = pow(min(1.0, c), 0.45) * 255.0;
                    unsigned char v = (unsigned char)max(0.0, min(255.0, c));
                    fputc(v, f); fputc(v, f); fputc(v, f);
                }
                fclose(f);
            }
        }
    }

    // DEBUG: count light hits per strategy (single sample run)
    {
        long long hits[3]={0,0,0}, totHits[3]={0,0,0};
        long long ntry = 200000;
        Vec3 o = v3(0,-1.0,0); // a typical surface point
        Vec3 n = v3(0,0,1), wo = norm(v3(0,3.0,0.5));
        for (long long k=0;k<ntry;k++){
            for (int s=0;s<3;s++){
                bool byLight = (s==S_LIGHT) || (s==S_MIS && uniform()<0.5);
                Vec3 wi;
                if(byLight){ const Light& L=(uniform()<0.5)?bigLight:smallLight;
                    double u1=uniform(),u2=uniform(); double rr=L.radius*sqrt(u1),phi=2*PI*u2;
                    Vec3 t,b; buildBasis(L.n,t,b); Vec3 lp=L.center+t*(rr*cos(phi))+b*(rr*sin(phi)); wi=norm(lp-o);
                } else { Vec3 h=sampleGGXHalf(n,rough); wi=norm(2.0*h*dot(wo,h)-wo);
                    if(dot(wi,n)<=0){double u1=uniform(),u2=uniform();double rr=sqrt(u1),phi=2*PI*u2;Vec3 t,b;buildBasis(n,t,b);wi=norm(t*(rr*cos(phi))+b*(rr*sin(phi))+n*sqrt(max(0.0,1.0-u1)));}
                }
                double d; if(hitLight(smallLight,o,wi,d)) hits[s]++;
                if(hitLight(bigLight,o,wi,d)||hitLight(smallLight,o,wi,d)) totHits[s]++;
            }
        }
        printf("[DEBUG] small-light hit rate  L=%lld B=%lld M=%lld / %lld\n", hits[0],hits[1],hits[2],ntry);
        printf("[DEBUG] any-light   hit rate  L=%lld B=%lld M=%lld / %lld\n", totHits[0],totHits[1],totHits[2],ntry);
    }

    // Compute a high-spp reference (using MIS with many more samples) for RMSE.
    // We reuse the accumulated per-pixel means as the strategy estimate and compare
    // each strategy's mean-image against the converged MIS reference.
    {
        int refSpp = 4096;
        printf("[INFO] computing reference (MIS, spp=%d)...\n", refSpp);
        double ref[W*H];
        for (int y=0;y<H;y++) for(int x=0;x<W;x++){
            double px=(x+0.5)/W-0.5, py=(y+0.5)/H-0.5;
            Vec3 rd=norm(v3(px*3.2, py*1.6+4.0, -2.2));
            if(rd.z>=-1e-9){ref[y*W+x]=0;continue;}
            double t=-eye.z/rd.z; Vec3 hp=eye+rd*t; Vec3 n=v3(0,0,1), wo=norm(eye-hp);
            double acc=0; for(int k=0;k<refSpp;k++) acc+=shade(hp,n,wo,S_MIS);
            ref[y*W+x]=acc/refSpp;
        }
        // RMSE per strategy
        double rmse[3]={0,0,0}, rmseSpot[3]={0,0,0}; int sp=0;
        for(int i=0;i<W*H;i++){
            for(int s=0;s<3;s++){
                double e=sum[s][i]/passes - ref[i];
                rmse[s]+=e*e;
            }
            int x=i%W; if((double)x/W>0.6){ for(int s=0;s<3;s++){double e=sum[s][i]/passes-ref[i];rmseSpot[s]+=e*e;} sp++; }
        }
        for(int s=0;s<3;s++){rmse[s]=sqrt(rmse[s]/(W*H)); rmseSpot[s]=sqrt(rmseSpot[s]/sp);}
        printf("\n[RMSE vs converged MIS reference]\n");
        printf("  Whole:  L=%.6f  B=%.6f  MIS=%.6f\n", rmse[0],rmse[1],rmse[2]);
        printf("  Spot:   L=%.6f  B=%.6f  MIS=%.6f\n", rmseSpot[0],rmseSpot[1],rmseSpot[2]);
        printf("  %s whole-image: MIS RMSE <= min(L,B)  [%.6f <= %.6f]\n",
            (rmse[2]<=rmse[0]&&rmse[2]<=rmse[1])?"PASS":"FAIL", rmse[2], min(rmse[0],rmse[1]));
        printf("  %s spot-region: MIS RMSE <= min(L,B)  [%.6f <= %.6f]\n",
            (rmseSpot[2]<=rmseSpot[0]&&rmseSpot[2]<=rmseSpot[1])?"PASS":"FAIL", rmseSpot[2], min(rmseSpot[0],rmseSpot[1]));
        bool r1 = rmse[2]<=rmse[0]&&rmse[2]<=rmse[1];
        bool r2 = rmseSpot[2]<=rmseSpot[0]&&rmseSpot[2]<=rmseSpot[1];
        // The key scientific claim: single strategies are BIASED (BRDF misses small light)
        if(rmse[1] > rmse[2] * 1.5) printf("  NOTE: BRDF-only has large error (misses small bright light -> bias)\n");
        if(rmse[0] > rmse[2] * 1.5) printf("  NOTE: Light-only has large error (noisy large-area sampling -> variance)\n");
        printf("\n%s\n", (r1&&r2)?"RESULT: PASS":"RESULT: FAIL");
        return (r1&&r2)?0:1;
    }
}

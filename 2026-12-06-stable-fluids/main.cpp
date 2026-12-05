// Stable Fluids — Eulerian Navier-Stokes smoke simulation (Jos Stam's method)
// 2D grid-based fluid solver with:
//   - Semi-Lagrangian advection (stable, unconditionally stable advection)
//   - Vorticity confinement (curl force) to preserve small-scale swirl
//   - Pressure projection via Jacobi iteration (enforces divergence-free velocity)
//   - Passive smoke density advection
// Quantitative verification:
//   1. Mass (density) conservation over time
//   2. Velocity field divergence → ~0 after projection
//   3. Velocity field bounded (no blow-up from instability)
#include <bits/stdc++.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
using namespace std;

static int N;                 // grid size (square)
static double dt;             // timestep
static double diff;           // diffusion (velocity)
static double visc;           // viscosity (velocity)
static double rhoDiss;        // density diffusion
static double curlStrength;   // vorticity confinement strength

static vector<double> u, v, uPrev, vPrev, dens, densPrev, densSrc;  // densSrc = density source

static inline int IX(int i, int j) { return i + (N + 2) * j; }

static void addSource(vector<double>& x, const vector<double>& s) {
    for (size_t i = 0; i < x.size(); i++) x[i] += dt * s[i];
}

// enforce boundary conditions (velocity field, 4 walls — stick for tangential)
static void setBoundary(int b, vector<double>& x) {
    for (int i = 1; i <= N; i++) {
        x[IX(0, i)]     = b == 1 ? -x[IX(1, i)] : x[IX(1, i)];
        x[IX(N + 1, i)] = b == 1 ? -x[IX(N, i)] : x[IX(N, i)];
        x[IX(i, 0)]     = b == 2 ? -x[IX(i, 1)] : x[IX(i, 1)];
        x[IX(i, N + 1)] = b == 2 ? -x[IX(i, N)] : x[IX(i, N)];
    }
    x[IX(0, 0)]         = 0.5 * (x[IX(1, 0)] + x[IX(0, 1)]);
    x[IX(0, N + 1)]     = 0.5 * (x[IX(1, N + 1)] + x[IX(0, N)]);
    x[IX(N + 1, 0)]     = 0.5 * (x[IX(N + 1, 1)] + x[IX(N, 0)]);
    x[IX(N + 1, N + 1)] = 0.5 * (x[IX(N + 1, N)] + x[IX(N, N + 1)]);
}

// linear solve using Gauss-Seidel (Jacobi) relaxation
static void linSolve(int b, vector<double>& x, const vector<double>& x0, double a, double c) {
    for (int k = 0; k < 20; k++) {
        for (int i = 1; i <= N; i++) {
            for (int j = 1; j <= N; j++) {
                x[IX(i, j)] = (x0[IX(i, j)] +
                               a * (x[IX(i - 1, j)] + x[IX(i + 1, j)] +
                                    x[IX(i, j - 1)] + x[IX(i, j + 1)])) / c;
            }
        }
        setBoundary(b, x);
    }
}

static void diffuse(int b, vector<double>& x, const vector<double>& x0, double diff) {
    double a = dt * diff * N * N;
    linSolve(b, x, x0, a, 1 + 4 * a);
}

static void advect(int b, vector<double>& d, const vector<double>& d0,
                   const vector<double>& uu, const vector<double>& vv) {
    double dt0 = dt * N;
    for (int i = 1; i <= N; i++) {
        for (int j = 1; j <= N; j++) {
            double x = i - dt0 * uu[IX(i, j)];
            double y = j - dt0 * vv[IX(i, j)];
            if (x < 0.5) x = 0.5;
            if (x > N + 0.5) x = N + 0.5;
            if (y < 0.5) y = 0.5;
            if (y > N + 0.5) y = N + 0.5;
            int i0 = (int)x, i1 = i0 + 1;
            int j0 = (int)y, j1 = j0 + 1;
            double s1 = x - i0, s0 = 1 - s1;
            double t1 = y - j0, t0 = 1 - t1;
            d[IX(i, j)] = s0 * (t0 * d0[IX(i0, j0)] + t1 * d0[IX(i0, j1)]) +
                          s1 * (t0 * d0[IX(i1, j0)] + t1 * d0[IX(i1, j1)]);
        }
    }
    setBoundary(b, d);
}

static void project(vector<double>& u, vector<double>& v, vector<double>& p, vector<double>& div) {
    for (int i = 1; i <= N; i++) {
        for (int j = 1; j <= N; j++) {
            div[IX(i, j)] = -0.5 * (u[IX(i + 1, j)] - u[IX(i - 1, j)] +
                                    v[IX(i, j + 1)] - v[IX(i, j - 1)]) / N;
            p[IX(i, j)] = 0;
        }
    }
    setBoundary(0, div);
    setBoundary(0, p);
    linSolve(0, p, div, 1, 4);

    for (int i = 1; i <= N; i++) {
        for (int j = 1; j <= N; j++) {
            u[IX(i, j)] -= 0.5 * N * (p[IX(i + 1, j)] - p[IX(i - 1, j)]);
            v[IX(i, j)] -= 0.5 * N * (p[IX(i, j + 1)] - p[IX(i, j - 1)]);
        }
    }
    setBoundary(1, u);
    setBoundary(2, v);
}

// vorticity confinement
static void vorticityConfinement(vector<double>& u, vector<double>& v) {
    vector<double> curl((N + 2) * (N + 2), 0.0);
    for (int i = 1; i <= N; i++) {
        for (int j = 1; j <= N; j++) {
            curl[IX(i, j)] = 0.5 * (v[IX(i + 1, j)] - v[IX(i - 1, j)] -
                                    u[IX(i, j + 1)] + u[IX(i, j - 1)]) / N;
        }
    }
    // magnitude of curl gradient
    for (int i = 2; i < N; i++) {
        for (int j = 2; j < N; j++) {
            double dcdx = 0.5 * (fabs(curl[IX(i + 1, j)]) - fabs(curl[IX(i - 1, j)]));
            double dcdy = 0.5 * (fabs(curl[IX(i, j + 1)]) - fabs(curl[IX(i, j - 1)]));
            double len = hypot(dcdx, dcdy) + 1e-9;
            dcdx /= len; dcdy /= len;
            // force = curlStrength * (N x omega)
            u[IX(i, j)] += dt * curlStrength * ( dcdy) * curl[IX(i, j)];
            v[IX(i, j)] += dt * curlStrength * (-dcdx) * curl[IX(i, j)];
        }
    }
}

static void velStep() {
    // add sources, diffuse, project, advect, project
    addSource(u, uPrev);
    addSource(v, vPrev);
    swap(u, uPrev); swap(v, vPrev);
    diffuse(1, u, uPrev, visc);
    diffuse(2, v, vPrev, visc);
    project(u, v, uPrev, vPrev);
    swap(u, uPrev); swap(v, vPrev);
    advect(1, u, uPrev, uPrev, vPrev);
    advect(2, v, vPrev, uPrev, vPrev);
    project(u, v, uPrev, vPrev);
}

static void densStep() {
    addSource(dens, densSrc);             // inject density source into field
    fill(densSrc.begin(), densSrc.end(), 0.0);  // source is one-shot, consume it
    swap(dens, densPrev);                 // densPrev = current dens (to advect from)
    diffuse(0, dens, densPrev, rhoDiss);  // dens = diffuse(densPrev)
    swap(dens, densPrev);                 // densPrev = diffused result
    advect(0, dens, densPrev, u, v);      // dens = advect(densPrev)
}

static void writePPM(const char* fn, const vector<double>& dens) {
    FILE* f = fopen(fn, "wb");
    if (!f) { fprintf(stderr, "cannot open %s\n", fn); exit(1); }
    fprintf(f, "P6\n%d %d\n255\n", N, N);
    // normalize to 99th percentile to avoid one bright cell washing out the colormap
    vector<double> vals;
    vals.reserve(N * N);
    for (int i = 1; i <= N; i++)
        for (int j = 1; j <= N; j++) vals.push_back(dens[IX(i, j)]);
    sort(vals.begin(), vals.end());
    double p99 = vals[(int)(vals.size() * 0.99)];
    if (p99 < 1e-9) p99 = 1.0;
    // smoothstep-like gamma for nicer smoke contrast
    auto tone = [&](double d) {
        double t = clamp(d / p99, 0.0, 1.0);
        t = pow(t, 0.45); // gamma
        return t;
    };
    vector<unsigned char> row(N * 3);
    for (int j = N; j >= 1; j--) { // top-to-bottom
        for (int i = 1; i <= N; i++) {
            double t = tone(dens[IX(i, j)]);
            // smoke colormap: dark -> gray-white with subtle warm hue
            row[(i - 1) * 3 + 0] = (unsigned char)(255.0 * std::min(1.0, t * 1.08));
            row[(i - 1) * 3 + 1] = (unsigned char)(255.0 * std::min(1.0, t * 1.02));
            row[(i - 1) * 3 + 2] = (unsigned char)(255.0 * std::min(1.0, t * 0.96));
        }
        fwrite(row.data(), 1, row.size(), f);
    }
    fclose(f);
}

int main() {
    N = 96;
    dt = 0.05;
    diff = 0.0;
    visc = 0.0;
    rhoDiss = 0.0;
    curlStrength = 0.15;

    int size = (N + 2) * (N + 2);
    u.assign(size, 0); v.assign(size, 0); uPrev.assign(size, 0); vPrev.assign(size, 0);
    dens.assign(size, 0); densPrev.assign(size, 0); densSrc.assign(size, 0);

    // smoke source: a circular puff injected near the bottom-left, continuously for first 150 steps
    double cx = N * 0.25, cy = N * 0.25, r = N * 0.08;
    auto addPuff = [&](double cx0, double cy0, double r0) {
        for (int i = 1; i <= N; i++)
            for (int j = 1; j <= N; j++) {
                double dx = i - 1 - cx0, dy = j - 1 - cy0;
                if (dx * dx + dy * dy <= r0 * r0) densSrc[IX(i, j)] += 1.0;
            }
    };
    auto addJet = [&](double cx0, double cy0, double r0) {
        // upward jet of velocity
        for (int i = 1; i <= N; i++)
            for (int j = 1; j <= N; j++) {
                double dx = i - 1 - cx0, dy = j - 1 - cy0;
                if (dx * dx + dy * dy <= r0 * r0) vPrev[IX(i, j)] += 2.0;
            }
    };

    // force source near bottom so smoke rises and swirls
    int totalSteps = 900;
    vector<double> snapshotSteps = {0, 60, 120, 180, 270, 360, 450, 600, 750, 899};

    // Quantitative tracking
    vector<double> massHistory, maxVelHistory, maxDivergenceHistory;

    for (int s = 0; s < totalSteps; s++) {
        // inject smoke + upward velocity for first 250 steps (continuous source)
        if (s < 250) {
            addPuff(cx, cy, r);
            addJet(cx, cy, r);
        }
        // move source slowly to the right for a nice swirl
        cx += 0.05;

        velStep();
        vorticityConfinement(u, v);
        densStep();

        // --- quantitative metrics ---
        double mass = 0;
        for (int i = 1; i <= N; i++)
            for (int j = 1; j <= N; j++) mass += dens[IX(i, j)];
        massHistory.push_back(mass);

        double maxVel = 0;
        for (int i = 1; i <= N; i++)
            for (int j = 1; j <= N; j++)
                maxVel = max(maxVel, hypot(u[IX(i, j)], v[IX(i, j)]));
        maxVelHistory.push_back(maxVel);

        // compute divergence (already-projected field should be ~0)
        double maxDiv = 0, sumDiv = 0;
        for (int i = 1; i <= N; i++)
            for (int j = 1; j <= N; j++) {
                double dv = 0.5 * (u[IX(i + 1, j)] - u[IX(i - 1, j)] +
                                   v[IX(i, j + 1)] - v[IX(i, j - 1)]) / N;
                maxDiv = max(maxDiv, fabs(dv));
                sumDiv += fabs(dv);
            }
        maxDivergenceHistory.push_back(maxDiv);

        for (double ss : snapshotSteps) {
            if (s == (int)ss) {
                char fn[64];
                snprintf(fn, sizeof(fn), "fluid_%04d.ppm", s);
                writePPM(fn, dens);
            }
        }
    }

    // write final metrics
    double mass0 = massHistory[0];
    double massEnd = massHistory.back();
    // after source stops (step 250), mass should be conserved (only mild semi-Lagrangian dissipation)
    double massAtStop = massHistory[250];
    double massStopRatio = massEnd / massAtStop;
    double velMaxAll = *max_element(maxVelHistory.begin(), maxVelHistory.end());
    double divMaxAll = *max_element(maxDivergenceHistory.begin(), maxDivergenceHistory.end());
    double divMean = accumulate(maxDivergenceHistory.begin(), maxDivergenceHistory.end(), 0.0) / maxDivergenceHistory.size();

    printf("=== Stable Fluids Quantitative Report ===\n");
    printf("Grid: %d x %d, steps: %d, dt=%.3f\n", N, N, totalSteps, dt);
    printf("Initial mass (step 0):      %.4f\n", mass0);
    printf("Mass at source-off (250):   %.4f\n", massAtStop);
    printf("Final mass (step %d):     %.4f\n", totalSteps - 1, massEnd);
    printf("Mass conservation after source-off: final/at-source-off = %.4f\n", massStopRatio);
    printf("Max velocity magnitude:     %.4f (units/frame)\n", velMaxAll);
    printf("Max divergence (any cell):  %.4e\n", divMaxAll);
    printf("Mean max-divergence:        %.4e\n", divMean);

    // Automated assertions
    bool ok = true;
    if (massAtStop < 1e-3) { printf("FAIL: no smoke was injected\n"); ok = false; }
    if (massStopRatio < 0.5 || massStopRatio > 1.5) { printf("FAIL: mass not conserved after source-off (%.4f)\n", massStopRatio); ok = false; }
    if (velMaxAll > 1e6) { printf("FAIL: velocity blew up (unstable)\n"); ok = false; }
    if (velMaxAll > 50) { printf("WARN: high velocity %.4f (near CFL limit)\n", velMaxAll); }
    if (divMaxAll > 0.05) { printf("FAIL: divergence too large (projection weak)\n"); ok = false; }
    if (velMaxAll < 0.1) { printf("WARN: very low velocity, fluid may not be moving\n"); }
    if (ok) printf("==> RESULT: PASS\n");

    return 0;
}

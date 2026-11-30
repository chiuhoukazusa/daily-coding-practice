#include <bits/stdc++.h>
using namespace std;

// ============ PCA (Principal Component Analysis) ============
// Goal: reduce dimensionality while preserving variance.
// Steps: center -> covariance -> eigen-decomposition (Jacobi) -> top-k projection.

// --- Jacobi eigenvalue decomposition for symmetric matrix ---
// Returns eigenvectors as columns of V, eigenvalues in eigval.
struct Eigen {
    vector<double> values;         // eigenvalues
    vector<vector<double>> vectors; // eigenvectors (columns)
};

Eigen jacobiEigen(vector<vector<double>> A, int maxIter = 1000, double tol = 1e-12) {
    int n = A.size();
    vector<vector<double>> V(n, vector<double>(n, 0.0));
    for (int i = 0; i < n; i++) V[i][i] = 1.0;

    for (int iter = 0; iter < maxIter; iter++) {
        // find largest off-diagonal element (p, q)
        int p = 0, q = 1;
        double maxOff = 0.0;
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
                if (fabs(A[i][j]) > maxOff) { maxOff = fabs(A[i][j]); p = i; q = j; }
        if (maxOff < tol) break;

        double app = A[p][p], aqq = A[q][q], apq = A[p][q];
        double theta = 0.5 * atan2(2.0 * apq, aqq - app);
        double c = cos(theta), s = sin(theta);

        // update A: A' = J^T A J
        for (int i = 0; i < n; i++) {
            double aip = A[i][p], aiq = A[i][q];
            A[i][p] = c * aip - s * aiq;
            A[i][q] = s * aip + c * aiq;
        }
        for (int j = 0; j < n; j++) {
            double apj = A[p][j], aqj = A[q][j];
            A[p][j] = c * apj - s * aqj;
            A[q][j] = s * apj + c * aqj;
        }
        // update V: V' = V * J
        for (int i = 0; i < n; i++) {
            double vip = V[i][p], viq = V[i][q];
            V[i][p] = c * vip - s * viq;
            V[i][q] = s * vip + c * viq;
        }
    }

    Eigen e;
    e.values.resize(n);
    for (int i = 0; i < n; i++) e.values[i] = A[i][i];
    e.vectors = V;
    return e;
}

int main() {
    // ============ Generate correlated 3D data ============
    // True principal axis: direction (1,1,1) with strong variance,
    // plus small noise in orthogonal directions.
    mt19937 rng(12345);
    normal_distribution<double> gauss(0.0, 1.0);
    uniform_real_distribution<double> uni(-1.0, 1.0);

    int N = 2000, D = 3;
    vector<vector<double>> X(N, vector<double>(D));

    // Slanted plane: point = a*(1,1,1) + noise
    for (int i = 0; i < N; i++) {
        double a = gauss(rng) * 4.0;        // large variance along (1,1,1)
        double nx = gauss(rng) * 0.3;
        double ny = gauss(rng) * 0.3;
        double nz = gauss(rng) * 0.3;
        X[i][0] = a + nx;
        X[i][1] = a + ny;
        X[i][2] = a + nz;
    }

    // ============ Step 1: Center data ============
    vector<double> mean(D, 0.0);
    for (auto &row : X) for (int d = 0; d < D; d++) mean[d] += row[d];
    for (int d = 0; d < D; d++) mean[d] /= N;
    vector<vector<double>> C(N, vector<double>(D));
    for (int i = 0; i < N; i++) for (int d = 0; d < D; d++) C[i][d] = X[i][d] - mean[d];

    // ============ Step 2: Covariance matrix ============
    vector<vector<double>> cov(D, vector<double>(D, 0.0));
    for (int i = 0; i < N; i++)
        for (int a = 0; a < D; a++)
            for (int b = 0; b < D; b++)
                cov[a][b] += C[i][a] * C[i][b];
    for (int a = 0; a < D; a++) for (int b = 0; b < D; b++) cov[a][b] /= (N - 1);

    // ============ Step 3: Eigen decomposition ============
    Eigen eig = jacobiEigen(cov);

    // sort eigenvalues descending, permute eigenvectors accordingly
    vector<int> idx(D);
    iota(idx.begin(), idx.end(), 0);
    sort(idx.begin(), idx.end(), [&](int a, int b){ return eig.values[a] > eig.values[b]; });
    vector<double> sortedVal(D);
    vector<vector<double>> sortedVec(D, vector<double>(D));
    for (int k = 0; k < D; k++) {
        sortedVal[k] = eig.values[idx[k]];
        for (int i = 0; i < D; i++) sortedVec[i][k] = eig.vectors[i][idx[k]];
    }

    // ============ Verification metrics ============
    double totalVar = accumulate(sortedVal.begin(), sortedVal.end(), 0.0);

    // 1. Eigenvector orthonormality
    double maxOrthErr = 0.0;
    for (int a = 0; a < D; a++) {
        for (int b = 0; b < D; b++) {
            double dot = 0.0;
            for (int i = 0; i < D; i++) dot += sortedVec[i][a] * sortedVec[i][b];
            double expected = (a == b) ? 1.0 : 0.0;
            maxOrthErr = max(maxOrthErr, fabs(dot - expected));
        }
    }

    // 2. Variance explained by each component
    vector<double> expl(D);
    for (int k = 0; k < D; k++) expl[k] = sortedVal[k] / totalVar;

    // 3. First PC should align with (1,1,1)/sqrt(3)
    double pc1Dot = 0.0;
    for (int i = 0; i < D; i++) pc1Dot += sortedVec[i][0] * (1.0 / sqrt(3.0));
    double pc1Cos = fabs(pc1Dot); // absolute (sign ambiguity)

    // 4. Reconstruction error at different k
    auto reconstructError = [&](int k) {
        // project centered data onto top-k PCs and back
        double err = 0.0;
        for (int i = 0; i < N; i++) {
            vector<double> proj(D, 0.0);
            for (int j = 0; j < k; j++) {
                double dot = 0.0;
                for (int d = 0; d < D; d++) dot += C[i][d] * sortedVec[d][j];
                for (int d = 0; d < D; d++) proj[d] += dot * sortedVec[d][j];
            }
            for (int d = 0; d < D; d++) {
                double diff = C[i][d] - proj[d];
                err += diff * diff;
            }
        }
        return err / N; // MSE
    };

    double mse_k0 = reconstructError(0);
    double mse_k1 = reconstructError(1);
    double mse_k2 = reconstructError(2);
    double mse_k3 = reconstructError(3);

    // Original data "variance" (MSE with zero reconstruction = mean square)
    double origMSE = 0.0;
    for (int i = 0; i < N; i++) for (int d = 0; d < D; d++) origMSE += C[i][d]*C[i][d];
    origMSE /= N;

    // ============ Output ============
    cout << fixed << setprecision(6);
    cout << "=== PCA Result (N=" << N << ", D=" << D << ") ===" << endl;
    cout << "Eigenvalues (desc): ";
    for (double v : sortedVal) cout << v << " ";
    cout << endl;
    cout << "Variance explained ratio: ";
    for (double v : expl) cout << v << " ";
    cout << endl;
    cout << "Sum of explained ratios: " << accumulate(expl.begin(), expl.end(), 0.0) << endl;
    cout << "Max eigenvector orthonormality error: " << maxOrthErr << endl;
    cout << "PC1 alignment with (1,1,1)/sqrt(3): " << pc1Cos << endl;
    cout << "Reconstruction MSE  k=0: " << mse_k0
         << "  k=1: " << mse_k1
         << "  k=2: " << mse_k2
         << "  k=3: " << mse_k3 << endl;
    cout << "Original data MSE (k=0 reference): " << origMSE << endl;

    // ============ Quantified assertions ============
    bool ok = true;

    // Orthonormality
    if (maxOrthErr > 1e-6) { cout << "FAIL: eigenvectors not orthonormal" << endl; ok = false; }

    // Explained ratios sum to ~1
    if (fabs(accumulate(expl.begin(), expl.end(), 0.0) - 1.0) > 1e-9) {
        cout << "FAIL: explained ratios do not sum to 1" << endl; ok = false;
    }

    // First PC aligns with true direction (1,1,1)
    if (pc1Cos < 0.99) {
        cout << "FAIL: PC1 does not align with true axis (cos=" << pc1Cos << ")" << endl; ok = false;
    }

    // Reconstruction error strictly decreases with more components
    if (!(mse_k0 > mse_k1 && mse_k1 > mse_k2 && mse_k2 >= mse_k3)) {
        cout << "FAIL: reconstruction error not monotonic" << endl; ok = false;
    }

    // k=3 should be ~0 (full reconstruction)
    if (mse_k3 > 1e-6) {
        cout << "FAIL: full reconstruction not perfect (mse_k3=" << mse_k3 << ")" << endl; ok = false;
    }

    // First eigenvalue should dominate (variance concentrated along one axis)
    double domRatio = expl[0];
    if (domRatio < 0.9) {
        cout << "FAIL: first component should dominate but ratio=" << domRatio << endl; ok = false;
    }

    if (ok) cout << "\n=== ALL VERIFICATION CHECKS PASSED ===" << endl;
    else { cout << "\n=== SOME CHECKS FAILED ===" << endl; return 1; }

    return 0;
}

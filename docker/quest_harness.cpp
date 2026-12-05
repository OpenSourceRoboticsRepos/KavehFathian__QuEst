// Synthetic benchmark harness for the upstream QuEst.cpp (5-point relative pose).
//
// The upstream file is a ROS 1 node; here it is compiled as-is (debug prints
// stripped by docker/strip_debug.sh) and its static solver methods are called
// directly, without starting a ROS master:
//   QuEst::QuEst_5Pt_Ver5_2  (35 quaternion candidates from 5 points)
//   QuEst::FindTrans         (translation + depths for one quaternion)
//   QuEst::QuatResidue       (residue scoring used by upstream to pick a candidate)
//   QuEst::QuEst_fit         (upstream's model fit: 5 pts -> 35 cand., pick by residue on 6 pts)
//   QuEst::ransac            (upstream RANSAC loop)
//
// Synthetic setup follows the QuEst paper (arXiv 1704.02672, Sec. V): random 3D points
// uniformly inside a box in front of camera 1, random rotation/translation of camera 2,
// Gaussian pixel noise on all image coordinates. Error metrics are the paper's Eq. (25)/(26):
//   rho_R = acos(|q . q*|) / pi,  rho_t = acos(t_n . t*_n) / pi   (both in [0,1])
// Convention of QuEst.cpp: z2 * n = R * (z1 * m) + t (points of view 1 -> view 2).
#define main quest_upstream_ros_main
#include "QuEst_nodebug.cpp"
#undef main

#include <fstream>
#include <iomanip>
#include <sstream>

static std::mt19937_64 rng(20180101);
static const double F = 525.0, CX = 320.0, CY = 240.0, W = 640, H = 480;

struct Scene {
    Matrix3d R; Vector3d t; Vector4d q;  // ground truth, q = [w x y z]
    Matrix3Xd m, n;                      // noisy normalised homogeneous coords (3 x N)
};

static double uni(double a, double b) { std::uniform_real_distribution<double> d(a, b); return d(rng); }
static double gauss(double s) { if (s <= 0) return 0; std::normal_distribution<double> d(0, s); return d(rng); }

// Generate N points visible in both views; outlierFrac of the 2nd-view points replaced by random pixels.
static Scene makeScene(int N, double sigmaPx, double outlierFrac = 0.0) {
    for (;;) {
        Scene s;
        Vector3d axis(uni(-1, 1), uni(-1, 1), uni(-1, 1)); axis.normalize();
        double ang = uni(0, 30.0) * M_PI / 180.0;           // up to 30 deg relative rotation
        s.R = AngleAxisd(ang, axis).toRotationMatrix();
        s.t = Vector3d(uni(-1, 1), uni(-1, 1), uni(-1, 1)); // translation inside a box
        Quaterniond qe(s.R); s.q << qe.w(), qe.x(), qe.y(), qe.z();
        s.m.resize(3, N); s.n.resize(3, N);
        bool ok = true;
        for (int i = 0; i < N && ok; i++) {
            Vector3d X1(uni(-2, 2), uni(-2, 2), uni(4, 8));  // box in front of camera 1
            Vector3d X2 = s.R * X1 + s.t;
            if (X2.z() < 0.5) { ok = false; break; }
            double u1 = F * X1.x() / X1.z() + CX, v1 = F * X1.y() / X1.z() + CY;
            double u2 = F * X2.x() / X2.z() + CX, v2 = F * X2.y() / X2.z() + CY;
            if (u1 < 0 || u1 > W || v1 < 0 || v1 > H || u2 < 0 || u2 > W || v2 < 0 || v2 > H) { ok = false; break; }
            u1 += gauss(sigmaPx); v1 += gauss(sigmaPx); u2 += gauss(sigmaPx); v2 += gauss(sigmaPx);
            if (i >= N - (int)std::round(outlierFrac * N)) { u2 = uni(0, W); v2 = uni(0, H); }
            s.m.col(i) << (u1 - CX) / F, (v1 - CY) / F, 1.0;
            s.n.col(i) << (u2 - CX) / F, (v2 - CY) / F, 1.0;
        }
        if (ok) return s;
    }
}

static double rotErr(const Vector4d& q, const Vector4d& qgt) {
    double d = std::abs(q.normalized().dot(qgt.normalized()));
    return std::acos(std::min(1.0, d)) / M_PI;
}
static double transErr(const Vector3d& t, const Vector3d& tgt) {
    double d = t.normalized().dot(tgt.normalized());
    return std::acos(std::max(-1.0, std::min(1.0, d))) / M_PI;
}

struct Stats {
    std::vector<double> v;
    void add(double x) { v.push_back(x); }
    double mean() const { double s = 0; for (double x : v) s += x; return v.empty() ? NAN : s / v.size(); }
    double median() const { if (v.empty()) return NAN; auto w = v; std::nth_element(w.begin(), w.begin() + w.size() / 2, w.end()); return w[w.size() / 2]; }
    double frac_below(double th) const { int c = 0; for (double x : v) c += (x < th); return v.empty() ? NAN : double(c) / v.size(); }
};

// L1 column normalisation exactly as QuEst::QuEst_RANSAC does before calling QuEst_fit/ransac
static MatrixXd ransacData(const Matrix3Xd& x1, const Matrix3Xd& x2) {
    int N = x1.cols(); MatrixXd d(6, N);
    for (int i = 0; i < N; i++) {
        double a = x1.col(i).cwiseAbs().sum(), b = x2.col(i).cwiseAbs().sum();
        d.block<3, 1>(0, i) = x1.col(i) / a; d.block<3, 1>(3, i) = x2.col(i) / b;
    }
    return d;
}

int main(int argc, char** argv) {
    int trials = argc > 1 ? atoi(argv[1]) : 1000;
    std::string csvPath = argc > 2 ? argv[2] : "/tmp/quest_trials.csv";
    int csvPerLevel = 200;
    std::vector<double> noise = {0.0, 0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0};

    std::ofstream csv(csvPath);
    csv << std::setprecision(17);
    csv << "sigma,trial";
    for (const char* p : {"m", "n"}) for (int j = 0; j < 5; j++) for (int r = 0; r < 3; r++) csv << "," << p << r << j;
    csv << ",qw,qx,qy,qz,tx,ty,tz,cpp_rot,cpp_trans,cpp_qw,cpp_qx,cpp_qy,cpp_qz\n";

    std::cout << std::fixed;
    std::cout << "[harness] QuEst.cpp (upstream, ROS node compiled as a library) - synthetic 2-view benchmark\n";
    std::cout << "[harness] camera f=" << F << " px, 640x480; points in box x,y in [-2,2], z in [4,8]; rotation <= 30 deg; t in [-1,1]^3\n";
    std::cout << "[harness] " << trials << " trials per noise level; errors rho_R=acos|q.q*|/pi, rho_t=acos(t.t*)/pi (paper Eq. 25/26)\n\n";
    std::cout << "A) Minimal 5-point solve, candidate closest to ground truth (paper's evaluation protocol)\n";
    std::cout << "B) Upstream QuEst_fit: 5-point solve on a 6-point sample, candidate picked by QuatResidue (no ground truth)\n\n";
    std::cout << " sigma_px |  A: mean rhoR  med rhoR   med dR(deg)  mean rho_t  med rho_t  med dt(deg) | B: med rhoR  med rho_t  B_ok(<1deg)\n";
    std::cout << "----------+--------------------------------------------------------------------------+-------------------------------------\n";

    bool pass = true;
    double t_rot_us = 0, t_trans_us = 0, t_fit_us = 0; long n_rot = 0, n_fit = 0;
    double noiseFreeMed = 1, noiseFreeOk = 0, lastMedA = 0; bool monotone = true;

    for (double sigma : noise) {
        Stats aR, aT, bR, bT;
        for (int k = 0; k < trials; k++) {
            Scene s = makeScene(6, sigma);
            Matrix3Xd m5 = s.m.leftCols(5), n5 = s.n.leftCols(5);

            // ---- A: rotation candidates + translation for each, pick closest to GT
            Matrix4Xd Q(4, 35);
            auto t0 = high_resolution_clock::now();
            QuEst::QuEst_Ver1_1(Q, m5, n5);
            auto t1 = high_resolution_clock::now();
            int best = 0; double be = 1e9;
            for (int c = 0; c < 35; c++) {
                Vector4d qc = Q.col(c);
                if (!qc.allFinite()) continue;
                double e = rotErr(qc, s.q);
                if (e < be) { be = e; best = c; }
            }
            Vector4d qb = Q.col(best);
            auto t2 = high_resolution_clock::now();
            for (int c = 0; c < 35; c++) { Vector3d Tc; Vector4d qc = Q.col(c); QuEst::FindTrans(Tc, m5, n5, qc); }
            auto t3 = high_resolution_clock::now();
            Vector3d T; QuEst::FindTrans(T, m5, n5, qb);
            t_rot_us += duration<double, std::micro>(t1 - t0).count();
            t_trans_us += duration<double, std::micro>(t3 - t2).count();
            n_rot++;
            double eR = be, eT = transErr(T, s.t);
            aR.add(eR); aT.add(eT);

            // ---- B: upstream QuEst_fit (6 points, L1-normalised as in QuEst_RANSAC)
            MatrixXd data = ransacData(s.m, s.n);
            std::vector<int> idx = {0, 1, 2, 3, 4, 5};
            VectorXd model(7);
            auto t4 = high_resolution_clock::now();
            QuEst::QuEst_fit(data, idx, model);
            auto t5 = high_resolution_clock::now();
            t_fit_us += duration<double, std::micro>(t5 - t4).count(); n_fit++;
            Vector4d qf(model(3), model(4), model(5), model(6));
            Vector3d tf(model(0), model(1), model(2));
            bR.add(rotErr(qf, s.q)); bT.add(transErr(tf, s.t));

            if (k < csvPerLevel) {
                csv << sigma << "," << k;
                for (const Matrix3Xd* P : {&m5, &n5}) for (int j = 0; j < 5; j++) for (int r = 0; r < 3; r++) csv << "," << (*P)(r, j);
                csv << "," << s.q(0) << "," << s.q(1) << "," << s.q(2) << "," << s.q(3)
                    << "," << s.t(0) << "," << s.t(1) << "," << s.t(2) << "," << eR << "," << eT
                    << "," << qb(0) << "," << qb(1) << "," << qb(2) << "," << qb(3) << "\n";
            }
        }
        double bOk = bR.frac_below(1.0 / 360.0);  // rotation error < 1 deg
        std::cout << std::setw(9) << std::setprecision(2) << sigma << " | "
                  << std::scientific << std::setprecision(3)
                  << std::setw(11) << aR.mean() << std::setw(11) << aR.median()
                  << std::fixed << std::setprecision(4) << std::setw(12) << aR.median() * 360.0
                  << std::scientific << std::setprecision(3)
                  << std::setw(12) << aT.mean() << std::setw(11) << aT.median()
                  << std::fixed << std::setprecision(4) << std::setw(12) << aT.median() * 180.0 << " | "
                  << std::scientific << std::setprecision(3) << std::setw(10) << bR.median() << std::setw(11) << bT.median()
                  << std::fixed << std::setprecision(3) << std::setw(10) << bOk << "\n";
        if (sigma == 0.0) { noiseFreeMed = aR.median(); noiseFreeOk = aR.frac_below(1e-6); }
        else if (aR.median() < lastMedA * 0.8) monotone = false;
        lastMedA = aR.median();
    }

    std::cout << "\n[harness] mean runtime per 5-point solve (single thread, -O3):\n";
    std::cout << "  QuEst_5Pt_Ver5_2 (35 quaternion candidates): " << std::setprecision(1) << t_rot_us / n_rot << " us\n";
    std::cout << "  FindTrans for all 35 candidates (SVD 15x13 each): " << t_trans_us / n_rot << " us\n";
    std::cout << "  total QuEst (rotation + translation for 35 cand.): " << (t_rot_us + t_trans_us) / n_rot / 1000.0 << " ms\n";
    std::cout << "  upstream QuEst_fit (solve + residue pick + 1 FindTrans): " << t_fit_us / n_fit << " us\n";

    // ---- C: upstream RANSAC on 30 correspondences, 20% outliers, 0.3 px noise
    std::cout << "\nC) Upstream QuEst::ransac (as called by QuEst_RANSAC: 6-pt samples, threshold 1e-6), 30 pts, 20% outliers, 0.3 px noise\n";
    Stats cR, cT; int inlierHits = 0, nC = 20;
    for (int k = 0; k < nC; k++) {
        Scene s = makeScene(30, 0.3, 0.2);
        MatrixXd data = ransacData(s.m, s.n);
        std::vector<int> ind = {0, 1, 2, 3, 4, 5};
        VectorXd test_model(7), select_model(7), best_model(7);
        std::vector<int> select_inliers, best_inliers;
        QuEst::ransac(&QuEst::QuEst_fit, data, ind, test_model,
                      &QuEst::QuEst_distance, data, test_model, 1e-6, select_model, select_inliers,
                      &QuEst::QuEst_degenerate, data, ind, 6, best_model, best_inliers);
        Vector4d qr(best_model(3), best_model(4), best_model(5), best_model(6));
        Vector3d tr(best_model(0), best_model(1), best_model(2));
        cR.add(rotErr(qr, s.q)); cT.add(transErr(tr, s.t));
        int good = 0; for (int i : best_inliers) good += (i < 24);
        inlierHits += (good >= 20 && (int)best_inliers.size() - good <= 1);
    }
    std::cout << "  runs=" << nC << "  median dR=" << std::setprecision(3) << cR.median() * 360.0 << " deg"
              << "  median dt=" << cT.median() * 180.0 << " deg"
              << "  runs with >=20/24 inliers kept and <=1 outlier accepted: " << inlierHits << "/" << nC << "\n";

    bool okA = noiseFreeMed < 1e-6 && noiseFreeOk > 0.95;
    std::cout << "\n[harness] noise-free: median rhoR=" << std::scientific << noiseFreeMed
              << ", fraction with rhoR<1e-6: " << std::fixed << std::setprecision(3) << noiseFreeOk << "\n";
    std::cout << "[harness] error grows with noise: " << (monotone ? "yes" : "NO") << "\n";
    pass = okA && monotone;
    std::cout << "[harness] wrote " << csvPath << " (" << csvPerLevel << " trials/level for the MATLAB/Octave comparison)\n";
    std::cout << "[harness] CHECK: " << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

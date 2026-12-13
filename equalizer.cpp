// equalizer.cpp
// Chuyen tu matlabEQ.m: Equalizer 3 dai (Bass low-shelf, Mid peaking, Treble high-shelf)
// Cong thuc theo RBJ Audio EQ Cookbook.
//
// Bien dich:  g++ -std=c++17 -O2 equalizer.cpp -o equalizer
// Chay:       ./equalizer
// Ket qua:    in kiem chung ra man hinh + ghi file freq_response.csv de ve do thi

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <vector>

using cd = std::complex<double>;
static const double PI = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Bo loc biquad: H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2)
// He so da duoc chuan hoa theo a0.
// ---------------------------------------------------------------------------
struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0;
    double a1 = 0, a2 = 0;

    // Trang thai cho dang Transposed Direct Form II (giong ham filter cua MATLAB)
    double z1 = 0, z2 = 0;

    void reset() { z1 = z2 = 0; }

    double process(double x) {
        double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }

    void process(const std::vector<double>& in, std::vector<double>& out) {
        out.resize(in.size());
        for (size_t n = 0; n < in.size(); ++n) out[n] = process(in[n]);
    }

    // Dap ung tan so tai tan so goc w (rad/sample)
    cd response(double w) const {
        cd e1 = std::exp(cd(0, -w));
        cd e2 = std::exp(cd(0, -2.0 * w));
        return (b0 + b1 * e1 + b2 * e2) / (1.0 + a1 * e1 + a2 * e2);
    }

    // Cuc cua bo loc: nghiem cua z^2 + a1 z + a2 = 0
    void poles(cd& p1, cd& p2) const {
        cd disc = std::sqrt(cd(a1 * a1 - 4.0 * a2, 0));
        p1 = (-a1 + disc) / 2.0;
        p2 = (-a1 - disc) / 2.0;
    }

    bool stable() const {
        cd p1, p2;
        poles(p1, p2);
        return std::abs(p1) < 1.0 && std::abs(p2) < 1.0;
    }
};

// Chuan hoa he so theo a0
static Biquad normalize(double b0, double b1, double b2,
                        double a0, double a1, double a2) {
    Biquad f;
    f.b0 = b0 / a0;
    f.b1 = b1 / a0;
    f.b2 = b2 / a0;
    f.a1 = a1 / a0;
    f.a2 = a2 / a0;
    return f;
}

// ---------------------------------------------------------------------------
// Peaking EQ (Mid): tan so trung tam f0, bang thong tinh theo octave
// ---------------------------------------------------------------------------
static Biquad designPeaking(double Fs, double f0, double bwOctaves, double gainDb,
                            double* Q_out = nullptr) {
    double w0 = 2.0 * PI * f0 / Fs;
    double Q = 1.0 / (2.0 * std::sinh((std::log(2.0) / 2.0) * bwOctaves * w0 / std::sin(w0)));
    if (Q_out) *Q_out = Q;

    double alpha = std::sin(w0) / (2.0 * Q);
    double A = std::pow(10.0, gainDb / 40.0);
    double c = std::cos(w0);

    double b0 = 1.0 + alpha * A;
    double b1 = -2.0 * c;
    double b2 = 1.0 - alpha * A;
    double a0 = 1.0 + alpha / A;
    double a1 = -2.0 * c;
    double a2 = 1.0 - alpha / A;

    return normalize(b0, b1, b2, a0, a1, a2);
}

// ---------------------------------------------------------------------------
// Low-shelf (Bass)
// ---------------------------------------------------------------------------
static Biquad designLowShelf(double Fs, double f0, double gainDb, double S) {
    double w0 = 2.0 * PI * f0 / Fs;
    double A = std::pow(10.0, gainDb / 40.0);
    double c = std::cos(w0), s = std::sin(w0);

    double alpha = (s / 2.0) * std::sqrt((A + 1.0 / A) * (1.0 / S - 1.0) + 2.0);
    double sq = 2.0 * std::sqrt(A) * alpha;

    double b0 = A * ((A + 1.0) - (A - 1.0) * c + sq);
    double b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * c);
    double b2 = A * ((A + 1.0) - (A - 1.0) * c - sq);
    double a0 = (A + 1.0) + (A - 1.0) * c + sq;
    double a1 = -2.0 * ((A - 1.0) + (A + 1.0) * c);
    double a2 = (A + 1.0) + (A - 1.0) * c - sq;

    return normalize(b0, b1, b2, a0, a1, a2);
}

// ---------------------------------------------------------------------------
// High-shelf (Treble)
// ---------------------------------------------------------------------------
static Biquad designHighShelf(double Fs, double f0, double gainDb, double S) {
    double w0 = 2.0 * PI * f0 / Fs;
    double A = std::pow(10.0, gainDb / 40.0);
    double c = std::cos(w0), s = std::sin(w0);

    double alpha = (s / 2.0) * std::sqrt((A + 1.0 / A) * (1.0 / S - 1.0) + 2.0);
    double sq = 2.0 * std::sqrt(A) * alpha;

    double b0 = A * ((A + 1.0) + (A - 1.0) * c + sq);
    double b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * c);
    double b2 = A * ((A + 1.0) + (A - 1.0) * c - sq);
    double a0 = (A + 1.0) - (A - 1.0) * c + sq;
    double a1 = 2.0 * ((A - 1.0) - (A + 1.0) * c);
    double a2 = (A + 1.0) - (A - 1.0) * c - sq;

    return normalize(b0, b1, b2, a0, a1, a2);
}

static double toDb(double mag) { return 20.0 * std::log10(mag); }

static void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "%s\n", msg);
        std::exit(EXIT_FAILURE);
    }
}

int main() {
    // ---------------- Tham so ----------------
    const double Fs = 44100.0;
    const double fBass = 400.0;
    const double fTreble = 4000.0;
    const double fLow = 400.0;
    const double fHigh = 4000.0;
    const double fMid = std::sqrt(fLow * fHigh);

    const double G_Mid_dB = -12.0;
    const double G_Bass_dB = -12.0;
    const double G_Treble_dB = -12.0;
    const double S_Bass = 1.0;
    const double S_Treble = 1.0;

    const double BW_Mid = std::log2(fHigh / fLow);  // bang thong (octave)

    // ---------------- Thiet ke bo loc ----------------
    double Q_Mid = 0;
    Biquad mid = designPeaking(Fs, fMid, BW_Mid, G_Mid_dB, &Q_Mid);
    Biquad bass = designLowShelf(Fs, fBass, G_Bass_dB, S_Bass);
    Biquad treble = designHighShelf(Fs, fTreble, G_Treble_dB, S_Treble);

    // ---------------- Kiem chung dap ung ----------------
    const double wMid = 2.0 * PI * fMid / Fs;

    double midGainMeasured = toDb(std::abs(mid.response(wMid)));
    double bassLow_dB = toDb(std::abs(bass.response(0.0)));
    double bassHigh_dB = toDb(std::abs(bass.response(PI)));
    double trebleLow_dB = toDb(std::abs(treble.response(0.0)));
    double trebleHigh_dB = toDb(std::abs(treble.response(PI)));

    std::printf("\n--- KET QUA KIEM CHUNG ---\n");
    std::printf("Q_Mid = %.6f\n", Q_Mid);
    std::printf("Bass tai 0 Hz: %.6f dB\n", bassLow_dB);
    std::printf("Bass tai Fs/2: %.6f dB\n", bassHigh_dB);
    std::printf("Mid tai fMid: %.6f dB\n", midGainMeasured);
    std::printf("Treble tai 0 Hz: %.6f dB\n", trebleLow_dB);
    std::printf("Treble tai Fs/2: %.6f dB\n", trebleHigh_dB);

    const double tol_dB = 1e-6;
    check(std::fabs(bassLow_dB - G_Bass_dB) < tol_dB, "Loi: dap ung Bass tai tan so thap sai.");
    check(std::fabs(bassHigh_dB) < tol_dB, "Loi: dap ung Bass tai tan so cao sai.");
    check(std::fabs(midGainMeasured - G_Mid_dB) < tol_dB, "Loi: dap ung Mid tai tan so trung tam sai.");
    check(std::fabs(trebleLow_dB) < tol_dB, "Loi: dap ung Treble tai tan so thap sai.");
    check(std::fabs(trebleHigh_dB - G_Treble_dB) < tol_dB, "Loi: dap ung Treble tai tan so cao sai.");
    std::puts("PASS: dap ung cua ca ba bo loc dung tai cac diem kiem tra.");

    check(bass.stable(), "Loi: bo loc Bass khong on dinh.");
    check(mid.stable(), "Loi: bo loc Mid khong on dinh.");
    check(treble.stable(), "Loi: bo loc Treble khong on dinh.");
    std::puts("PASS: ca ba bo loc deu on dinh.");

    // ---------------- Dap ung tan so -> CSV ----------------
    // Tuong duong freqz(b, a, 8192, Fs): tan so tu 0 den Fs/2 (khong gom Fs/2)
    {
        const int NFFT = 8192;
        std::ofstream csv("freq_response.csv");
        csv << "freq_hz,bass_db,mid_db,treble_db,total_db\n";
        const double eps = 2.220446049250313e-16;
        for (int k = 0; k < NFFT; ++k) {
            double f = (Fs / 2.0) * k / NFFT;
            double w = PI * k / NFFT;
            cd hb = bass.response(w);
            cd hm = mid.response(w);
            cd ht = treble.response(w);
            double total = std::abs(hb * hm * ht);
            csv << f << ',' << toDb(std::abs(hb) + eps) << ',' << toDb(std::abs(hm) + eps)
                << ',' << toDb(std::abs(ht) + eps) << ',' << toDb(total + eps) << '\n';
        }
        std::puts("Da ghi dap ung tan so ra freq_response.csv");
    }

    // ---------------- Mo phong equalizer 3 dai ----------------
    const int N = static_cast<int>(Fs);
    const int idxStart = static_cast<int>(std::lround(0.2 * Fs)) - 1;  // MATLAB 1-based -> 0-based
    const int idxEnd = static_cast<int>(std::lround(0.9 * Fs)) - 1;

    const double fTestList[3] = {50.0, fMid, 16000.0};

    std::puts("\n--- MO PHONG EQUALIZER ---");
    for (double fTest : fTestList) {
        std::vector<double> x(N), yBass, yMid, yOut;
        for (int n = 0; n < N; ++n) x[n] = 0.5 * std::sin(2.0 * PI * fTest * (n / Fs));

        // Reset trang thai de moi tan so chay doc lap
        bass.reset();
        mid.reset();
        treble.reset();

        bass.process(x, yBass);
        mid.process(yBass, yMid);
        treble.process(yMid, yOut);

        double sumIn = 0, sumOut = 0;
        int count = 0;
        for (int n = idxStart; n <= idxEnd; ++n, ++count) {
            sumIn += x[n] * x[n];
            sumOut += yOut[n] * yOut[n];
        }
        double rmsIn = std::sqrt(sumIn / count);
        double rmsOut = std::sqrt(sumOut / count);

        std::printf("Tan so = %8.2f Hz | Gain = %7.3f dB\n", fTest, toDb(rmsOut / rmsIn));
    }

    return 0;
}

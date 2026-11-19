#ifndef SCARA_KIN_H
#define SCARA_KIN_H

#include <cmath>
#include <vector>

namespace scara {

constexpr double kPi = 3.14159265358979323846;

// ===== ĐỒNG BỘ VỚI ESP32 (main/main.c ROBOT_*_MM, robot_ik.h Q?_MIN/MAX) =====
// Chỉ dùng để VẼ mô hình 3D và đặt khoảng slider ban đầu. Khi kết nối, giới hạn
// khớp được ESP32 gửi lại trong lệnh "ping" và ghi đè g_lim. Việc tính FK/IK
// thật nằm ở ESP32 (lệnh move_xyz / fk); forward() và inverse() bên dưới KHÔNG
// còn được MainWindow dùng.
struct Config {
    double l0 = 274;    // chiều cao đế tới khớp 1
    double l1 = 210;    // link 1
    double l2 = 175;    // link 2
    double l3 = 40;     // từ frame 3 xuống đầu công cụ
    double k  = 112.5;  // offset của q3
};

struct Limits {
    double q1Min = -130, q1Max = 130;
    double q2Min = -130, q2Max = 130;
    double q3Min = -115, q3Max = 0;
    double q4Min = -180, q4Max = 180;
};
// =====================================================================

struct Joint { double q1 = 0, q2 = 0, q3 = 0, q4 = 0; };   // q1,q2,q4: độ | q3: mm
struct Pose  { double x = 0, y = 0, z = 0, phi = 0; };

inline Config g_cfg;
inline Limits g_lim;

inline double degToRad(double d) { return d * kPi / 180.0; }
inline double radToDeg(double r) { return r * 180.0 / kPi; }

// Động học thuận (giống tích DH của robot_fk.c khi alpha = 0)
inline Pose forward(const Joint &q, const Config &c = g_cfg)
{
    const double a1  = degToRad(q.q1);
    const double a12 = degToRad(q.q1 + q.q2);
    Pose p;
    p.x   = c.l1 * std::cos(a1) + c.l2 * std::cos(a12);
    p.y   = c.l1 * std::sin(a1) + c.l2 * std::sin(a12);
    p.z   = c.l0 + (q.q3 - c.k) - c.l3;
    p.phi = q.q1 + q.q2 + q.q4;
    return p;
}

inline bool inRange(double v, double lo, double hi) { return v >= lo && v <= hi; }

// Động học ngược: trả về các nghiệm hợp lệ (0, 1 hoặc 2), đã lọc theo giới hạn khớp
inline std::vector<Joint> inverse(const Pose &p, const Config &c = g_cfg,
                                  const Limits &lim = g_lim)
{
    std::vector<Joint> out;
    if (c.l1 <= 0.0 || c.l2 <= 0.0) return out;

    double c2 = (p.x * p.x + p.y * p.y - c.l1 * c.l1 - c.l2 * c.l2) / (2.0 * c.l1 * c.l2);
    if (c2 < -1.0 - 1e-9 || c2 > 1.0 + 1e-9) return out;   // ngoài vùng làm việc
    if (c2 >  1.0) c2 =  1.0;
    if (c2 < -1.0) c2 = -1.0;

    const double s2 = std::sqrt(1.0 - c2 * c2);

    for (int i = 0; i < 2; ++i) {
        const double sin2 = (i == 0) ? s2 : -s2;
        const double q2r = std::atan2(sin2, c2);
        const double q1r = std::atan2(p.y, p.x) - std::atan2(c.l2 * sin2, c.l1 + c.l2 * c2);

        Joint q;
        q.q1 = radToDeg(q1r);
        q.q2 = radToDeg(q2r);
        q.q3 = p.z - c.l0 + c.k + c.l3;
        q.q4 = p.phi - q.q1 - q.q2;

        if (inRange(q.q1, lim.q1Min, lim.q1Max) && inRange(q.q2, lim.q2Min, lim.q2Max) &&
            inRange(q.q3, lim.q3Min, lim.q3Max) && inRange(q.q4, lim.q4Min, lim.q4Max))
            out.push_back(q);

        if (s2 < 1e-12) break;   // hai nghiệm trùng nhau
    }
    return out;
}

} // namespace scara

#endif // SCARA_KIN_H
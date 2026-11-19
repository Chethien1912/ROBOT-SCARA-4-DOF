#include "scaraview.h"
#include "scara_kin.h"
#include <QVBoxLayout>
#include <QQuaternion>
#include <Qt3DExtras/QCylinderMesh>
#include <Qt3DExtras/QConeMesh>
#include <Qt3DExtras/QCuboidMesh>
#include <Qt3DExtras/QSphereMesh>
#include <Qt3DExtras/QPhongMaterial>
#include <Qt3DExtras/QOrbitCameraController>
#include <Qt3DExtras/QForwardRenderer>
#include <Qt3DRender/QCamera>
#include <Qt3DRender/QCameraLens>
#include <Qt3DRender/QPointLight>
#include <QtMath>
#include <cmath>

ScaraView::ScaraView(QWidget *parent) : QWidget(parent)
{
    m_view = new Qt3DExtras::Qt3DWindow();
    m_view->defaultFrameGraph()->setClearColor(QColor(245, 245, 248));

    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(QWidget::createWindowContainer(m_view, this));

    buildRobot();
}

// ---------------------------------------------------------------- helpers
Qt3DCore::QEntity *ScaraView::addPart(Qt3DCore::QEntity *parent, Qt3DCore::QComponent *mesh,
                                      const QColor &color, const QMatrix4x4 &local, bool bright)
{
    auto *e = new Qt3DCore::QEntity(parent);
    auto *tr = new Qt3DCore::QTransform();
    tr->setMatrix(local);
    auto *mat = new Qt3DExtras::QPhongMaterial();
    mat->setDiffuse(color);
    mat->setAmbient(bright ? color : color.darker(250));   // bright: dùng cho mũi tên trục
    mat->setSpecular(QColor(50, 50, 50));
    mat->setShininess(25.f);
    e->addComponent(mesh);
    e->addComponent(tr);
    e->addComponent(mat);
    return e;
}

Qt3DCore::QEntity *ScaraView::addBox(Qt3DCore::QEntity *p, QVector3D size, QVector3D center, QColor c)
{
    auto *m = new Qt3DExtras::QCuboidMesh();
    m->setXExtent(size.x());
    m->setYExtent(size.y());
    m->setZExtent(size.z());
    QMatrix4x4 L;
    L.translate(center);
    return addPart(p, m, c, L);
}

// Trụ dọc theo Z từ z0 đến z1 (QCylinderMesh mặc định nằm theo trục Y nên xoay 90 độ quanh X)
Qt3DCore::QEntity *ScaraView::addCylZ(Qt3DCore::QEntity *p, float r, float z0, float z1,
                                      QVector3D xy, QColor c)
{
    auto *m = new Qt3DExtras::QCylinderMesh();
    m->setRadius(r);
    m->setLength(qAbs(z1 - z0));
    m->setRings(2);
    m->setSlices(40);
    QMatrix4x4 L;
    L.translate(xy.x(), xy.y(), (z0 + z1) / 2);
    L.rotate(90, 1, 0, 0);
    return addPart(p, m, c, L);
}

Qt3DCore::QEntity *ScaraView::addSphere(Qt3DCore::QEntity *p, float r, QVector3D center, QColor c)
{
    auto *m = new Qt3DExtras::QSphereMesh();
    m->setRadius(r);
    QMatrix4x4 L;
    L.translate(center);
    return addPart(p, m, c, L);
}

// Đoạn trụ nối hai điểm a, b (dùng vẽ ống cáp)
Qt3DCore::QEntity *ScaraView::addSegment(Qt3DCore::QEntity *p, QVector3D a, QVector3D b,
                                         float r, QColor c)
{
    const QVector3D d = b - a;
    const float len = d.length();
    if (len < 1e-3f) return nullptr;
    auto *m = new Qt3DExtras::QCylinderMesh();
    m->setRadius(r);
    m->setLength(len);
    m->setRings(2);
    m->setSlices(12);
    QMatrix4x4 L;
    L.translate((a + b) / 2.f);
    L.rotate(QQuaternion::rotationTo(QVector3D(0, 1, 0), d.normalized()));
    return addPart(p, m, c, L);
}

// Link dạng thanh bo tròn hai đầu: từ (0,0) tới (len,0), rộng 2*halfW, cao từ z0 đến z1
void ScaraView::addStadium(Qt3DCore::QEntity *p, float len, float halfW, float z0, float z1, QColor c)
{
    addBox(p, {len, 2 * halfW, z1 - z0}, {len / 2, 0, (z0 + z1) / 2}, c);
    addCylZ(p, halfW, z0 - 0.5f, z1 + 0.5f, {0, 0, 0}, c);
    addCylZ(p, halfW, z0 - 0.5f, z1 + 0.5f, {len, 0, 0}, c);
}

void ScaraView::addLight(const QVector3D &pos, float intensity)
{
    auto *e = new Qt3DCore::QEntity(m_root);
    auto *light = new Qt3DRender::QPointLight(e);
    light->setIntensity(intensity);
    auto *tr = new Qt3DCore::QTransform();
    tr->setTranslation(pos);
    e->addComponent(light);
    e->addComponent(tr);
}

// Một mũi tên theo hướng dir (X, Y hoặc Z của frame cha): thân trụ + đầu nón
void ScaraView::addArrow(Qt3DCore::QEntity *p, QVector3D dir, float len, float r, QColor c)
{
    const float head  = qMin(0.2f * len, 8.f * r);
    const float shaft = len - head;
    const QQuaternion q = QQuaternion::rotationTo(QVector3D(0, 1, 0), dir);

    auto *sm = new Qt3DExtras::QCylinderMesh();
    sm->setRadius(r);
    sm->setLength(shaft);
    sm->setRings(2);
    sm->setSlices(12);
    QMatrix4x4 Ls;
    Ls.translate(dir * (shaft / 2.f));
    Ls.rotate(q);
    addPart(p, sm, c, Ls, true);

    auto *cm = new Qt3DExtras::QConeMesh();
    cm->setBottomRadius(2.4f * r);
    cm->setTopRadius(0.f);
    cm->setLength(head);
    cm->setSlices(16);
    QMatrix4x4 Lc;
    Lc.translate(dir * (shaft + head / 2.f));
    Lc.rotate(q);
    addPart(p, cm, c, Lc, true);
}

// Hệ trục X (đỏ), Y (xanh lá), Z (xanh dương) đặt tại ma trận frame (trong hệ của p)
void ScaraView::addAxes(Qt3DCore::QEntity *p, const QMatrix4x4 &frame, QVector3D len, float r)
{
    auto *ax = new Qt3DCore::QEntity(p);
    auto *tr = new Qt3DCore::QTransform();
    tr->setMatrix(frame);
    ax->addComponent(tr);
    m_axes.append(ax);

    addArrow(ax, QVector3D(1, 0, 0), len.x(), r, QColor(230, 50, 50));
    addArrow(ax, QVector3D(0, 1, 0), len.y(), r, QColor(40, 190, 80));
    addArrow(ax, QVector3D(0, 0, 1), len.z(), r, QColor(50, 100, 240));
}

void ScaraView::setAxesVisible(bool on)
{
    for (auto *e : std::as_const(m_axes))
        e->setEnabled(on);
}

// ---------------------------------------------------------------- robot
void ScaraView::buildRobot()
{
    const scara::Config &cfg = scara::g_cfg;
    const float l0 = (float)cfg.l0, l1 = (float)cfg.l1, l2 = (float)cfg.l2, l3 = (float)cfg.l3;
    const float R = qMax(l0, l1 + l2);

    m_root = new Qt3DCore::QEntity();

    // Camera (Z hướng lên)
    auto *cam = m_view->camera();
    cam->lens()->setPerspectiveProjection(45.f, 16.f / 9.f, 1.f, 20.f * R);
    cam->setUpVector(QVector3D(0, 0, 1));
    cam->setPosition(QVector3D(1.6f * R, -1.6f * R, 1.3f * R));
    cam->setViewCenter(QVector3D((l1 + l2) / 3.f, 0, l0 / 2.f));
    auto *ctrl = new Qt3DExtras::QOrbitCameraController(m_root);
    ctrl->setCamera(cam);
    ctrl->setLinearSpeed(300.f);
    ctrl->setLookSpeed(180.f);

    addLight(QVector3D(1.5f * R, -1.5f * R, 2.5f * R), 0.9f);
    addLight(QVector3D(-1.5f * R, 1.2f * R, 1.8f * R), 0.5f);

    // ===== Màu =====
    const QColor cGreen(70, 205, 70);
    const QColor cGreenDk(50, 170, 55);
    const QColor cRed(225, 50, 55);
    const QColor cCyan(120, 205, 235);
    const QColor cTeal(45, 175, 190);
    const QColor cWhite(238, 239, 242);
    const QColor cSilver(195, 198, 206);
    const QColor cBlack(30, 30, 34);
    const QColor cDark(80, 82, 90);
    const QColor cTip(255, 200, 0);

    // Sàn
    addBox(m_root, {2.2f * R, 2.2f * R, 2}, {0, 0, -1}, QColor(240, 241, 244));

    // ================= ĐẾ (xanh lá) =================
    const float H = l0 - 30.f;
    const float bx = -135.f, hw = 85.f;

    // đế phẳng rộng hơn một chút
    addBox(m_root, {-bx, 2 * hw + 16, 8}, {bx / 2, 0, 4}, cGreenDk);
    addCylZ(m_root, hw + 8, 0, 8, {0, 0, 0}, cGreenDk);
    // thân xanh phủ kín 2 bên
    addBox(m_root, {-bx, 2 * hw, H}, {bx / 2, 0, H / 2}, cGreen);
    addCylZ(m_root, hw, 0, H, {0, 0, 0}, cGreen);
    addCylZ(m_root, 58, H, H + 10, {0, 0, 0}, cDark);                        // vòng bi J1

    // cục đen trên đế (điểm đầu của dây)
    const QVector3D capBase(-90, 30, H);
    const float capBaseH = 28.f;
    addCylZ(m_root, 30, H, H + capBaseH, {capBase.x(), capBase.y(), 0}, cBlack);
    m_capTop0 = QVector3D(capBase.x(), capBase.y(), H + capBaseH);
    addBox(m_root, {60, 40, 3}, {-75, -40, H + 1.5f}, cSilver);              // tấm bạc nhỏ

    // Tấm nhôm trắng mặt trước, khoét lỗ giữa phía dưới
    const float t = 3.f, xf = bx - t / 2.f;
    addBox(m_root, {t, 50, H},      {xf, -60, H / 2}, cWhite);
    addBox(m_root, {t, 50, H},      {xf,  60, H / 2}, cWhite);
    addBox(m_root, {t, 70, H - 60}, {xf,   0, 60 + (H - 60) / 2}, cWhite);

    addAxes(m_root, QMatrix4x4(), QVector3D(200, 200, l0 + 90), 3.5f);

    // ================= LINK 1 (đỏ) - quay q1 =================
    m_e1 = new Qt3DCore::QEntity(m_root);
    m_t1 = new Qt3DCore::QTransform();
    m_e1->addComponent(m_t1);

    addStadium(m_e1, l1, 50, -20, 30, cRed);
    addCylZ(m_e1, 14, 30, 48, {20, 0, 0}, cBlack);
    addCylZ(m_e1, 10, 30, 40, {l1 * 0.25f, 0, 0}, cSilver);
    for (int i = 0; i < 4; ++i)
        for (int s = -1; s <= 1; s += 2)
            addCylZ(m_e1, 3, 30, 44, {20.f + i * (l1 - 40.f) / 3.f, s * 38.f, 0}, cSilver);

    {   QMatrix4x4 F; F.translate(0, 0, 35);
        addAxes(m_e1, F, QVector3D(90, 90, 90), 3.f); }

    // ================= LINK 2 (xanh lam) - quay q2 =================
    m_e2 = new Qt3DCore::QEntity(m_e1);
    m_t2 = new Qt3DCore::QTransform();
    m_e2->addComponent(m_t2);

    const float zP0 = 32.f, zP1 = 47.f, zTop = 195.f;
    const float zLow = 130.f;     // độ cao chân mặt dốc (phía J2)
    const float xs   = 75.f;      // chiều dài đoạn dốc tính từ trục J2
    const float hwL  = 70.f;

    addCylZ(m_e2, 26, 30, zP0, {0, 0, 0}, cDark);                            // khớp J2
    addStadium(m_e2, l2, hwL, zP0, zP1, cTeal);                              // bệ xanh ngọc

    // phần sau (gần J2): đầu tròn + khối thấp + mặt dốc
    addCylZ(m_e2, hwL, zP1, zLow, {0, 0, 0}, cCyan);
    addBox(m_e2, {xs, 2 * hwL, zLow - zP1}, {xs / 2, 0, (zP1 + zLow) / 2}, cCyan);
    {
        const int N = 25;
        const float dx = xs / N;
        for (int i = 0; i < N; ++i) {
            const float xc = (i + 0.5f) * dx;
            const float zt = zLow + (zTop - zLow) * xc / xs;
            addBox(m_e2, {dx, 2 * hwL, zt - zLow}, {xc, 0, (zLow + zt) / 2}, cCyan);
        }
    }
    // phần trước: khối cao + đầu tròn
    addBox(m_e2, {l2 - xs, 2 * hwL, zTop - zP1}, {(xs + l2) / 2, 0, (zP1 + zTop) / 2}, cCyan);
    addCylZ(m_e2, hwL, zP1, zTop, {l2, 0, 0}, cCyan);
    addBox(m_e2, {100, 70, 6}, {l2 - 5, 0, zTop + 3}, cSilver);              // tấm bạc trên

    // cục đen đặt nghiêng trên mặt dốc
    {
        const float slopeDeg = qRadiansToDegrees(std::atan2(zTop - zLow, xs));
        const float th = qDegreesToRadians(slopeDeg);
        const QVector3D n(-std::sin(th), 0, std::cos(th));            // pháp tuyến mặt dốc
        const float xm = 35.f;
        const QVector3D surf(xm, 0, zLow + (zTop - zLow) * xm / xs);
        const float capLen = 30.f;
        const QVector3D center = surf + n * (capLen / 2.f - 4.f);

        auto *m = new Qt3DExtras::QCylinderMesh();
        m->setRadius(26); m->setLength(capLen); m->setSlices(32);
        QMatrix4x4 L;
        L.translate(center);
        L.rotate(-slopeDeg, 0, 1, 0);
        L.rotate(90, 1, 0, 0);
        addPart(m_e2, m, cBlack, L);

        m_capTop2 = center + n * (capLen / 2.f);   // đỉnh cục đen
        m_capN2   = n;                             // hướng dây thoát ra
    }

    {   QMatrix4x4 F; F.translate(0, 0, zTop + 10);
        addAxes(m_e2, F, QVector3D(80, 80, 80), 3.f); }

    // ================= TRỤC Z (q3) =================
    m_e3 = new Qt3DCore::QEntity(m_e2);
    m_t3 = new Qt3DCore::QTransform();
    m_e3->addComponent(m_t3);
    addCylZ(m_e3, 11, -l3 + 42.f, 100, {0, 0, 0}, cSilver);
    addCylZ(m_e3, 14, -20, 0, {0, 0, 0}, cDark);

    {   QMatrix4x4 F; F.translate(0, 0, 250);
        addAxes(m_e3, F, QVector3D(70, 70, 70), 3.f); }

    // ================= KẸP (q4) =================
    m_e4 = new Qt3DCore::QEntity(m_e3);
    m_t4 = new Qt3DCore::QTransform();
    m_e4->addComponent(m_t4);
    addCylZ(m_e4, 15, -l3 + 30.f, -l3 + 44.f, {0, 0, 0}, cSilver);
    addBox(m_e4, {56, 16, 14}, {0, 0, -l3 + 24.f}, cSilver);
    addCylZ(m_e4, 6, -l3, -l3 + 18.f, {22, 0, 0}, cSilver);
    addCylZ(m_e4, 6, -l3, -l3 + 18.f, {-22, 0, 0}, cSilver);
    addCylZ(m_e4, 8, -l3 - 10.f, -l3, {22, 0, 0}, cDark);
    addCylZ(m_e4, 8, -l3 - 10.f, -l3, {-22, 0, 0}, cDark);
    addSphere(m_e4, 5, {0, 0, -l3}, cTip);

    {   QMatrix4x4 F; F.translate(0, 0, -l3); F.rotate(180, 1, 0, 0);
        addAxes(m_e4, F, QVector3D(55, 55, 55), 3.f); }

    // ================= DÂY ĐEN (1 sợi cong, cập nhật theo khớp) =================
    {
        const int N = 32;
        auto *seg = new Qt3DExtras::QCylinderMesh();   // trụ đơn vị, scale theo độ dài
        seg->setRadius(5);
        seg->setLength(1);
        seg->setRings(2);
        seg->setSlices(12);
        for (int i = 0; i < N; ++i) {
            auto *e   = new Qt3DCore::QEntity(m_root);
            auto *tr  = new Qt3DCore::QTransform();
            auto *mat = new Qt3DExtras::QPhongMaterial();
            mat->setDiffuse(cBlack);
            mat->setAmbient(cBlack.lighter(150));
            mat->setSpecular(QColor(60, 60, 60));
            mat->setShininess(25.f);
            e->addComponent(seg);
            e->addComponent(tr);
            e->addComponent(mat);
            m_cableTr.append(tr);
        }
    }

    m_view->setRootEntity(m_root);
    setJoints(0, 0, 0, 0);
}

// Một đường Bézier bậc 3 từ cục đen đế tới cục đen link 2, tính lại theo tư thế khớp
void ScaraView::updateCable()
{
    if (m_cableTr.isEmpty()) return;
    const scara::Config &c = scara::g_cfg;

    QMatrix4x4 W;                                   // frame 2 -> hệ gốc
    W.translate(0, 0, (float)c.l0);   W.rotate((float)m_q1, 0, 0, 1);
    W.translate((float)c.l1, 0, 0);   W.rotate((float)m_q2, 0, 0, 1);

    const QVector3D P0 = m_capTop0;
    const QVector3D P3 = W.map(m_capTop2);
    const QVector3D nW = W.mapVector(m_capN2).normalized();
    const QVector3D P1 = P0 + QVector3D(0, 0, 140);   // dây vọt thẳng lên khỏi cục đen đế
    const QVector3D P2 = P3 + nW * 140.f;             // và đi vào cục đen theo pháp tuyến

    const int N = m_cableTr.size();
    QVector3D prev = P0;
    for (int i = 1; i <= N; ++i) {
        const float s = float(i) / N, u = 1.f - s;
        const QVector3D cur = u*u*u*P0 + 3*u*u*s*P1 + 3*u*s*s*P2 + s*s*s*P3;
        const QVector3D d = cur - prev;
        const float len = d.length();
        QMatrix4x4 L;
        L.translate((prev + cur) / 2.f);
        if (len > 1e-4f) {
            L.rotate(QQuaternion::rotationTo(QVector3D(0, 1, 0), d / len));
            L.scale(1.f, len * 1.15f, 1.f);           // 1.15 để các đoạn gối nhau, không hở ở chỗ cong
        }
        m_cableTr[i - 1]->setMatrix(L);
        prev = cur;
    }
}

// Giống các ma trận DH A1..A4 của robot_fk.c (alpha = 0)
void ScaraView::setJoints(double q1, double q2, double q3, double q4)
{
    const scara::Config &c = scara::g_cfg;
    m_q1 = q1; m_q2 = q2;

    QMatrix4x4 T1; T1.translate(0, 0, (float)c.l0);              T1.rotate((float)q1, 0, 0, 1);
    QMatrix4x4 T2; T2.translate((float)c.l1, 0, 0);              T2.rotate((float)q2, 0, 0, 1);
    QMatrix4x4 T3; T3.translate((float)c.l2, 0, (float)(q3 - c.k));
    QMatrix4x4 T4; T4.rotate((float)q4, 0, 0, 1);

    m_t1->setMatrix(T1);
    m_t2->setMatrix(T2);
    m_t3->setMatrix(T3);
    m_t4->setMatrix(T4);

    updateCable();
}


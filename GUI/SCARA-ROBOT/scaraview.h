#ifndef SCARAVIEW_H
#define SCARAVIEW_H

#include <QWidget>
#include <QList>
#include <QColor>
#include <QMatrix4x4>
#include <QVector3D>
#include <Qt3DCore/QEntity>
#include <Qt3DCore/QComponent>
#include <Qt3DCore/QTransform>
#include <Qt3DExtras/Qt3DWindow>

class ScaraView : public QWidget
{
    Q_OBJECT
public:
    explicit ScaraView(QWidget *parent = nullptr);
    // q1, q2, q4: độ | q3: mm
    void setJoints(double q1, double q2, double q3, double q4);
    // Bật/tắt hệ trục tọa độ x0..x4
    void setAxesVisible(bool on);

private:
    void buildRobot();
    Qt3DCore::QEntity *addPart(Qt3DCore::QEntity *parent, Qt3DCore::QComponent *mesh,
                               const QColor &color, const QMatrix4x4 &local, bool bright = false);
    Qt3DCore::QEntity *addBox(Qt3DCore::QEntity *p, QVector3D size, QVector3D center, QColor c);
    Qt3DCore::QEntity *addCylZ(Qt3DCore::QEntity *p, float radius, float z0, float z1,
                               QVector3D xy, QColor c);
    Qt3DCore::QEntity *addSphere(Qt3DCore::QEntity *p, float radius, QVector3D center, QColor c);
    Qt3DCore::QEntity *addSegment(Qt3DCore::QEntity *p, QVector3D a, QVector3D b,
                                  float radius, QColor c);
    void addStadium(Qt3DCore::QEntity *p, float len, float halfW, float z0, float z1, QColor c);
    void addLight(const QVector3D &pos, float intensity);
    void addArrow(Qt3DCore::QEntity *p, QVector3D dir, float len, float radius, QColor c);
    void addAxes(Qt3DCore::QEntity *p, const QMatrix4x4 &frame, QVector3D len, float radius);

    Qt3DExtras::Qt3DWindow *m_view = nullptr;
    Qt3DCore::QEntity *m_root = nullptr;
    Qt3DCore::QEntity *m_e1 = nullptr, *m_e2 = nullptr, *m_e3 = nullptr, *m_e4 = nullptr;
    Qt3DCore::QTransform *m_t1 = nullptr, *m_t2 = nullptr, *m_t3 = nullptr, *m_t4 = nullptr;
    QList<Qt3DCore::QEntity *> m_axes;

    void updateCable();
    QList<Qt3DCore::QTransform *> m_cableTr;   // các đoạn nhỏ tạo thành sợi dây
    QVector3D m_capTop0;                       // đỉnh cục đen trên đế (hệ gốc)
    QVector3D m_capTop2, m_capN2;              // đỉnh + pháp tuyến cục đen trên link 2 (hệ frame 2)
    double m_q1 = 0, m_q2 = 0;
};

#endif // SCARAVIEW_H
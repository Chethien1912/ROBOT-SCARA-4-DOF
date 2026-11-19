#ifndef ROBOT_FK_H
#define ROBOT_FK_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Thong so hinh hoc robot (mm)
typedef struct {
    double l0;
    double l1;
    double l2;
    double l3;
    double k;
} robot_fk_config_t;


// Trang thai cac khop
typedef struct {
    double q1;  // Khop quay 1 (degree)
    double q2;  // Khop quay 2 (degree)
    double q3;  // Khop tinh tien (mm)
    double q4;  // Khop quay 4 (degree)
} robot_joint_state_t;


// Ma tran bien doi 4x4
typedef struct {
    double m[4][4];
} robot_matrix4_t;


// Vi tri End Effector
typedef struct {
    double x;
    double y;
    double z;
} robot_position_t;


// Ket qua dong hoc thuan
typedef struct {
    robot_position_t position;
    robot_matrix4_t T04;
} robot_fk_result_t;


// Ham tinh dong hoc thuan
esp_err_t robot_fk_calculate(
    const robot_fk_config_t *config,
    const robot_joint_state_t *joint,
    robot_fk_result_t *result
);

#ifdef __cplusplus
}
#endif

#endif // ROBOT_FK_H
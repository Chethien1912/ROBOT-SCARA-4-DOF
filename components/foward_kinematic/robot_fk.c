#include "robot_fk.h"

#include <math.h>
#include <stddef.h>

// PI
#define ROBOT_FK_PI 3.14159265358979323846


// ========================================
// HAM NOI BO
// ========================================

// Chuyen do sang radian
static double deg_to_rad(double deg)
{
    return deg * ROBOT_FK_PI / 180.0;
}


// Tao ma tran DH
static robot_matrix4_t dh_matrix(
    double theta,
    double d,
    double a,
    double alpha
)
{
    robot_matrix4_t A;

    double t  = deg_to_rad(theta);
    double al = deg_to_rad(alpha);

    double ct = cos(t);
    double st = sin(t);
    double ca = cos(al);
    double sa = sin(al);

    A.m[0][0] = ct;
    A.m[0][1] = -st;
    A.m[0][2] = 0;
    A.m[0][3] = a;

    A.m[1][0] = st * ca;
    A.m[1][1] = ct * ca;
    A.m[1][2] = -sa;
    A.m[1][3] = -d * sa;

    A.m[2][0] = st * sa;
    A.m[2][1] = ct * sa;
    A.m[2][2] = ca;
    A.m[2][3] = d * ca;

    A.m[3][0] = 0.0;
    A.m[3][1] = 0.0;
    A.m[3][2] = 0.0;
    A.m[3][3] = 1.0;

    return A;
}


// Nhan hai ma tran 4x4
static robot_matrix4_t matrix_multiply(
    const robot_matrix4_t *A,
    const robot_matrix4_t *B
)
{
    robot_matrix4_t C = {0};

    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            for (int k = 0; k < 4; k++) {
                C.m[i][j] += A->m[i][k] * B->m[k][j];
            }
        }
    }

    return C;
}


// ========================================
// API CONG KHAI
// ========================================

esp_err_t robot_fk_calculate(
    const robot_fk_config_t *config,
    const robot_joint_state_t *joint,
    robot_fk_result_t *result
)
{
    // Kiem tra con tro dau vao
    if (config == NULL || joint == NULL || result == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // Kiem tra gia tri dau vao
    if (!isfinite(config->l0) ||
        !isfinite(config->l1) ||
        !isfinite(config->l2) ||
        !isfinite(config->l3) ||
        !isfinite(config->k) ||
        !isfinite(joint->q1) ||
        !isfinite(joint->q2) ||
        !isfinite(joint->q3) ||
        !isfinite(joint->q4)) {
        return ESP_ERR_INVALID_ARG;
    }

    // Tao cac ma tran DH
    robot_matrix4_t A1 = dh_matrix(
        joint->q1,
        config->l0,
        0.0,
        0.0
    );

    robot_matrix4_t A2 = dh_matrix(
        joint->q2,
        0.0,
        config->l1,
        0.0
    );

    robot_matrix4_t A3 = dh_matrix(
        0.0,
        joint->q3 - config->k,
        config->l2,
        0.0
    );

    robot_matrix4_t A4 = dh_matrix(
        joint->q4,
        0.0,
        0.0,
        0.0
    );

    // Nhan cac ma tran DH
    robot_matrix4_t T01 = A1;
    robot_matrix4_t T02 = matrix_multiply(&T01, &A2);
    robot_matrix4_t T03 = matrix_multiply(&T02, &A3);
    robot_matrix4_t T04 = matrix_multiply(&T03, &A4);

    // Toa do EE trong he toa do 4
    const double P4[4] = {
        0.0,
        0.0,
        -config->l3,
        1.0
    };

    // Bien doi toa do EE ve he toa do 0
    double P0[4] = {0};

    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            P0[i] += T04.m[i][j] * P4[j];
        }
    }

    // Luu ket qua
    result->position.x = P0[0];
    result->position.y = P0[1];
    result->position.z = P0[2];

    result->T04 = T04;

    return ESP_OK;
}
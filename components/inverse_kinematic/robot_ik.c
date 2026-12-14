#include "robot_ik.h"

#include <math.h>
#include <stddef.h>
#include <stdbool.h>

#define ROBOT_IK_PI 3.14159265358979323846


// =====================================================
// INTERNAL FUNCTIONS
// =====================================================

// Chuyen radian sang degree
static double rad_to_deg(double rad)
{
    return rad * 180.0 / ROBOT_IK_PI;
}


// Kiem tra gioi han mot khop
static bool check_limit(double value, double min, double max)
{
    return (value >= min && value <= max);
}


// Kiem tra gioi han toan bo cac khop
static bool check_joint_limits(
    const robot_joint_state_t *joint
)
{
    if (!check_limit(joint->q1, Q1_MIN, Q1_MAX)) {
        return false;
    }

    if (!check_limit(joint->q2, Q2_MIN, Q2_MAX)) {
        return false;
    }

    if (!check_limit(joint->q3, Q3_MIN, Q3_MAX)) {
        return false;
    }

    if (!check_limit(joint->q4, Q4_MIN, Q4_MAX)) {
        return false;
    }

    return true;
}


// =====================================================
// SOLVE ONE IK BRANCH
// =====================================================
//
// sin_q2 = +sqrt(...)  -> branch +
// sin_q2 = -sqrt(...)  -> branch -
//
// Ham nay CHI tinh toan mot bo nghiem.
// Khong check limit, khong chon nghiem.
// =====================================================

static void solve_branch(
    const robot_ik_config_t *config,
    const robot_ik_target_t *target,
    double sin_q2,
    double cos_q2,
    robot_joint_state_t *joint
)
{
    double l1 = config->l1;
    double l2 = config->l2;

    // -------------------------------------------------
    // q2
    // -------------------------------------------------

    double q2_rad = atan2(
        sin_q2,
        cos_q2
    );

    // -------------------------------------------------
    // q1
    // -------------------------------------------------

    double q1_rad =
        atan2(
            target->y,
            target->x
        )
        -
        atan2(
            l2 * sin_q2,
            l1 + l2 * cos_q2
        );

    // Chuyen sang degree
    double q1 = rad_to_deg(q1_rad);
    double q2 = rad_to_deg(q2_rad);

    // -------------------------------------------------
    // q3
    // -------------------------------------------------

    double q3 =
        target->z
        - config->l0
        + config->k
        + config->l3;

    // -------------------------------------------------
    // q4
    // -------------------------------------------------

    double q4 =
        target->phi
        - q1
        - q2;

    // -------------------------------------------------
    // Luu ket qua
    // -------------------------------------------------

    joint->q1 = q1;
    joint->q2 = q2;
    joint->q3 = q3;
    joint->q4 = q4;
}


// =====================================================
// PUBLIC API
// =====================================================

esp_err_t robot_ik_calculate(
    const robot_ik_config_t *config,
    const robot_ik_target_t *target,
    robot_ik_result_t *result
)
{
    // =================================================
    // CHECK ARGUMENT
    // =================================================

    if (config == NULL ||
        target == NULL ||
        result == NULL) {

        return ESP_ERR_INVALID_ARG;
    }


    // =================================================
    // CHECK FINITE INPUT
    // =================================================

    if (!isfinite(config->l0) ||
        !isfinite(config->l1) ||
        !isfinite(config->l2) ||
        !isfinite(config->l3) ||
        !isfinite(config->k)  ||
        !isfinite(target->x)  ||
        !isfinite(target->y)  ||
        !isfinite(target->z)  ||
        !isfinite(target->phi)) {

        return ESP_ERR_INVALID_ARG;
    }


    // =================================================
    // CHECK ROBOT GEOMETRY
    // =================================================

    if (config->l1 <= 0.0 ||
        config->l2 <= 0.0) {

        return ESP_ERR_INVALID_ARG;
    }


    // =================================================
    // RESET RESULT
    // =================================================

    result->solution_count = 0;


    // =================================================
    // CALCULATE cos(q2)
    // =================================================

    double c2 =
        (
            target->x * target->x +
            target->y * target->y -
            config->l1 * config->l1 -
            config->l2 * config->l2
        )
        /
        (
            2.0 *
            config->l1 *
            config->l2
        );


    // =================================================
    // CHECK WORKSPACE
    // =================================================

    // Cho sai so lam tron 1e-9: tay duoi thang (q2 = 0, r = l1 + l2) tinh tu FK
    // co the cho c2 = 1.0000000000000004. Doan kep ben duoi xu ly phan du.
    if (c2 < -1.0 - 1e-9 || c2 > 1.0 + 1e-9) {
        return ESP_ERR_NOT_FOUND;
    }


    // =================================================
    // PROTECT FLOATING POINT ERROR
    // =================================================

    if (c2 > 1.0) {
        c2 = 1.0;
    }

    if (c2 < -1.0) {
        c2 = -1.0;
    }


    // =================================================
    // CALCULATE |sin(q2)|
    // =================================================

    double s2 = sqrt(
        1.0 - c2 * c2
    );


    // =================================================
    // TEMPORARY CANDIDATE
    // =================================================

    robot_joint_state_t candidate;


    // =================================================
    // BRANCH 1
    // sin(q2) = +sqrt(...)
    // =================================================

    solve_branch(
        config,
        target,
        +s2,
        c2,
        &candidate
    );


    // Check limit
    if (check_joint_limits(&candidate)) {

        result->solution[
            result->solution_count
        ] = candidate;

        result->solution_count++;
    }


    // =================================================
    // BRANCH 2
    // sin(q2) = -sqrt(...)
    // =================================================

    solve_branch(
        config,
        target,
        -s2,
        c2,
        &candidate
    );


    // Check limit
    if (check_joint_limits(&candidate)) {

        result->solution[
            result->solution_count
        ] = candidate;

        result->solution_count++;
    }


    // =================================================
    // CHECK RESULT
    // =================================================

    if (result->solution_count == 0) {
        return ESP_ERR_NOT_FOUND;
    }


    return ESP_OK;
}
#ifndef ROBOT_IK_H
#define ROBOT_IK_H

#include "esp_err.h"
#include "robot_fk.h" // robot_joint_state_t dung chung voi dong hoc thuan

#ifdef __cplusplus
extern "C" {
#endif

#define ROBOT_IK_MAX_SOLUTIONS 2

// =====================================================
// JOINT LIMIT
// =====================================================

#define Q1_MIN (-130.0)
#define Q1_MAX (130.0)

#define Q2_MIN (-130.0)
#define Q2_MAX (130.0)

#define Q3_MIN (-151.0)
#define Q3_MAX (0.0)

#define Q4_MIN (-180.0)
#define Q4_MAX (180.0)

// =====================================================
// ROBOT CONFIG
// =====================================================

typedef struct {
  double l0;
  double l1;
  double l2;
  double l3;
  double k;
} robot_ik_config_t;

// =====================================================
// TARGET
// =====================================================

typedef struct {
  double x;
  double y;
  double z;
  double phi;
} robot_ik_target_t;

// =====================================================
// JOINT STATE
// =====================================================
//
// robot_joint_state_t (q1,q2,q4: degree; q3: mm) duoc dinh nghia
// trong robot_fk.h. Dung chung de main.c co the include ca 2 header
// ma khong bi trung kieu.

// =====================================================
// IK RESULT
// =====================================================

typedef struct {
  robot_joint_state_t solution[ROBOT_IK_MAX_SOLUTIONS];
  int solution_count;
} robot_ik_result_t;

// =====================================================
// API
// =====================================================

esp_err_t robot_ik_calculate(const robot_ik_config_t *config,
                             const robot_ik_target_t *target,
                             robot_ik_result_t *result);

#ifdef __cplusplus
}
#endif

#endif
#ifndef __HOST_ARM_MATH_H__
#define __HOST_ARM_MATH_H__

#include <cstdint>

typedef enum
{
    ARM_MATH_SUCCESS = 0,
    ARM_MATH_ARGUMENT_ERROR = -1,
    ARM_MATH_LENGTH_ERROR = -2,
    ARM_MATH_SIZE_MISMATCH = -3,
    ARM_MATH_NANINF = -4,
    ARM_MATH_SINGULAR = -5,
    ARM_MATH_TEST_FAILURE = -6,
} arm_status;

typedef struct
{
    uint16_t numRows;
    uint16_t numCols;
    float *pData;
} arm_matrix_instance_f32;

#ifdef __cplusplus
extern "C" {
#endif

void arm_mat_init_f32(arm_matrix_instance_f32 *matrix,
                      uint16_t rows,
                      uint16_t columns,
                      float *data);
arm_status arm_mat_add_f32(const arm_matrix_instance_f32 *a,
                           const arm_matrix_instance_f32 *b,
                           arm_matrix_instance_f32 *destination);
arm_status arm_mat_sub_f32(const arm_matrix_instance_f32 *a,
                           const arm_matrix_instance_f32 *b,
                           arm_matrix_instance_f32 *destination);
arm_status arm_mat_mult_f32(const arm_matrix_instance_f32 *a,
                            const arm_matrix_instance_f32 *b,
                            arm_matrix_instance_f32 *destination);
arm_status arm_mat_trans_f32(const arm_matrix_instance_f32 *source,
                             arm_matrix_instance_f32 *destination);
arm_status arm_mat_inverse_f32(const arm_matrix_instance_f32 *source,
                               arm_matrix_instance_f32 *destination);

#ifdef __cplusplus
}
#endif

#endif /* __HOST_ARM_MATH_H__ */

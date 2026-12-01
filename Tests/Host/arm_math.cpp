#include "arm_math.h"

#include <cmath>

void arm_mat_init_f32(arm_matrix_instance_f32 *matrix,
                      uint16_t rows,
                      uint16_t columns,
                      float *data)
{
    matrix->numRows = rows;
    matrix->numCols = columns;
    matrix->pData = data;
}

arm_status arm_mat_add_f32(const arm_matrix_instance_f32 *a,
                           const arm_matrix_instance_f32 *b,
                           arm_matrix_instance_f32 *destination)
{
    if (a->numRows != b->numRows || a->numCols != b->numCols ||
        destination->numRows != a->numRows || destination->numCols != a->numCols)
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    const uint16_t size = a->numRows * a->numCols;
    for (uint16_t i = 0; i < size; i++)
        destination->pData[i] = a->pData[i] + b->pData[i];
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_sub_f32(const arm_matrix_instance_f32 *a,
                           const arm_matrix_instance_f32 *b,
                           arm_matrix_instance_f32 *destination)
{
    if (a->numRows != b->numRows || a->numCols != b->numCols ||
        destination->numRows != a->numRows || destination->numCols != a->numCols)
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    const uint16_t size = a->numRows * a->numCols;
    for (uint16_t i = 0; i < size; i++)
        destination->pData[i] = a->pData[i] - b->pData[i];
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_mult_f32(const arm_matrix_instance_f32 *a,
                            const arm_matrix_instance_f32 *b,
                            arm_matrix_instance_f32 *destination)
{
    if (a->numCols != b->numRows ||
        destination->numRows != a->numRows || destination->numCols != b->numCols)
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    for (uint16_t row = 0; row < destination->numRows; row++)
    {
        for (uint16_t col = 0; col < destination->numCols; col++)
        {
            float sum = 0.0f;
            for (uint16_t index = 0; index < a->numCols; index++)
                sum += a->pData[row * a->numCols + index] *
                       b->pData[index * b->numCols + col];
            destination->pData[row * destination->numCols + col] = sum;
        }
    }
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_trans_f32(const arm_matrix_instance_f32 *source,
                             arm_matrix_instance_f32 *destination)
{
    if (destination->numRows != source->numCols || destination->numCols != source->numRows)
        return ARM_MATH_SIZE_MISMATCH;

    for (uint16_t row = 0; row < source->numRows; row++)
    {
        for (uint16_t col = 0; col < source->numCols; col++)
            destination->pData[col * destination->numCols + row] =
                source->pData[row * source->numCols + col];
    }
    return ARM_MATH_SUCCESS;
}

arm_status arm_mat_inverse_f32(const arm_matrix_instance_f32 *source,
                               arm_matrix_instance_f32 *destination)
{
    if (source->numRows != source->numCols ||
        destination->numRows != source->numRows || destination->numCols != source->numCols ||
        source->numRows > 6)
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    const uint16_t size = source->numRows;
    float augmented[6][12] = {};

    for (uint16_t row = 0; row < size; row++)
    {
        for (uint16_t col = 0; col < size; col++)
            augmented[row][col] = source->pData[row * size + col];
        augmented[row][size + row] = 1.0f;
    }

    for (uint16_t pivot = 0; pivot < size; pivot++)
    {
        uint16_t best_row = pivot;
        float best_value = fabsf(augmented[pivot][pivot]);
        for (uint16_t row = pivot + 1; row < size; row++)
        {
            const float candidate = fabsf(augmented[row][pivot]);
            if (candidate > best_value)
            {
                best_value = candidate;
                best_row = row;
            }
        }

        if (best_value < 1e-12f)
            return ARM_MATH_SINGULAR;

        if (best_row != pivot)
        {
            for (uint16_t col = 0; col < 2 * size; col++)
            {
                const float temporary = augmented[pivot][col];
                augmented[pivot][col] = augmented[best_row][col];
                augmented[best_row][col] = temporary;
            }
        }

        const float divisor = augmented[pivot][pivot];
        for (uint16_t col = 0; col < 2 * size; col++)
            augmented[pivot][col] /= divisor;

        for (uint16_t row = 0; row < size; row++)
        {
            if (row == pivot)
                continue;

            const float factor = augmented[row][pivot];
            for (uint16_t col = 0; col < 2 * size; col++)
                augmented[row][col] -= factor * augmented[pivot][col];
        }
    }

    for (uint16_t row = 0; row < size; row++)
    {
        for (uint16_t col = 0; col < size; col++)
            destination->pData[row * size + col] = augmented[row][size + col];
    }
    return ARM_MATH_SUCCESS;
}

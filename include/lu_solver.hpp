#pragma once

#include <algorithm>

// LU decomposition for 3x3 matrix S.
// S is overwritten by L and U (L with 1's on diagonal not stored).
// pivot stores row swaps (for partial pivoting).
template <typename T>
bool LUDecompose(
    const T& S, 
    T& LU, 
    int pivot[3]
) {
    LU = S; // Copy S to LU
    
    pivot[0] = 0; pivot[1] = 1; pivot[2] = 2;

    for (int k = 0; k < 3; ++k) {
        // Partial pivoting
        float max = fabs(LU.m[k][k]);
        int maxIndex = k;
        for (int i = k + 1; i < 3; ++i) {
            if (fabs(LU.m[i][k]) > max) {
                max = fabs(LU.m[i][k]);
                maxIndex = i;
            }
        }
        if (max == 0.0f)
            return false; // Singular matrix
        
        // Swap rows in LU and pivot
        if (maxIndex != k) {
            std::swap(pivot[k], pivot[maxIndex]);
            for (int j = 0; j < 3; ++j) {
                std::swap(LU.m[k][j], LU.m[maxIndex][j]);
            }
        }
        
        // LU Decomposition steps
        for (int i = k + 1; i < 3; ++i) {
            LU.m[i][k] /= LU.m[k][k];
            for (int j = k + 1; j < 3; ++j) {
                LU.m[i][j] -= LU.m[i][k] * LU.m[k][j];
            }
        }
    }
    return true;
}

// Solve LU x = b for x, using forward and backward substitution.
// pivot contains row swaps.
template <typename T>
void LUSolve(
    const T& LU, 
    const int pivot[3], 
    const float b[3], 
    float x[3]
) {
    float y[3];
    
    // Apply row permutations to b -> y
    for (int i = 0; i < 3; ++i)
        y[i] = b[pivot[i]];
    
    // Forward substitution Ly = Pb
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < i; ++j)
            y[i] -= LU.m[i][j] * y[j];
    }
    
    // Backward substitution Ux = y
    for (int i = 2; i >= 0; --i) {
        for (int j = i + 1; j < 3; ++j)
            y[i] -= LU.m[i][j] * x[j];
        x[i] = y[i] / LU.m[i][i];
    }
}

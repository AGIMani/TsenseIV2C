#pragma once
namespace tsensei::npref {
// The reference uses NumPy's ILP64 OpenBLAS for float64 matrix products.
// Matrices below are row-major, strides and leading dimensions are in doubles.
void gemm(bool transpose_a, bool transpose_b, int m, int n, int k,
          const double* a, int lda, const double* b, int ldb, double* c, int ldc);
void gemv(bool transpose, int m, int n, const double* a, int lda,
          const double* x, int incx, double* y, int incy);
double dot(int n, const double* a, const double* b, int inca = 1, int incb = 1);
void syrk(bool transpose, int n, int k, const double* a, int lda, double* c, int ldc);
double sum(const double* values, int count);
double exp64(double value);
double power15(double value);
void wrist_svd_normal(const double* centered3x3, double* normal);
}

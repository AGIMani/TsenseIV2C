#include "numpy_math.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>
#include <immintrin.h>

namespace {
using I64 = int64_t;
constexpr int row_major = 101, no_trans = 111, trans = 112, upper = 121;
extern "C" {
double scipy_cblas_ddot64_(I64, const double*, I64, const double*, I64);
void scipy_cblas_dgemm64_(int,int,int,I64,I64,I64,double,const double*,I64,const double*,I64,double,double*,I64);
void scipy_cblas_dgemv64_(int,int,I64,I64,double,const double*,I64,const double*,I64,double,double*,I64);
void scipy_cblas_dsyrk64_(int,int,int,I64,I64,double,const double*,I64,double,double*,I64);
void scipy_dgesdd_64_(const char*,const I64*,const I64*,double*,const I64*,double*,double*,const I64*,double*,const I64*,double*,const I64*,I64*,I64*);
__m512d __svml_exp8_ha(__m512d);
__m512d __svml_pow8_ha(__m512d, __m512d);
}
__attribute__((target("avx512f"))) double vector_exp(double v) {
    return _mm_cvtsd_f64(_mm512_castpd512_pd128(__svml_exp8_ha(_mm512_set1_pd(v))));
}
__attribute__((target("avx512f"))) double vector_power15(double v) {
    return _mm_cvtsd_f64(_mm512_castpd512_pd128(__svml_pow8_ha(_mm512_set1_pd(v), _mm512_set1_pd(1.5))));
}
}
namespace tsensei::npref {
void gemm(bool ta, bool tb, int m, int n, int k, const double* a, int lda,
          const double* b, int ldb, double* c, int ldc) {
    scipy_cblas_dgemm64_(row_major, ta ? trans : no_trans, tb ? trans : no_trans,
                        m,n,k,1.,a,lda,b,ldb,0.,c,ldc);
}
void gemv(bool ta, int m, int n, const double* a, int lda,
          const double* x, int incx, double* y, int incy) {
    scipy_cblas_dgemv64_(row_major,ta ? trans : no_trans,m,n,1.,a,lda,x,incx,0.,y,incy);
}
double dot(int n, const double* a, const double* b, int inca, int incb) {
    return scipy_cblas_ddot64_(n,a,inca,b,incb);
}
void syrk(bool ta, int n, int k, const double* a, int lda, double* c, int ldc) {
    scipy_cblas_dsyrk64_(row_major,upper,ta ? trans : no_trans,n,k,1.,a,lda,0.,c,ldc);
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j) c[j*ldc+i] = c[i*ldc+j];
}
double sum(const double* a, int n) {
    // Order used by NumPy's contiguous float64 pairwise reduction.
    if (n < 8) {
        double s = -0.;
        for (int i = 0; i < n; ++i) s += a[i];
        return s;
    }
    if (n > 128) {
        const int split = (n / 2) & ~7;
        return sum(a, split) + sum(a + split, n - split);
    }
    double r[8];
    for (int j = 0; j < 8; ++j) r[j] = a[j];
    int i = 8;
    for (; i + 7 < n; i += 8) for (int j = 0; j < 8; ++j) r[j] += a[i+j];
    double s = ((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));
    for (; i < n; ++i) s += a[i];
    return s;
}
namespace {
bool use_avx512_math() {
    return __builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512dq") &&
           __builtin_cpu_supports("avx512bw") && __builtin_cpu_supports("avx512vl") &&
           __builtin_cpu_supports("avx512cd");
}
}
double exp64(double v) {
    if (use_avx512_math()) return vector_exp(v);
    return std::exp(v);
}
double power15(double v) {
    if (use_avx512_math()) return vector_power15(v);
    return std::pow(v, 1.5);
}
void wrist_svd_normal(const double* p, double* normal) {
    // np.linalg.svd(..., full_matrices=True) uses DGESDD with column-major inputs.
    const I64 n = 3;
    const char mode = 'A';
    double a[9], u[9], vt[9], s[3], query = 0;
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) a[3*j+i] = p[3*i+j];
    I64 iwork[24]{}, info = 0, lwork = -1;
    scipy_dgesdd_64_(&mode,&n,&n,a,&n,s,u,&n,vt,&n,&query,&lwork,iwork,&info);
    if (info != 0) throw std::runtime_error("wrist SVD workspace query failed");
    lwork = static_cast<I64>(query);
    std::vector<double> work(static_cast<size_t>(lwork));
    scipy_dgesdd_64_(&mode,&n,&n,a,&n,s,u,&n,vt,&n,work.data(),&lwork,iwork,&info);
    if (info != 0) throw std::invalid_argument("invalid wrist SVD input");
    for (int j = 0; j < 3; ++j) normal[j] = vt[3*j+2];
}
}

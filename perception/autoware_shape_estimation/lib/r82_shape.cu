// Copyright 2018 Autoware Foundation. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// R82 offline adaptation of BoundingBoxShapeModel::optimize and
// calcClosenessCriterion. Keep host float angle sequence, projected
// distances, point order, promotion to double for 1.0/d and first-maximum ties.
#include "r82_shape.hpp"
#include <cuda_runtime.h>
#include <math_constants.h>
#include <cmath>
#include <climits>
#include <vector>

namespace r82_shape {
namespace {
constexpr int B = 128;
constexpr int A = 91;

__device__ inline void project(Point p, Axis a, float &x, float &y) {
  x = __fadd_rn(__fmul_rn(p.x,a.c), __fmul_rn(p.y,a.s));
  y = __fadd_rn(__fmul_rn(p.x,-a.s), __fmul_rn(p.y,a.c));
}

__global__ void score(
  const Point * pts, const int * starts, const Axis * axes, float * out)
{
  const int c=blockIdx.x, j=blockIdx.y;
  const int i=threadIdx.x;
  const int lo=starts[c], hi=starts[c+1];
  if (lo==hi) { if (!i) out[c*A+j]=-1.0f; return; }
  const Axis a=axes[j];
  __shared__ float xlo[B], xhi[B], ylo[B], yhi[B];
  __shared__ double contributions[B];
  float xmin=CUDART_INF_F, xmax=-CUDART_INF_F, ymin=CUDART_INF_F, ymax=-CUDART_INF_F;
  for (int q=lo+i; q<hi; q+=B) {
    float x,y;
    project(pts[q],a,x,y);
    xmin=fminf(xmin,x); xmax=fmaxf(xmax,x);
    ymin=fminf(ymin,y); ymax=fmaxf(ymax,y);
  }
  xlo[i]=xmin; xhi[i]=xmax; ylo[i]=ymin; yhi[i]=ymax;
  __syncthreads();
  for (int s=B/2; s; s>>=1) {
    if (i<s) {
      xlo[i]=fminf(xlo[i],xlo[i+s]); xhi[i]=fmaxf(xhi[i],xhi[i+s]);
      ylo[i]=fminf(ylo[i],ylo[i+s]); yhi[i]=fmaxf(yhi[i],yhi[i+s]);
    }
    __syncthreads();
  }
  float beta=0;
  for (int base=lo; base<hi; base+=B) {
    const int q=base+i;
    if (q<hi) {
      float x,y;
      project(pts[q],a,x,y);
      const float dx=fminf(xhi[0]-x,x-xlo[0]);
      const float dy=fminf(yhi[0]-y,y-ylo[0]);
      const float ds=fminf(dx*dx,dy*dy);
      contributions[i]=ds>0.16f ? 0.0 : __ddiv_rn(1.0, static_cast<double>(fmaxf(ds,0.01f)));
    }
    __syncthreads();
    // Preserving the original serial rounding avoids changing headings on nearly tied scores.
    if (!i) {
      const int count=(hi-base<B?hi-base:B);
      for (int k=0;k<count;++k)
        beta=__double2float_rn(__dadd_rn(static_cast<double>(beta),contributions[k]));
    }
    __syncthreads();
  }
  if (!i) out[c*A+j]=beta;
}

template<typename T> struct Buffer {
  T *ptr=nullptr;
  size_t count=0;
  cudaError_t ensure(size_t n) {
    if (count>=n) return cudaSuccess;
    T *p=nullptr;
    auto e=cudaMalloc(reinterpret_cast<void **>(&p),n*sizeof(T));
    if (e!=cudaSuccess) return e;
    if (ptr) cudaFree(ptr);
    ptr=p; count=n;
    return cudaSuccess;
  }
  ~Buffer() { if (ptr) cudaFree(ptr); }
};
struct Workspace {
  Buffer<Point> xy;
  Buffer<Axis> axes;
  Buffer<int> starts;
  Buffer<float> scores;
  std::vector<float> host;
};
thread_local const void *current=nullptr;
thread_local float current_theta=-1.0f;
} // namespace

Scope::Scope(const void *ptr,float theta): previous_(current),old_theta_(current_theta) {
  current=ptr; current_theta=theta;
}
Scope::~Scope() { current=previous_; current_theta=old_theta_; }
bool lookup(const void *ptr,double &theta) {
  if (ptr && current==ptr && current_theta>=0 && std::isfinite(current_theta)) {
    theta=static_cast<double>(current_theta);
    return true;
  }
  return false;
}

const char *batch(
  const std::vector<Point> &xy, const std::vector<int> &starts,
  const std::vector<Axis> &axes, std::vector<float> &theta)
{
  if (starts.empty() || starts.front()!=0 || starts.size()>65536 || axes.size()!=A ||
      xy.size()>static_cast<size_t>(INT_MAX-B) || starts.back()!=static_cast<int>(xy.size()))
    return "invalid R82 shape batch";
  const int n=static_cast<int>(starts.size())-1;
  theta.assign(n,-1.0f);
  if (!n || xy.empty()) return nullptr;
  for (int k=0;k<n;++k) if (starts[k+1]<starts[k]) return "invalid R82 offsets";
  static thread_local Workspace w;
  w.host.resize(n*A);
#define R82_TRY(expr) do { const cudaError_t err=(expr); if (err!=cudaSuccess) return cudaGetErrorString(err); } while(0)
  R82_TRY(w.xy.ensure(xy.size()));
  R82_TRY(w.axes.ensure(A));
  R82_TRY(w.starts.ensure(n+1));
  R82_TRY(w.scores.ensure(n*A));
  R82_TRY(cudaMemcpy(w.xy.ptr,xy.data(),xy.size()*sizeof(Point),cudaMemcpyHostToDevice));
  R82_TRY(cudaMemcpy(w.axes.ptr,axes.data(),A*sizeof(Axis),cudaMemcpyHostToDevice));
  R82_TRY(cudaMemcpy(w.starts.ptr,starts.data(),(n+1)*sizeof(int),cudaMemcpyHostToDevice));
  score<<<dim3(n,A),B>>>(w.xy.ptr,w.starts.ptr,w.axes.ptr,w.scores.ptr);
  R82_TRY(cudaGetLastError());
  R82_TRY(cudaMemcpy(w.host.data(),w.scores.ptr,n*A*sizeof(float),cudaMemcpyDeviceToHost));
#undef R82_TRY
  for (int k=0;k<n;++k) {
    if (starts[k]==starts[k+1]) continue;
    const float *q=w.host.data()+k*A;
    int best=0;
    for(int j=0;j<A;++j) {
      if (!std::isfinite(q[j]) || q[j]<0) return "invalid R82 score";
      if (q[j]>q[best]) best=j;
    }
    theta[k]=axes[best].theta;
  }
  return nullptr;
}
}  // namespace r82_shape

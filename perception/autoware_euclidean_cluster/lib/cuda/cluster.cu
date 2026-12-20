#include "cluster.hpp"

#include <cuda_runtime.h>
#include <cub/device/device_radix_sort.cuh>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

namespace {
using Key = unsigned long long;
constexpr Key invalid_key = ~Key(0);
constexpr int block_size = 256;
constexpr int max_count = 1 << 25;

bool cuda_ok(cudaError_t rc, int line) {
  if (rc == cudaSuccess) return true;
  std::fprintf(stderr, "cluster_gpu: CUDA failure at line %d: %s\n", line, cudaGetErrorString(rc));
  return false;
}
#define R82_CUDA(call) do { if (!cuda_ok((call), __LINE__)) return false; } while (0)

struct Scratch {
  int capacity = 0;
  int device = -1;
  cudaStream_t stream = nullptr;
  float3 *points = nullptr;
  int *owner = nullptr, *parent = nullptr, *head = nullptr, *next = nullptr, *output = nullptr;
  Key *keys = nullptr, *sorted_keys = nullptr;
  int *indices = nullptr, *sorted_indices = nullptr;
  void *tmp = nullptr;
  size_t tmp_bytes = 0;

  Scratch() = default;
  Scratch(const Scratch &) = delete;
  Scratch &operator=(const Scratch &) = delete;
  ~Scratch() { release(); }

  void release() {
    if (device == -1) return;
    int current = -1;
    if (cudaGetDevice(&current) != cudaSuccess) return;
    if (device != current && cudaSetDevice(device) != cudaSuccess) return;
    if (stream) cudaStreamSynchronize(stream);
    cudaFree(points); cudaFree(owner); cudaFree(parent); cudaFree(head); cudaFree(next);
    cudaFree(output); cudaFree(keys); cudaFree(sorted_keys); cudaFree(indices);
    cudaFree(sorted_indices); cudaFree(tmp);
    if (stream) cudaStreamDestroy(stream);
    if (device != current) cudaSetDevice(current);
    capacity = 0; device = -1; stream = nullptr; points = nullptr;
    owner = parent = head = next = output = indices = sorted_indices = nullptr;
    keys = sorted_keys = nullptr; tmp = nullptr; tmp_bytes = 0;
  }

  bool reserve(int n, bool voxel) {
    int current = -1;
    R82_CUDA(cudaGetDevice(&current));
    if (device == current && n <= capacity && (!voxel || tmp)) return true;
    release();
    device = current;
    int m = 1024;
    while (m < n) m *= 2;
    R82_CUDA(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
    R82_CUDA(cudaMalloc(&points, m * sizeof(float3)));
    R82_CUDA(cudaMalloc(&owner, m * sizeof(int)));
    R82_CUDA(cudaMalloc(&parent, m * sizeof(int)));
    R82_CUDA(cudaMalloc(&head, 2 * m * sizeof(int)));
    R82_CUDA(cudaMalloc(&next, m * sizeof(int)));
    R82_CUDA(cudaMalloc(&output, (m + 1) * sizeof(int)));
    if (voxel) {
      R82_CUDA(cudaMalloc(&keys, m * sizeof(Key)));
      R82_CUDA(cudaMalloc(&sorted_keys, m * sizeof(Key)));
      R82_CUDA(cudaMalloc(&indices, m * sizeof(int)));
      R82_CUDA(cudaMalloc(&sorted_indices, m * sizeof(int)));
      R82_CUDA(cub::DeviceRadixSort::SortPairs(nullptr, tmp_bytes, keys, sorted_keys, indices,
                                               sorted_indices, m, 0, 64, stream));
      R82_CUDA(cudaMalloc(&tmp, tmp_bytes));
    }
    capacity = m;
    return true;
  }
};

__device__ bool finite3(float3 p) { return isfinite(p.x) && isfinite(p.y) && isfinite(p.z); }

__global__ void key_voxels(const float3 *p, int n, float inv_leaf, Key *keys, int *ids, int *err) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  ids[i] = i;
  const float3 v = p[i];
  if (!finite3(v)) { keys[i] = invalid_key; return; }
  constexpr int limit = 1 << 20;
  int x = __float2int_rd(__fmul_rn(v.x, inv_leaf));
  int y = __float2int_rd(__fmul_rn(v.y, inv_leaf));
  int z = __float2int_rd(__fmul_rn(v.z, inv_leaf));
  if (x < -limit || x >= limit || y < -limit || y >= limit || z < -limit || z >= limit) {
    keys[i] = invalid_key;
    atomicExch(err, 1);
    return;
  }
  keys[i] = Key(x + limit) | (Key(y + limit) << 21) | (Key(z + limit) << 42);
}

// A stable radix sort puts the first input of each voxel first. Each run has a single writer.
// Summing in input order avoids nondeterministic floating-point atomic additions.
__global__ void centroid(float3 *p, int n, const Key *key, const int *ids, int *owner) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  Key k = key[i];
  if (k == invalid_key) { owner[ids[i]] = -1; return; }
  if (i > 0 && key[i - 1] == k) return;
  int j = i, root = ids[i];
  float3 acc = make_float3(0, 0, 0);
  while (j < n && key[j] == k) {
    int idx = ids[j++];
    owner[idx] = root;
    float3 v = p[idx];
    acc.x += v.x; acc.y += v.y; acc.z += v.z;
  }
  float count = static_cast<float>(j - i);
  p[root] = make_float3(acc.x / count, acc.y / count, acc.z / count);
}

__device__ unsigned int bucket(int x, int y, int z, unsigned int mask) {
  return ((static_cast<unsigned int>(x)*73856093u) ^
          (static_cast<unsigned int>(y)*19349663u) ^
          (static_cast<unsigned int>(z)*83492791u)) & mask;
}

// Compute cells with double division to prevent loss of precision near cell boundaries.
// Hash collisions only add distance checks and never create edges by themselves.
__device__ int3 cell(float3 p, float r) {
  return make_int3(__double2int_rd(double(p.x) / r), __double2int_rd(double(p.y) / r),
                   __double2int_rd(double(p.z) / r));
}
__global__ void bin_points(const float3 *p, int n, float r, bool voxel, int *owner,
                           int *parent, int *head, int *next, unsigned mask, int *err) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  if (!voxel) owner[i] = finite3(p[i]) ? i : -1;
  if (owner[i] != i) return;
  int3 c = cell(p[i], r);
  constexpr int lim = 1 << 29;
  if (c.x < -lim || c.x > lim || c.y < -lim || c.y > lim || c.z < -lim || c.z > lim) {
    atomicExch(err, 1);
    // Keep a valid isolated parent. Frame is discarded on host.
    parent[i] = i;
    return;
  }
  parent[i] = i;
  next[i] = atomicExch(head + bucket(c.x,c.y,c.z,mask), i);
}

__device__ int root_of(int *parent, int x) {
  while (true) {
    int y = atomicAdd(parent + x, 0);
    if (y == x) return x;
    int z = atomicAdd(parent + y, 0);
    if (z != y) atomicCAS(parent + x, y, z);
    x = z;
  }
}
__device__ void join(int *parent, int a, int b) {
  while (true) {
    a = root_of(parent, a);
    b = root_of(parent, b);
    if (a == b) return;
    const int hi = a > b ? a : b, lo = a > b ? b : a;
    if (atomicCAS(parent + hi, hi, lo) == hi) return;
  }
}
__global__ void connect(const float3 *p, int n, float r, const int *owner, int *parent,
                        const int *head, const int *next, unsigned mask, const int *err) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n || *err || owner[i] != i) return;
  float3 a = p[i];
  int3 c = cell(a, r);
  float r2 = __fmul_rn(r, r);
  for (int dz = -1; dz <= 1; ++dz) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        for (int j = head[bucket(c.x+dx,c.y+dy,c.z+dz,mask)]; j >= 0; j = next[j]) {
          if (j >= i) continue;
          float3 b = p[j];
          float x = a.x - b.x, y = a.y - b.y, z = a.z - b.z;
          float d2 = __fadd_rn(__fadd_rn(__fmul_rn(x,x), __fmul_rn(y,y)), __fmul_rn(z,z));
          if (d2 < r2) join(parent, i, j);
        }
      }
    }
  }
}
__global__ void scatter(int n, const int *owner, const int *parent, int *output) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;
  int j = owner[i];
  while (j >= 0 && j != parent[j]) j = parent[j];
  output[i] = j;
}
} // namespace

bool cluster_gpu(const float *xyz, int n, float leaf, float radius, std::vector<int> &labels) {
  static_assert(sizeof(float3) == 3 * sizeof(float), "XYZ layout mismatch");
  labels.clear();
  if (n < 0 || n > max_count || (!xyz && n) || !std::isfinite(radius) || radius <= 0 ||
      !std::isfinite(radius * radius) || radius * radius == 0 || !std::isfinite(leaf) ||
      leaf < 0 || (leaf > 0 && !std::isfinite(1.f / leaf))) return false;
  if (!n) return true;
  thread_local Scratch primary, secondary;
  const bool voxel = leaf > 0;
  auto &s = voxel ? secondary : primary;
  if (!s.reserve(n, voxel)) return false;
  const int grid = (n + block_size - 1) / block_size;
  const unsigned mask = 2u * unsigned(s.capacity) - 1u;
  R82_CUDA(cudaMemsetAsync(s.head, 0xff, (mask + 1u) * sizeof(int), s.stream));
  R82_CUDA(cudaMemsetAsync(s.output + n, 0, sizeof(int), s.stream));
  R82_CUDA(cudaMemcpyAsync(s.points, xyz, n * sizeof(float3), cudaMemcpyHostToDevice, s.stream));
  if (voxel) {
    key_voxels<<<grid, block_size, 0, s.stream>>>(s.points, n, 1.f/leaf, s.keys, s.indices, s.output + n);
    R82_CUDA(cudaGetLastError());
    size_t size = s.tmp_bytes;
    R82_CUDA(cub::DeviceRadixSort::SortPairs(s.tmp, size, s.keys, s.sorted_keys, s.indices,
                                             s.sorted_indices, n, 0, 64, s.stream));
    centroid<<<grid, block_size, 0, s.stream>>>(s.points, n, s.sorted_keys, s.sorted_indices, s.owner);
    R82_CUDA(cudaGetLastError());
  }
  bin_points<<<grid, block_size, 0, s.stream>>>(s.points, n, radius, voxel, s.owner, s.parent,
                                                s.head, s.next, mask, s.output+n);
  R82_CUDA(cudaGetLastError());
  connect<<<grid, block_size, 0, s.stream>>>(s.points, n, radius, s.owner, s.parent, s.head,
                                             s.next, mask, s.output+n);
  R82_CUDA(cudaGetLastError());
  scatter<<<grid, block_size, 0, s.stream>>>(n, s.owner, s.parent, s.output);
  R82_CUDA(cudaGetLastError());
  labels.resize(n + 1);
  R82_CUDA(cudaMemcpyAsync(labels.data(), s.output, (n+1) * sizeof(int), cudaMemcpyDeviceToHost, s.stream));
  R82_CUDA(cudaStreamSynchronize(s.stream));
  if (labels.back()) { labels.clear(); return false; }
  labels.pop_back();
  return true;
}

#pragma once
#include <vector>

// Input xyz is packed XYZXYZ ... in metres. leaf == 0 skips voxelization.
// Each valid point gets the smallest original input index in its component.
// Non-finite points get -1. A false return invalidates the entire frame.
// Component size filtering and point selection are left to the caller.
bool cluster_gpu(const float *xyz, int n, float leaf, float radius,
                 std::vector<int> &labels);

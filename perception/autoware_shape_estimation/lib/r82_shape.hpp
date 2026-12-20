// Offline R82. Original L-shape objective and tie-breaking are retained.
#pragma once
#include <cstddef>
#include <vector>

namespace r82_shape {
struct Point { float x, y; };
struct Axis { float theta, c, s; };

// xy is packed in the same order as the input PCL clouds. empty ranges use the native path.
const char * batch(
  const std::vector<Point> & xy, const std::vector<int> & starts,
  const std::vector<Axis> & axes, std::vector<float> & theta);

// Overrides are scoped to a concrete PCL object and one callback thread.
struct Scope {
  Scope(const void * ptr, float theta);
  ~Scope();
  Scope(const Scope &) = delete;
  Scope & operator=(const Scope &) = delete;
private:
  const void * previous_;
  float old_theta_;
};
bool lookup(const void * ptr, double & theta);
}  // namespace r82_shape

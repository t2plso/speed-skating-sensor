#pragma once

#include <math.h>

struct Quaternion {
  float w;
  float x;
  float y;
  float z;
};

inline float dot(const Quaternion &a, const Quaternion &b) {
  return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

inline bool normalize(Quaternion &q) {
  const float normSquared = dot(q, q);
  if (!isfinite(normSquared) || normSquared < 1.0e-12f) {
    return false;
  }

  const float inverseNorm = 1.0f / sqrtf(normSquared);
  q.w *= inverseNorm;
  q.x *= inverseNorm;
  q.y *= inverseNorm;
  q.z *= inverseNorm;
  return isfinite(q.w) && isfinite(q.x) && isfinite(q.y) && isfinite(q.z);
}

inline Quaternion conjugate(const Quaternion &q) {
  return {q.w, -q.x, -q.y, -q.z};
}

// Hamilton product, with scalar-first components (w, x, y, z).
inline Quaternion multiply(const Quaternion &a, const Quaternion &b) {
  return {
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

#pragma once

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]
#define SKEW_SYM_MATRX(v) 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0

template <typename point_type>
inline double sqr_distance(const point_type &p1, const point_type &p2) {
  return (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) +
         (p1.z - p2.z) * (p1.z - p2.z);
}

template <typename point_type> inline double square_len(const point_type &p) {
  return p.x * p.x + p.y * p.y + p.z * p.z;
}

template <typename point_type> inline double length(const point_type &p) {
  return std::sqrt(square_len(p));
}

template <typename point_type>
inline double distance(const point_type &p1, const point_type &p2) {
  return std::sqrt(sqr_distance(p1, p2));
}
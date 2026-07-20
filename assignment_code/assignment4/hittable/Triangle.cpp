#include "Triangle.hpp"

#include <iostream>
#include <stdexcept>

#include <glm/common.hpp>
#include <glm/gtx/string_cast.hpp>

#include "Plane.hpp"

namespace GLOO {
Triangle::Triangle(const glm::vec3& p0,
                   const glm::vec3& p1,
                   const glm::vec3& p2,
                   const glm::vec3& n0,
                   const glm::vec3& n1,
                   const glm::vec3& n2) {
  positions_.resize(3);
  normals_.resize(3);
  positions_[0] = p0;
  positions_[1] = p1;
  positions_[2] = p2;
  normals_[0] = n0;
  normals_[1] = n1;
  normals_[2] = n2;
}

Triangle::Triangle(const std::vector<glm::vec3>& positions,
                   const std::vector<glm::vec3>& normals) {
  positions_ = positions;
  normals_ = normals;
}

bool Triangle::Intersect(const Ray& ray, float t_min, HitRecord& record) const {

  const float eps = 1e-8f;
  const glm::vec3& v0 = positions_[0];
  const glm::vec3& v1 = positions_[1];
  const glm::vec3& v2 = positions_[2];

  glm::vec3 edge1 = v1 - v0;
  glm::vec3 edge2 = v2 - v0;
  glm::vec3 dir = ray.GetDirection();
  glm::vec3 orig = ray.GetOrigin();
  glm::vec3 b = orig - v0;

  float detA = glm::determinant(glm::mat3(-dir, edge1, edge2));

  float detT = glm::determinant(glm::mat3(b, edge1, edge2));
  float t = detT / detA;

  float detU = glm::determinant(glm::mat3(-dir, b, edge2));
  float u = detU / detA;

  float detV = glm::determinant(glm::mat3(-dir, edge1, b));
  float v = detV / detA;

  if (u < 0.0f || v < 0.0f || u + v > 1.0f)
    return false;

  if (t < t_min || t > record.time)
    return false;

  float w = 1.0f - u - v;
  glm::vec3 interp_normal = glm::normalize(
      w * normals_[0] + u * normals_[1] + v * normals_[2]
    );

  record.time = t;
  record.normal = interp_normal;
  return true;
}
}  // namespace GLOO

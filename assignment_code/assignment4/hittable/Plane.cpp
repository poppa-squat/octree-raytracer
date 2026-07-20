#include "Plane.hpp"

namespace GLOO {
bool Plane::Intersect(const Ray& ray, float t_min, HitRecord& record) const {
  // TODO: Implement ray-plane intersection.

  float n_dot = glm::dot(normal_, ray.GetDirection());

  if (n_dot == 0) {
    return false;
  }

  float t_intersect = (d_ - glm::dot(normal_, ray.GetOrigin())) / n_dot;

  if (t_intersect > t_min) {
    if (t_intersect < record.time) {
      record.time = t_intersect;

      glm::vec3 plane_normal = glm::normalize(normal_);
      record.normal = plane_normal;
      return true;
    }
  }
  return false;
}
}  // namespace GLOO

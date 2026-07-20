#include "Illuminator.hpp"

#include <limits>
#include <stdexcept>

#include <glm/geometric.hpp>

#include "gloo/lights/DirectionalLight.hpp"
#include "gloo/lights/PointLight.hpp"
#include "gloo/SceneNode.hpp"

namespace GLOO {
void Illuminator::GetIllumination(const LightComponent& light_component,
                                  const glm::vec3& world_pos,
                                  glm::vec3& dir_to_light,
                                  glm::vec3& intensity,
                                  float& dist_to_light) {
  // Calculation will be done in world space.

  auto light_ptr = light_component.GetLightPtr();
  if (light_ptr->GetType() == LightType::Directional) {
    auto directional_light_ptr = static_cast<DirectionalLight*>(light_ptr);
    dir_to_light = -directional_light_ptr->GetDirection();
    intensity = directional_light_ptr->GetDiffuseColor();
    dist_to_light = std::numeric_limits<float>::max();
  } else if (light_ptr->GetType() == LightType::Point) {  // TODO: Implement point light.
    auto point_light_ptr = static_cast<PointLight*>(light_ptr);

    glm::vec3 light_pos = light_component.GetNodePtr()->GetTransform().GetPosition();
    glm::vec3 light_vec = light_pos - world_pos;

    dist_to_light = glm::length(light_vec);
    dir_to_light  = glm::normalize(light_vec);

    glm::vec3 attenuation = point_light_ptr->GetAttenuation();
    float dist2 = dist_to_light * dist_to_light;
    float attenuation_factor = 1.0f / (attenuation.z * dist2);
    intensity = point_light_ptr->GetDiffuseColor() * attenuation_factor;
  }
}
}  // namespace GLOO

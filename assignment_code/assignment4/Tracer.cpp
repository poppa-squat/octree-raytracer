#include "Tracer.hpp"

#include <glm/gtx/string_cast.hpp>
#include <stdexcept>
#include <algorithm>
#include <cmath>

#include "gloo/Transform.hpp"
#include "gloo/components/MaterialComponent.hpp"
#include "gloo/lights/AmbientLight.hpp"

#include "gloo/Image.hpp"
#include "Illuminator.hpp"

namespace GLOO {
void Tracer::Render(const Scene& scene, const std::string& output_file) {
  scene_ptr_ = &scene;

  auto& root = scene_ptr_->GetRootNode();
  tracing_components_ = root.GetComponentPtrsInChildren<TracingComponent>();
  light_components_ = root.GetComponentPtrsInChildren<LightComponent>();


  Image image(image_size_.x, image_size_.y);

  size_t aspect = image_size_.x / image_size_.y;

  for (size_t y = 0; y < image_size_.y; y++) {
    for (size_t x = 0; x < image_size_.x; x++) {
      // TODO: For each pixel, cast a ray, and update its value in the image.

      float ndc_x = (x + 0.5f) / image_size_.x;
      float ndc_y = (y + 0.5f) / image_size_.y;

      float sx =  2.0f * ndc_x - 1.0f;
      float sy =  -1.0f + 2.0f * ndc_y;

      glm::vec2 point(sx * aspect, sy);

      Ray ray = camera_.GenerateRay(point);
      HitRecord record = HitRecord();

      glm::vec3 pixel_color = TraceRay(ray, max_bounces_, record);
      // std::cout << "v = (" << pixel_color.x << ", " << pixel_color.y << ", " << pixel_color.z << ")\n";
      image.SetPixel(x, y, pixel_color);

    }
  }

  if (output_file.size())
    image.SavePNG(output_file);
}


glm::vec3 Tracer::TraceRay(const Ray& ray,
                           size_t bounces,
                           HitRecord& record) const {
  // TODO: Compute the color for the cast ray.
  const float eps = 1e-4f;

  const TracingComponent* keeper = nullptr;
  for (auto* tracing_component : tracing_components_) {
    glm::mat4 local_to_world = tracing_component->GetNodePtr()->GetTransform().GetLocalToWorldMatrix();
    glm::mat4 world_to_local = glm::inverse(local_to_world);
    const glm::vec3 local_dir = glm::vec3(world_to_local * glm::vec4(ray.GetDirection(), 0.0f));
    const glm::vec3 local_origin = glm::vec3(world_to_local * glm::vec4(ray.GetOrigin(), 1.0f));
    Ray local_ray(local_origin, local_dir);
    if (tracing_component->GetHittable().Intersect(local_ray, 1e-4f, record)) {
      keeper = tracing_component;
    }
  }
  if (keeper == nullptr) {
    return GetBackgroundColor(ray.GetDirection());
  }

  glm::mat4 local_to_world = keeper->GetNodePtr()->GetTransform().GetLocalToWorldMatrix();
  glm::mat4 world_to_local = glm::inverse(local_to_world);
  
  const glm::vec3 local_dir = glm::vec3(world_to_local * glm::vec4(ray.GetDirection(), 0.0f));
  const glm::vec3 local_origin = glm::vec3(world_to_local * glm::vec4(ray.GetOrigin(), 1.0f));
  Ray local_ray(local_origin, local_dir);
  glm::vec3 local_pos = local_ray.At(record.time);
  
  glm::vec3 local_dir_normalized = glm::normalize(local_dir);
  glm::vec3 local_to_camera = -local_dir_normalized;
  glm::vec3 local_normal = record.normal;

  if (glm::dot(local_to_camera, local_normal) < -0.01f) {
    local_normal = -local_normal;
  }
  
  glm::vec3 world_pos = glm::vec3(local_to_world * glm::vec4(local_pos, 1.0f));
  
  glm::mat3 normal_matrix = glm::transpose(glm::inverse(glm::mat3(local_to_world)));
  glm::vec3 world_normal = glm::normalize(normal_matrix * local_normal);

  glm::vec3 ray_dir_normalized = glm::normalize(ray.GetDirection());

  glm::vec3 pixel_color(0.0f);

  auto* material_component = keeper->GetNodePtr()->GetComponentPtr<MaterialComponent>();
  
  const Material& material = material_component->GetMaterial();
  
  glm::vec3 I_diffuse(0.0f);
  glm::vec3 I_specular(0.0f);
  for (auto* light_component : light_components_) {
    auto light_ptr = light_component->GetLightPtr();
    if (light_ptr->GetType() == LightType::Ambient) {
      continue;
    }

    glm::vec3 dir_to_light;
    glm::vec3 intensity;
    float dist_to_light;

    Illuminator::GetIllumination(*light_component, world_pos, dir_to_light, intensity, dist_to_light);

    dir_to_light = glm::normalize(dir_to_light);

    bool in_shadow = false;
    if (shadows_enabled_) {
      glm::vec3 shadow_ray_origin = world_pos + eps * dir_to_light;
      
      for (auto* tracing_component : tracing_components_) {
        if (tracing_component == keeper) {
          continue;
        }
        
        glm::mat4 local_to_world = tracing_component->GetNodePtr()->GetTransform().GetLocalToWorldMatrix();
        glm::mat4 world_to_local = glm::inverse(local_to_world);
        
        const glm::vec3 local_dir = glm::vec3(world_to_local * glm::vec4(dir_to_light, 0.0f));
        const glm::vec3 local_origin = glm::vec3(world_to_local * glm::vec4(shadow_ray_origin, 1.0f));
        Ray local_shadow_ray(local_origin, local_dir);
        
        HitRecord shadow_record;
        if (tracing_component->GetHittable().Intersect(local_shadow_ray, 1e-4f, shadow_record)) {
          glm::vec3 local_hit = local_shadow_ray.At(shadow_record.time);
          glm::vec3 world_hit = glm::vec3(local_to_world * glm::vec4(local_hit, 1.0f));
          float shadow_dist = glm::length(world_hit - world_pos);
          
          if (shadow_dist < dist_to_light - 1e-3f) {
            in_shadow = true;
            break;
          }
        }
      }
    }
    
    if (!in_shadow) {
      float diffuse_dot = glm::dot(dir_to_light, world_normal);
      float clamped_diffuse = std::max(diffuse_dot, 0.0f);
      glm::vec3 diffuse_color = material.GetDiffuseColor();
      glm::vec3 diffuse_contrib = clamped_diffuse * intensity * diffuse_color;
      I_diffuse += diffuse_contrib;

      if (clamped_diffuse > 0.0f) {

        float n_dot_l = glm::dot(world_normal, dir_to_light);
        glm::vec3 perf_reflection = 2.0f * n_dot_l * world_normal - dir_to_light;
        perf_reflection = glm::normalize(perf_reflection);

        glm::vec3 view_dir = -ray_dir_normalized;
        view_dir = glm::normalize(view_dir);

        float specular_dot = glm::dot(view_dir, perf_reflection);
        float clamped_specular = std::max(specular_dot, 0.0f);
        float shininess = material.GetShininess();
        glm::vec3 specular_color = material.GetSpecularColor();
        glm::vec3 specular_contrib = std::pow(clamped_specular, shininess) * intensity * specular_color;
        I_specular += specular_contrib;
      }
      
    }
  }

  pixel_color += I_diffuse + I_specular;

    glm::vec3 ambient_light_color(0.0f);
    for (auto* light_component : light_components_) {
      auto light_ptr = light_component->GetLightPtr();
      if (light_ptr->GetType() == LightType::Ambient) {
        auto ambient_light_ptr = static_cast<AmbientLight*>(light_ptr);
        ambient_light_color = ambient_light_ptr->GetAmbientColor();
        break;
      }
  }
  
  glm::vec3 ambient_color = material.GetAmbientColor();
  glm::vec3 I_ambient = ambient_light_color * ambient_color;

  pixel_color += I_ambient;
  
  if (bounces > 0) {
    const glm::vec3 k_specular = material.GetSpecularColor();
    if (k_specular.x > 0.0f || k_specular.y > 0.0f || k_specular.z > 0.0f) {

      const glm::vec3 view_dir = -ray_dir_normalized;
      float n_dot_v = glm::dot(world_normal, view_dir);
      glm::vec3 reflect_dir = 2.0f * n_dot_v * world_normal - view_dir;
      reflect_dir = glm::normalize(reflect_dir);
      
      const glm::vec3 reflect_origin = world_pos + eps * reflect_dir;
      Ray reflect_ray(reflect_origin, reflect_dir);
      HitRecord secondary_record;
      glm::vec3 reflected_color = TraceRay(reflect_ray, bounces - 1, secondary_record);
      pixel_color += k_specular * reflected_color;
    }
  }

  return pixel_color;
}


glm::vec3 Tracer::GetBackgroundColor(const glm::vec3& direction) const {
  if (cube_map_ != nullptr) {
    return cube_map_->GetTexel(direction);
  } else
    return background_color_;
}
}  // namespace GLOO

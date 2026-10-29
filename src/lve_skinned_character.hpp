#pragma once

#include "lve_animation.hpp"
#include "lve_buffer.hpp"
#include "lve_descriptors.hpp"
#include "lve_device.hpp"
#include "lve_skinned_model.hpp"
#include "lve_swap_chain.hpp"

#include <memory>
#include <vector>

namespace lve {

// Una instancia de un LveSkinnedModel: pose actual + storage buffer de matrices de hueso
// (uno por frame en vuelo) + descriptor sets (set = 1 en el shader).
class SkinnedCharacter {
 public:
  SkinnedCharacter(
      LveDevice& device,
      std::shared_ptr<LveSkinnedModel> model,
      LveDescriptorSetLayout& jointSetLayout,
      LveDescriptorPool& pool);

  SkinnedCharacter(const SkinnedCharacter&) = delete;
  SkinnedCharacter& operator=(const SkinnedCharacter&) = delete;

  static std::unique_ptr<LveDescriptorSetLayout> createJointSetLayout(LveDevice& device);

  // Calcula las matrices finales de la pose (CPU).
  void setPose(const Pose& pose);
  // Copia las matrices al buffer del frame actual. Llamar una vez por frame, antes de dibujar.
  void uploadJoints(int frameIndex);
  VkDescriptorSet descriptorSet(int frameIndex) const { return descriptorSets[frameIndex]; }

  std::shared_ptr<LveSkinnedModel> model;
  glm::mat4 modelMatrix{1.f};  // espacio modelo -> mundo

 private:
  std::vector<glm::mat4> jointMatrices;
  std::vector<std::unique_ptr<LveBuffer>> jointBuffers;
  std::vector<VkDescriptorSet> descriptorSets;
};

}  // namespace lve

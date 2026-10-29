#include "lve_skinned_character.hpp"

#include <cstring>

namespace lve {

std::unique_ptr<LveDescriptorSetLayout> SkinnedCharacter::createJointSetLayout(
    LveDevice& device) {
  return LveDescriptorSetLayout::Builder(device)
      .addBinding(0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_VERTEX_BIT)
      .build();
}

SkinnedCharacter::SkinnedCharacter(
    LveDevice& device,
    std::shared_ptr<LveSkinnedModel> m,
    LveDescriptorSetLayout& jointSetLayout,
    LveDescriptorPool& pool)
    : model{std::move(m)} {
  const uint32_t jointCount = static_cast<uint32_t>(model->skeleton().boneCount());
  jointBuffers.resize(LveSwapChain::MAX_FRAMES_IN_FLIGHT);
  descriptorSets.resize(LveSwapChain::MAX_FRAMES_IN_FLIGHT);

  for (int i = 0; i < LveSwapChain::MAX_FRAMES_IN_FLIGHT; i++) {
    jointBuffers[i] = std::make_unique<LveBuffer>(
        device,
        sizeof(glm::mat4),
        jointCount,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    jointBuffers[i]->map();

    auto info = jointBuffers[i]->descriptorInfo();
    LveDescriptorWriter(jointSetLayout, pool).writeBuffer(0, &info).build(descriptorSets[i]);
  }

  setPose(model->skeleton().bindPose);
  for (int i = 0; i < LveSwapChain::MAX_FRAMES_IN_FLIGHT; i++) uploadJoints(i);
}

void SkinnedCharacter::setPose(const Pose& pose) {
  computeJointMatrices(model->skeleton(), pose, jointMatrices);
}

void SkinnedCharacter::uploadJoints(int frameIndex) {
  std::memcpy(
      jointBuffers[frameIndex]->getMappedMemory(),
      jointMatrices.data(),
      jointMatrices.size() * sizeof(glm::mat4));
  // memoria HOST_COHERENT: no hace falta flush
}

}  // namespace lve

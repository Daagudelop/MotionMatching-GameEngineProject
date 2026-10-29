#include "skinned_render_system.hpp"

#define GLM_FORCE_RADIANS
#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#include <glm/glm.hpp>

#include <cassert>
#include <stdexcept>

namespace lve {

struct SkinnedPushConstantData {
  glm::mat4 modelMatrix{1.f};
  glm::mat4 normalMatrix{1.f};
};

SkinnedRenderSystem::SkinnedRenderSystem(
    LveDevice& device,
    VkRenderPass renderPass,
    VkDescriptorSetLayout globalSetLayout,
    VkDescriptorSetLayout jointSetLayout)
    : lveDevice{device} {
  createPipelineLayout(globalSetLayout, jointSetLayout);
  createPipeline(renderPass);
}

SkinnedRenderSystem::~SkinnedRenderSystem() {
  vkDestroyPipelineLayout(lveDevice.device(), pipelineLayout, nullptr);
}

void SkinnedRenderSystem::createPipelineLayout(
    VkDescriptorSetLayout globalSetLayout, VkDescriptorSetLayout jointSetLayout) {
  VkPushConstantRange pushConstantRange{};
  pushConstantRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
  pushConstantRange.offset = 0;
  pushConstantRange.size = sizeof(SkinnedPushConstantData);

  std::vector<VkDescriptorSetLayout> setLayouts{globalSetLayout, jointSetLayout};

  VkPipelineLayoutCreateInfo info{};
  info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
  info.setLayoutCount = static_cast<uint32_t>(setLayouts.size());
  info.pSetLayouts = setLayouts.data();
  info.pushConstantRangeCount = 1;
  info.pPushConstantRanges = &pushConstantRange;
  if (vkCreatePipelineLayout(lveDevice.device(), &info, nullptr, &pipelineLayout) != VK_SUCCESS) {
    throw std::runtime_error("failed to create skinned pipeline layout!");
  }
}

void SkinnedRenderSystem::createPipeline(VkRenderPass renderPass) {
  assert(pipelineLayout != nullptr && "Cannot create pipeline before pipeline layout");

  PipelineConfigInfo pipelineConfig{};
  LvePipeline::defaultPipelineConfigInfo(pipelineConfig);
  pipelineConfig.bindingDescriptions = LveSkinnedModel::Vertex::getBindingDescriptions();
  pipelineConfig.attributeDescriptions = LveSkinnedModel::Vertex::getAttributeDescriptions();
  pipelineConfig.renderPass = renderPass;
  pipelineConfig.pipelineLayout = pipelineLayout;
  lvePipeline = std::make_unique<LvePipeline>(
      lveDevice, "shaders/skinned.vert.spv", "shaders/skinned.frag.spv", pipelineConfig);
}

void SkinnedRenderSystem::render(
    FrameInfo& frameInfo, const std::vector<SkinnedCharacter*>& characters) {
  lvePipeline->bind(frameInfo.commandBuffer);

  vkCmdBindDescriptorSets(
      frameInfo.commandBuffer,
      VK_PIPELINE_BIND_POINT_GRAPHICS,
      pipelineLayout,
      0,
      1,
      &frameInfo.globalDescriptorSet,
      0,
      nullptr);

  for (SkinnedCharacter* ch : characters) {
    ch->uploadJoints(frameInfo.frameIndex);

    VkDescriptorSet jointSet = ch->descriptorSet(frameInfo.frameIndex);
    vkCmdBindDescriptorSets(
        frameInfo.commandBuffer,
        VK_PIPELINE_BIND_POINT_GRAPHICS,
        pipelineLayout,
        1,
        1,
        &jointSet,
        0,
        nullptr);

    SkinnedPushConstantData push{};
    push.modelMatrix = ch->modelMatrix;
    push.normalMatrix = glm::mat4(glm::transpose(glm::inverse(glm::mat3(ch->modelMatrix))));
    vkCmdPushConstants(
        frameInfo.commandBuffer,
        pipelineLayout,
        VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
        0,
        sizeof(SkinnedPushConstantData),
        &push);

    ch->model->bind(frameInfo.commandBuffer);
    ch->model->draw(frameInfo.commandBuffer);
  }
}

}  // namespace lve

#include "tile_render_system.hpp"

#include <cassert>
#include <stdexcept>

namespace lve {

struct TilePushConstants {
  glm::vec4 centerSize{};  // xyz = centro, w = mitad del lado
  glm::vec4 color{};
};

TileRenderSystem::TileRenderSystem(
    LveDevice& device, VkRenderPass renderPass, VkDescriptorSetLayout globalSetLayout)
    : lveDevice{device} {
  createPipelineLayout(globalSetLayout);
  createPipeline(renderPass);
}

TileRenderSystem::~TileRenderSystem() {
  vkDestroyPipelineLayout(lveDevice.device(), pipelineLayout, nullptr);
}

void TileRenderSystem::createPipelineLayout(VkDescriptorSetLayout globalSetLayout) {
  VkPushConstantRange pushConstantRange{};
  pushConstantRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
  pushConstantRange.offset = 0;
  pushConstantRange.size = sizeof(TilePushConstants);

  std::vector<VkDescriptorSetLayout> descriptorSetLayouts{globalSetLayout};
  VkPipelineLayoutCreateInfo info{};
  info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
  info.setLayoutCount = static_cast<uint32_t>(descriptorSetLayouts.size());
  info.pSetLayouts = descriptorSetLayouts.data();
  info.pushConstantRangeCount = 1;
  info.pPushConstantRanges = &pushConstantRange;
  if (vkCreatePipelineLayout(lveDevice.device(), &info, nullptr, &pipelineLayout) != VK_SUCCESS) {
    throw std::runtime_error("failed to create tile pipeline layout!");
  }
}

void TileRenderSystem::createPipeline(VkRenderPass renderPass) {
  assert(pipelineLayout != nullptr && "Cannot create pipeline before pipeline layout");

  PipelineConfigInfo pipelineConfig{};
  LvePipeline::defaultPipelineConfigInfo(pipelineConfig);
  LvePipeline::enableAlphaBlending(pipelineConfig);
  pipelineConfig.depthStencilInfo.depthWriteEnable = VK_FALSE;  // las casillas son translúcidas
  pipelineConfig.attributeDescriptions.clear();
  pipelineConfig.bindingDescriptions.clear();
  pipelineConfig.renderPass = renderPass;
  pipelineConfig.pipelineLayout = pipelineLayout;
  lvePipeline = std::make_unique<LvePipeline>(
      lveDevice, "shaders/tile.vert.spv", "shaders/tile.frag.spv", pipelineConfig);
}

void TileRenderSystem::render(FrameInfo& frameInfo, const std::vector<TileInstance>& tiles) {
  if (tiles.empty()) return;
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

  for (const TileInstance& t : tiles) {
    TilePushConstants push{};
    push.centerSize = glm::vec4(t.center, t.halfSize);
    push.color = t.color;
    vkCmdPushConstants(
        frameInfo.commandBuffer,
        pipelineLayout,
        VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
        0,
        sizeof(TilePushConstants),
        &push);
    vkCmdDraw(frameInfo.commandBuffer, 6, 1, 0, 0);
  }
}

}  // namespace lve

#pragma once

#include "lve_device.hpp"
#include "lve_frame_info.hpp"
#include "lve_pipeline.hpp"
#include "lve_skinned_character.hpp"

#include <memory>
#include <vector>

namespace lve {

class SkinnedRenderSystem {
 public:
  SkinnedRenderSystem(
      LveDevice& device,
      VkRenderPass renderPass,
      VkDescriptorSetLayout globalSetLayout,
      VkDescriptorSetLayout jointSetLayout);
  ~SkinnedRenderSystem();

  SkinnedRenderSystem(const SkinnedRenderSystem&) = delete;
  SkinnedRenderSystem& operator=(const SkinnedRenderSystem&) = delete;

  void render(FrameInfo& frameInfo, const std::vector<SkinnedCharacter*>& characters);

 private:
  void createPipelineLayout(VkDescriptorSetLayout globalSetLayout, VkDescriptorSetLayout jointSetLayout);
  void createPipeline(VkRenderPass renderPass);

  LveDevice& lveDevice;
  std::unique_ptr<LvePipeline> lvePipeline;
  VkPipelineLayout pipelineLayout;
};

}  // namespace lve

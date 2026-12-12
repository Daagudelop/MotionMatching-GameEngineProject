#pragma once

#include "lve_device.hpp"
#include "lve_frame_info.hpp"
#include "lve_pipeline.hpp"

#define GLM_FORCE_RADIANS
#include <glm/glm.hpp>

#include <memory>
#include <vector>

namespace lve {

// Un cuadrado plano translúcido sobre el suelo (coordenadas de mundo de LVE).
struct TileInstance {
  glm::vec3 center{};
  float halfSize = 0.3f;
  glm::vec4 color{1.f};
};

// Dibuja las casillas de la cuadrícula y sus resaltados (sin buffers de vértices: el shader genera el quad).
class TileRenderSystem {
 public:
  TileRenderSystem(LveDevice& device, VkRenderPass renderPass, VkDescriptorSetLayout globalSetLayout);
  ~TileRenderSystem();

  TileRenderSystem(const TileRenderSystem&) = delete;
  TileRenderSystem& operator=(const TileRenderSystem&) = delete;

  void render(FrameInfo& frameInfo, const std::vector<TileInstance>& tiles);

 private:
  void createPipelineLayout(VkDescriptorSetLayout globalSetLayout);
  void createPipeline(VkRenderPass renderPass);

  LveDevice& lveDevice;
  std::unique_ptr<LvePipeline> lvePipeline;
  VkPipelineLayout pipelineLayout;
};

}  // namespace lve

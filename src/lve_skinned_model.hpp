#pragma once

#include "lve_animation.hpp"
#include "lve_buffer.hpp"
#include "lve_device.hpp"

#define GLM_FORCE_RADIANS
#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#include <glm/glm.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lve {

// Malla con huesos cargada desde glTF/GLB (primer skin del archivo).
// Es una clase separada de LveModel para no tocar el Vertex original.
class LveSkinnedModel {
 public:
  struct Vertex {
    glm::vec3 position{};
    glm::vec3 color{1.f};
    glm::vec3 normal{0.f, 1.f, 0.f};
    glm::vec2 uv{};
    glm::uvec4 joints{0};
    glm::vec4 weights{1.f, 0.f, 0.f, 0.f};

    static std::vector<VkVertexInputBindingDescription> getBindingDescriptions();
    static std::vector<VkVertexInputAttributeDescription> getAttributeDescriptions();
  };

  struct Builder {
    std::vector<Vertex> vertices{};
    std::vector<uint32_t> indices{};
    Skeleton skeleton{};
    std::vector<AnimationClip> clips{};

    void loadGLTF(const std::string& filepath);  // lanza std::runtime_error si falla
  };

  LveSkinnedModel(LveDevice& device, const Builder& builder);
  ~LveSkinnedModel() = default;

  LveSkinnedModel(const LveSkinnedModel&) = delete;
  LveSkinnedModel& operator=(const LveSkinnedModel&) = delete;

  // `filepath` es relativo a ENGINE_DIR, igual que LveModel::createModelFromFile
  static std::unique_ptr<LveSkinnedModel> createModelFromFile(
      LveDevice& device, const std::string& filepath);

  // Carga SOLO animaciones de otro .glb (mismo esqueleto, p. ej. un clip de Mixamo por archivo).
  // Los huesos se emparejan por nombre.
  static std::vector<AnimationClip> loadAnimationsFromFile(
      const std::string& filepath, const Skeleton& skeleton);

  void bind(VkCommandBuffer commandBuffer);
  void draw(VkCommandBuffer commandBuffer);

  const Skeleton& skeleton() const { return skeleton_; }
  std::vector<AnimationClip>& clips() { return clips_; }
  const std::vector<AnimationClip>& clips() const { return clips_; }

 private:
  void createVertexBuffers(const std::vector<Vertex>& vertices);
  void createIndexBuffers(const std::vector<uint32_t>& indices);

  LveDevice& lveDevice;
  std::unique_ptr<LveBuffer> vertexBuffer;
  uint32_t vertexCount = 0;
  std::unique_ptr<LveBuffer> indexBuffer;
  uint32_t indexCount = 0;

  Skeleton skeleton_;
  std::vector<AnimationClip> clips_;
};

}  // namespace lve

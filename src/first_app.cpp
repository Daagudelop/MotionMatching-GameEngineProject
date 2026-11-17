#include "first_app.hpp"

#include "keyboard_movement_controller.hpp"
#include "lve_buffer.hpp"
#include "lve_camera.hpp"
#include "systems/point_light_system.hpp"
#include "systems/simple_render_system.hpp"
#include "systems/skinned_render_system.hpp"

#include "lve_animation.hpp"
#include "lve_motion_matching.hpp"
#include "lve_skinned_character.hpp"
#include "lve_skinned_model.hpp"

// libs
#define GLM_FORCE_RADIANS
#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>

// std
#include <array>
#include <cassert>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <stdexcept>

#ifndef ENGINE_DIR
#define ENGINE_DIR "../"
#endif

namespace lve {

FirstApp::FirstApp() {
  globalPool =
      LveDescriptorPool::Builder(lveDevice)
          .setMaxSets(100)  // global (x frames en vuelo) + un set de huesos por frame y personaje
          .addPoolSize(VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, LveSwapChain::MAX_FRAMES_IN_FLIGHT)
          .addPoolSize(VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 50)
          .build();
  loadGameObjects();
}

FirstApp::~FirstApp() {}

void FirstApp::run() {
  std::vector<std::unique_ptr<LveBuffer>> uboBuffers(LveSwapChain::MAX_FRAMES_IN_FLIGHT);
  for (int i = 0; i < uboBuffers.size(); i++) {
    uboBuffers[i] = std::make_unique<LveBuffer>(
        lveDevice,
        sizeof(GlobalUbo),
        1,
        VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT);
    uboBuffers[i]->map();
  }

  auto globalSetLayout =
      LveDescriptorSetLayout::Builder(lveDevice)
          .addBinding(0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_SHADER_STAGE_ALL_GRAPHICS)
          .build();

  std::vector<VkDescriptorSet> globalDescriptorSets(LveSwapChain::MAX_FRAMES_IN_FLIGHT);
  for (int i = 0; i < globalDescriptorSets.size(); i++) {
    auto bufferInfo = uboBuffers[i]->descriptorInfo();
    LveDescriptorWriter(*globalSetLayout, *globalPool)
        .writeBuffer(0, &bufferInfo)
        .build(globalDescriptorSets[i]);
  }

  SimpleRenderSystem simpleRenderSystem{
      lveDevice,
      lveRenderer.getSwapChainRenderPass(),
      globalSetLayout->getDescriptorSetLayout()};
  PointLightSystem pointLightSystem{
      lveDevice,
      lveRenderer.getSwapChainRenderPass(),
      globalSetLayout->getDescriptorSetLayout()};
  LveCamera camera{};

  // ================== personaje con huesos + animación + motion matching ==================
  auto jointSetLayout = SkinnedCharacter::createJointSetLayout(lveDevice);
  SkinnedRenderSystem skinnedRenderSystem{
      lveDevice,
      lveRenderer.getSwapChainRenderPass(),
      globalSetLayout->getDescriptorSetLayout(),
      jointSetLayout->getDescriptorSetLayout()};

  // 1) Malla + esqueleto (+ animaciones que traiga el propio archivo)
  std::shared_ptr<LveSkinnedModel> charModel =
      LveSkinnedModel::createModelFromFile(lveDevice, "models/character/character.glb");

  // 2) Clips extra, uno por archivo (p. ej. descargas de Mixamo "sin In Place", convertidas a .glb).
  //    Los que no existan se ignoran con un aviso. EDITA ESTA LISTA.
  // Carga automáticamente todos los .glb de models/character (menos character.glb) como clips.
  std::vector<std::string> extraClipFiles;
  {
    namespace fs = std::filesystem;
    std::vector<std::string> found;
    const std::string dir = "models/character";
    std::error_code ec;
    for (auto& e : fs::directory_iterator(std::string(ENGINE_DIR) + dir, ec)) {
      if (e.path().extension() == ".glb" && e.path().filename() != "character.glb") {
        found.push_back(dir + "/" + e.path().filename().string());
      }
    }
    std::sort(found.begin(), found.end());
    extraClipFiles = found;
  }
  for (const auto& file : extraClipFiles) {
    try {
      auto extra = LveSkinnedModel::loadAnimationsFromFile(file, charModel->skeleton());
      for (auto& c : extra) charModel->clips().push_back(std::move(c));
    } catch (const std::exception& e) {
      std::cerr << "[clips] omitido " << file << ": " << e.what() << "\n";
    }
  }
  {  // descarta clips vacíos (p. ej. la animación sin contenido que trae el FBX del personaje)
    auto& cl = charModel->clips();
    cl.erase(
        std::remove_if(cl.begin(), cl.end(), [](const AnimationClip& c) { return c.duration <= 0.f; }),
        cl.end());
  }
  for (size_t i = 0; i < charModel->clips().size(); i++) {
    auto& c = charModel->clips()[i];
    std::cout << "  clip " << i + 1 << ": " << c.name << " (" << c.duration << " s)\n";
  }

  SkinnedCharacter character{lveDevice, charModel, *jointSetLayout, *globalPool};

  // 3) Motion matching. Ajusta los nombres de huesos si tu rig no es Mixamo.
  MotionMatchingConfig mmConfig{};
  // mmConfig.flipForward = true;  // si tu modelo mira hacia -Z
  MotionMatcher matcher{charModel->skeleton(), charModel->clips(), mmConfig};
  MotionKinematics kinematics{charModel->skeleton(), mmConfig};
  matcher.setYaw(glm::pi<float>());  // al arrancar mira hacia el fondo de la escena (lejos de la cámara)
  AnimationPlayer player{};
  // Si el esqueleto no tiene los huesos que pide motion matching (p. ej. CesiumMan), arranca en modo reproducción
  bool motionMatchingMode = matcher.ready();
  float hudTime = 0.f, hudWorst = 0.f;  // HUD en el título de la ventana
  bool followCamera = true;             // tecla F: cámara que sigue al personaje / cámara libre
  bool fWasDown = false;
  glm::vec3 followPos{0.f};
  bool followInit = false;
  int hudFrames = 0, hudLastTransitions = 0;

  // LVE tiene +Y hacia ABAJO: rotamos 180° sobre X para pasar del glTF (Y arriba) al mundo de LVE.
  // Ajusta kCharacterScale (en metros del glTF -> unidades LVE) y la altura del suelo (0.5).
  const float kCharacterScale = 0.5f;
  const glm::mat4 modelToLve =
      glm::translate(glm::mat4(1.f), glm::vec3(0.f, .5f, 0.f)) *
      glm::scale(glm::mat4(1.f), glm::vec3(kCharacterScale)) *
      glm::rotate(glm::mat4(1.f), glm::pi<float>(), glm::vec3(1.f, 0.f, 0.f));
  // Velocidades deseadas = velocidad REAL de los ciclos de walk/run (si no coinciden, el sistema
  // salta continuamente entre clips y el personaje "brinca").
  float walkSpeed = 1.4f, runSpeed = 3.8f;
  {
    float w = matcher.cycleSpeed("walk"), r = matcher.cycleSpeed("run");
    if (w > 0.f) walkSpeed = w;
    if (r > 0.f) runSpeed = r;
    std::cout << "[MM] velocidad de caminar: " << walkSpeed << " m/s, correr: " << runSpeed << " m/s\n";
  }
  character.modelMatrix = modelToLve;

  // Billboards de depuración: 3 puntos amarillos = trayectoria predicha (+0.2, +0.4, +0.6 s)
  LveGameObject::id_t trajLightIds[3];
  for (int i = 0; i < 3; i++) {
    auto l = LveGameObject::makePointLight(0.1f, 0.02f, glm::vec3(1.f, 1.f, 0.f));
    trajLightIds[i] = l.getId();
    gameObjects.emplace(l.getId(), std::move(l));
  }

  auto viewerObject = LveGameObject::createGameObject();
  viewerObject.transform.translation.z = -2.5f;
  KeyboardMovementController cameraController{};

  auto currentTime = std::chrono::high_resolution_clock::now();
  while (!lveWindow.shouldClose()) {
    glfwPollEvents();

    auto newTime = std::chrono::high_resolution_clock::now();
    float frameTime =
        std::chrono::duration<float, std::chrono::seconds::period>(newTime - currentTime).count();
    currentTime = newTime;

    // HUD en el título de la ventana: FPS, peor frame, clip actual, velocidad y saltos/s
    hudTime += frameTime;
    hudFrames++;
    hudWorst = glm::max(hudWorst, frameTime);
    if (hudTime >= 0.5f) {
      std::string clipName = "-";
      if (!charModel->clips().empty()) {
        int ci = (motionMatchingMode && matcher.ready()) ? matcher.currentClip() : player.clip;
        if (ci >= 0 && ci < static_cast<int>(charModel->clips().size())) {
          clipName = charModel->clips()[ci].name;
        }
      }
      int jumps = matcher.transitionCount() - hudLastTransitions;
      hudLastTransitions = matcher.transitionCount();
      char title[256];
      std::snprintf(
          title,
          sizeof(title),
          "%s | %.0f FPS (peor frame %.0f ms) | %s | v=%.2f m/s | %.1f saltos/s",
          motionMatchingMode ? "MOTION MATCHING" : "REPRODUCCION",
          hudFrames / hudTime,
          hudWorst * 1000.f,
          clipName.c_str(),
          glm::length(matcher.velocity()),
          jumps / hudTime);
      glfwSetWindowTitle(lveWindow.getGLFWwindow(), title);
      hudTime = 0.f;
      hudFrames = 0;
      hudWorst = 0.f;
    }

    frameTime = glm::min(frameTime, 0.05f);  // evita saltos enormes de motion matching

    {
      const bool fDown = glfwGetKey(lveWindow.getGLFWwindow(), GLFW_KEY_F) == GLFW_PRESS;
      if (fDown && !fWasDown) followCamera = !followCamera;
      fWasDown = fDown;
    }
    if (!followCamera) {
      cameraController.moveInPlaneXZ(lveWindow.getGLFWwindow(), frameTime, viewerObject);
    }

    // ---- input del personaje: I/J/K/L mover, U correr, M = motion matching, 1..9 = clip ----
    {
      GLFWwindow* win = lveWindow.getGLFWwindow();
      auto down = [&](int key) { return glfwGetKey(win, key) == GLFW_PRESS; };

      if (down(GLFW_KEY_M) && matcher.ready()) motionMatchingMode = true;
      for (int k = 0; k < 9; k++) {
        if (down(GLFW_KEY_1 + k) && k < static_cast<int>(charModel->clips().size())) {
          motionMatchingMode = false;
          player.play(k);
        }
      }

      if (motionMatchingMode) {
        glm::vec2 in{0.f};  // (x, z) en ejes de LVE
        if (down(GLFW_KEY_I)) in.y += 1.f;
        if (down(GLFW_KEY_K)) in.y -= 1.f;
        if (down(GLFW_KEY_L)) in.x += 1.f;
        if (down(GLFW_KEY_J)) in.x -= 1.f;
        glm::vec2 desired{0.f};
        if (glm::length(in) > 0.f) {
          desired = glm::normalize(in) * (down(GLFW_KEY_U) ? runSpeed : walkSpeed);
        }
        desired.y = -desired.y;  // Z de LVE -> Z del espacio modelo (rotación de 180° sobre X)

        matcher.update(frameTime, desired);
        character.setPose(matcher.pose());
        character.modelMatrix = modelToLve * matcher.worldMatrix();

        for (int i = 0; i < 3; i++) {  // billboards de la trayectoria
          gameObjects.at(trajLightIds[i]).transform.translation =
              glm::vec3(modelToLve * glm::vec4(matcher.predictedTrajectory()[i], 1.f));
        }
      } else if (!charModel->clips().empty()) {
        player.update(frameTime, charModel->clips());
        const auto& clip = charModel->clips()[player.clip];
        character.setPose(
            kinematics.valid() ? kinematics.rootRemovedPose(clip, player.time)
                               : sampleClip(charModel->skeleton(), clip, player.time));
        character.modelMatrix = modelToLve;
      }
    }
    if (followCamera) {
      // cámara en tercera persona: detrás (-Z de LVE, lado de la cámara original) y por encima (-Y), suavizada
      const glm::vec3 root = glm::vec3(character.modelMatrix * glm::vec4(0.f, 0.f, 0.f, 1.f));
      const glm::vec3 target = root + glm::vec3(0.f, -0.45f, 0.f);
      const glm::vec3 wanted = target + glm::vec3(0.f, -0.55f, -2.3f);
      if (!followInit) {
        followPos = wanted;
        followInit = true;
      }
      followPos += (wanted - followPos) * (1.f - std::exp(-4.f * frameTime));
      camera.setViewTarget(followPos, target);
    } else {
      camera.setViewYXZ(viewerObject.transform.translation, viewerObject.transform.rotation);
    }

    float aspect = lveRenderer.getAspectRatio();
    camera.setPerspectiveProjection(glm::radians(50.f), aspect, 0.1f, 100.f);

    if (auto commandBuffer = lveRenderer.beginFrame()) {
      int frameIndex = lveRenderer.getFrameIndex();
      FrameInfo frameInfo{
          frameIndex,
          frameTime,
          commandBuffer,
          camera,
          globalDescriptorSets[frameIndex],
          gameObjects};

      // update
      GlobalUbo ubo{};
      ubo.projection = camera.getProjection();
      ubo.view = camera.getView();
      ubo.inverseView = camera.getInverseView();
      pointLightSystem.update(frameInfo, ubo);
      uboBuffers[frameIndex]->writeToBuffer(&ubo);
      uboBuffers[frameIndex]->flush();

      // render
      lveRenderer.beginSwapChainRenderPass(commandBuffer);

      // order here matters
      simpleRenderSystem.renderGameObjects(frameInfo);
      skinnedRenderSystem.render(frameInfo, {&character});
      pointLightSystem.render(frameInfo);

      lveRenderer.endSwapChainRenderPass(commandBuffer);
      lveRenderer.endFrame();
    }
  }

  vkDeviceWaitIdle(lveDevice.device());
}

void FirstApp::loadGameObjects() {
  std::shared_ptr<LveModel> lveModel =
      LveModel::createModelFromFile(lveDevice, "models/flat_vase.obj");
  auto flatVase = LveGameObject::createGameObject();
  flatVase.model = lveModel;
  flatVase.transform.translation = {-.5f, .5f, 0.f};
  flatVase.transform.scale = {3.f, 1.5f, 3.f};
  gameObjects.emplace(flatVase.getId(), std::move(flatVase));

  lveModel = LveModel::createModelFromFile(lveDevice, "models/smooth_vase.obj");
  auto smoothVase = LveGameObject::createGameObject();
  smoothVase.model = lveModel;
  smoothVase.transform.translation = {.5f, .5f, 0.f};
  smoothVase.transform.scale = {3.f, 1.5f, 3.f};
  gameObjects.emplace(smoothVase.getId(), std::move(smoothVase));

  lveModel = LveModel::createModelFromFile(lveDevice, "models/quad.obj");
  auto floor = LveGameObject::createGameObject();
  floor.model = lveModel;
  floor.transform.translation = {0.f, .5f, 0.f};
  floor.transform.scale = {3.f, 1.f, 3.f};
  gameObjects.emplace(floor.getId(), std::move(floor));

  std::vector<glm::vec3> lightColors{
      {1.f, .1f, .1f},
      {.1f, .1f, 1.f},
      {.1f, 1.f, .1f},
      {1.f, 1.f, .1f},
      {.1f, 1.f, 1.f},
      {1.f, 1.f, 1.f}  //
  };

  for (int i = 0; i < lightColors.size(); i++) {
    auto pointLight = LveGameObject::makePointLight(0.2f);
    pointLight.color = lightColors[i];
    auto rotateLight = glm::rotate(
        glm::mat4(1.f),
        (i * glm::two_pi<float>()) / lightColors.size(),
        {0.f, -1.f, 0.f});
    pointLight.transform.translation = glm::vec3(rotateLight * glm::vec4(-1.f, -1.f, -1.f, 1.f));
    gameObjects.emplace(pointLight.getId(), std::move(pointLight));
  }
}

}  // namespace lve

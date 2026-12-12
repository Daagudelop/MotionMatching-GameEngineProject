#include "tactics_app.hpp"

#include "lve_buffer.hpp"
#include "lve_camera.hpp"
#include "lve_motion_matching.hpp"
#include "lve_skinned_character.hpp"
#include "lve_skinned_model.hpp"
#include "systems/simple_render_system.hpp"
#include "systems/skinned_render_system.hpp"
#include "systems/tile_render_system.hpp"
#include "tactics/tactics_game.hpp"
#include "tactics/tactics_picking.hpp"

// libs
#define GLM_FORCE_RADIANS
#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

// std
#include <algorithm>
#include <array>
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

using namespace tactics;

namespace {

// ---------------------------------------------------------------- ajustes del juego
constexpr int kGridW = 8;
constexpr int kGridD = 8;
constexpr float kCellSize = 1.5f;       // metros del juego
constexpr float kMoveRange = 6.f;       // casillas con 1 PA (zona azul)
constexpr float kCornerRadius = 0.45f;  // distancia a un punto intermedio para pasar al siguiente
// Giro durante el recorrido: debe ser lo bastante rápido para que el radio de giro (velocidad / giro)
// sea menor que kArriveRadius; si no, la unidad da vueltas alrededor del destino sin llegar.
constexpr float kPathTurnRate = 4.f;   // rad/s
constexpr float kPathTurnAccel = 14.f;  // rad/s²

float gScroll = 0.f;
void scrollCallback(GLFWwindow*, double, double yoffset) { gScroll += static_cast<float>(yoffset); }

// ---------------------------------------------------------------- cámara táctica (órbita sobre el suelo)
struct TacticalCamera {
  glm::vec3 focus{0.f, kFloorLveY, 0.f};  // punto que mira (mundo de LVE)
  glm::vec3 goal{0.f, kFloorLveY, 0.f};
  bool hasGoal = false;
  float yaw = 0.f;
  float pitch = glm::radians(52.f);
  float dist = 7.f;

  glm::vec3 position() const {
    return focus + dist * glm::vec3(std::sin(yaw) * std::cos(pitch), -std::sin(pitch), -std::cos(yaw) * std::cos(pitch));
  }

  void update(GLFWwindow* w, float dt, float scroll) {
    auto down = [&](int k) { return glfwGetKey(w, k) == GLFW_PRESS; };
    float rot = 0.f;
    if (down(GLFW_KEY_Q)) rot -= 1.f;
    if (down(GLFW_KEY_E)) rot += 1.f;
    yaw += rot * 1.6f * dt;

    const glm::vec2 fwd(-std::sin(yaw), std::cos(yaw));
    const glm::vec2 right(std::cos(yaw), std::sin(yaw));
    glm::vec2 mv(0.f);
    if (down(GLFW_KEY_W)) mv += fwd;
    if (down(GLFW_KEY_S)) mv -= fwd;
    if (down(GLFW_KEY_D)) mv += right;
    if (down(GLFW_KEY_A)) mv -= right;
    if (glm::length(mv) > 0.f) {
      mv = glm::normalize(mv) * (3.5f * dist / 7.f) * dt;
      focus.x += mv.x;
      focus.z += mv.y;
      hasGoal = false;
    }
    dist = std::clamp(dist * std::exp(-scroll * 0.12f), 3.f, 14.f);
    if (hasGoal) focus += (goal - focus) * (1.f - std::exp(-5.f * dt));
    focus.x = std::clamp(focus.x, -3.6f, 3.6f);
    focus.z = std::clamp(focus.z, -3.6f, 3.6f);
  }
};

// ---------------------------------------------------------------- personaje
std::shared_ptr<LveSkinnedModel> loadCharacter(LveDevice& device) {
  std::shared_ptr<LveSkinnedModel> model =
      LveSkinnedModel::createModelFromFile(device, "models/character/character.glb");

  // todos los .glb de models/character (menos character.glb) son clips
  namespace fs = std::filesystem;
  std::vector<std::string> files;
  const std::string dir = "models/character";
  std::error_code ec;
  for (auto& e : fs::directory_iterator(std::string(ENGINE_DIR) + dir, ec)) {
    if (e.path().extension() == ".glb" && e.path().filename() != "character.glb") {
      files.push_back(dir + "/" + e.path().filename().string());
    }
  }
  std::sort(files.begin(), files.end());
  for (const auto& f : files) {
    try {
      auto extra = LveSkinnedModel::loadAnimationsFromFile(f, model->skeleton());
      for (auto& c : extra) model->clips().push_back(std::move(c));
    } catch (const std::exception& e) {
      std::cerr << "[clips] omitido " << f << ": " << e.what() << "\n";
    }
  }
  auto& cl = model->clips();
  cl.erase(
      std::remove_if(cl.begin(), cl.end(), [](const AnimationClip& c) { return c.duration <= 0.f; }), cl.end());
  return model;
}

// Mide cuánto avanza un soldado después de que se le deja de pedir movimiento (con TUS clips de parada).
// Se usa para decidir a qué distancia del destino hay que empezar a frenar.
float calibrateStopDistance(
    const Skeleton& skeleton, const std::vector<AnimationClip>& clips, const MotionMatchingConfig& cfg, float speed) {
  MotionMatcher m(skeleton, clips, cfg);
  if (!m.ready()) return 0.5f;
  m.setSteering(kPathTurnRate, kPathTurnAccel);
  m.setYaw(0.f);  // camina hacia +Z del espacio del juego
  const float dt = 1.f / 60.f;
  for (int i = 0; i < 60 * 4; i++) m.update(dt, glm::vec2(0.f, speed));  // llega a velocidad de crucero
  const glm::vec3 release = m.position();
  for (int i = 0; i < 60 * 5; i++) {
    m.update(dt, glm::vec2(0.f));
    if (i > 10 && glm::length(m.velocity()) < 0.05f) break;
  }
  return glm::length(m.position() - release);
}

struct UnitView {
  std::unique_ptr<SkinnedCharacter> character;
  std::unique_ptr<MotionMatcher> matcher;
  std::vector<glm::vec3> waypoints;  // centros de casilla (espacio del juego)
  size_t next = 0;
  bool moving = false;
  float moveTimer = 0.f;  // seguridad: si tarda demasiado, se da por llegada
  float moveLimit = 0.f;
  glm::vec3 home{0.f};  // centro de su casilla lógica
};

}  // namespace

TacticsApp::TacticsApp() {
  globalPool = LveDescriptorPool::Builder(lveDevice)
                   .setMaxSets(100)
                   .addPoolSize(VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, LveSwapChain::MAX_FRAMES_IN_FLIGHT)
                   .addPoolSize(VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 50)
                   .build();
  loadScene();
}

TacticsApp::~TacticsApp() {}

// Cada celda bloqueada es un jarrón; las luces son fijas.
static const std::vector<GridPos> kObstacles = {{3, 3}, {4, 3}, {2, 5}, {5, 5}, {1, 3}, {6, 2}};

void TacticsApp::loadScene() {
  std::shared_ptr<LveModel> floorModel = LveModel::createModelFromFile(lveDevice, "models/quad.obj");
  auto floor = LveGameObject::createGameObject();
  floor.model = floorModel;
  floor.transform.translation = {0.f, kFloorLveY, 0.f};
  floor.transform.scale = {3.f, 1.f, 3.f};
  gameObjects.emplace(floor.getId(), std::move(floor));

  std::shared_ptr<LveModel> vases[2] = {
      LveModel::createModelFromFile(lveDevice, "models/flat_vase.obj"),
      LveModel::createModelFromFile(lveDevice, "models/smooth_vase.obj")};
  Grid scratch(kGridW, kGridD, kCellSize);
  for (size_t i = 0; i < kObstacles.size(); i++) {
    auto vase = LveGameObject::createGameObject();
    vase.model = vases[i % 2];
    vase.transform.translation = gameToLve(scratch.cellCenter(kObstacles[i]));
    vase.transform.scale = {3.f, 1.5f, 3.f};
    gameObjects.emplace(vase.getId(), std::move(vase));
  }

  // 4 luces fijas sobre el campo
  const glm::vec3 colors[4] = {{1.f, .95f, .85f}, {.85f, .92f, 1.f}, {1.f, .95f, .85f}, {.85f, .92f, 1.f}};
  const glm::vec3 pos[4] = {{-2.2f, -3.f, -2.2f}, {2.2f, -3.f, -2.2f}, {-2.2f, -3.f, 2.2f}, {2.2f, -3.f, 2.2f}};
  for (int i = 0; i < 4; i++) {
    auto light = LveGameObject::makePointLight(5.f, 0.1f, colors[i]);
    light.transform.translation = pos[i];
    gameObjects.emplace(light.getId(), std::move(light));
  }
}

void TacticsApp::run() {
  // ---------------- buffers y descriptor sets globales
  std::vector<std::unique_ptr<LveBuffer>> uboBuffers(LveSwapChain::MAX_FRAMES_IN_FLIGHT);
  for (size_t i = 0; i < uboBuffers.size(); i++) {
    uboBuffers[i] = std::make_unique<LveBuffer>(
        lveDevice, sizeof(GlobalUbo), 1, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT);
    uboBuffers[i]->map();
  }
  auto globalSetLayout = LveDescriptorSetLayout::Builder(lveDevice)
                             .addBinding(0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_SHADER_STAGE_ALL_GRAPHICS)
                             .build();
  std::vector<VkDescriptorSet> globalDescriptorSets(LveSwapChain::MAX_FRAMES_IN_FLIGHT);
  for (size_t i = 0; i < globalDescriptorSets.size(); i++) {
    auto bufferInfo = uboBuffers[i]->descriptorInfo();
    LveDescriptorWriter(*globalSetLayout, *globalPool).writeBuffer(0, &bufferInfo).build(globalDescriptorSets[i]);
  }

  auto jointSetLayout = SkinnedCharacter::createJointSetLayout(lveDevice);
  VkRenderPass renderPass = lveRenderer.getSwapChainRenderPass();
  SimpleRenderSystem simpleRenderSystem{lveDevice, renderPass, globalSetLayout->getDescriptorSetLayout()};
  SkinnedRenderSystem skinnedRenderSystem{
      lveDevice, renderPass, globalSetLayout->getDescriptorSetLayout(), jointSetLayout->getDescriptorSetLayout()};
  TileRenderSystem tileRenderSystem{lveDevice, renderPass, globalSetLayout->getDescriptorSetLayout()};

  // ---------------- juego
  TacticsGame game(kGridW, kGridD, kCellSize);
  for (const auto& o : kObstacles) game.grid().setBlocked(o, true);
  const GridPos startCells[3] = {{1, 6}, {3, 7}, {5, 6}};
  for (int i = 0; i < 3; i++) game.addUnit(0, startCells[i], "Soldado " + std::to_string(i + 1), kMoveRange);

  // ---------------- personajes (uno por unidad; comparten malla y clips)
  std::shared_ptr<LveSkinnedModel> charModel = loadCharacter(lveDevice);
  MotionMatchingConfig mmConfig{};
  mmConfig.logTransitions = false;

  std::vector<UnitView> views(game.units().size());
  for (const auto& u : game.units()) {
    UnitView& v = views[u.id];
    v.character = std::make_unique<SkinnedCharacter>(lveDevice, charModel, *jointSetLayout, *globalPool);
    v.matcher = std::make_unique<MotionMatcher>(charModel->skeleton(), charModel->clips(), mmConfig);
    v.home = game.grid().cellCenter(u.cell);
    v.matcher->setPosition(v.home);
    v.matcher->setYaw(glm::pi<float>());  // mirando hacia el fondo del campo
    v.matcher->setSteering(kPathTurnRate, kPathTurnAccel);
  }
  float moveSpeed = views[0].matcher->cycleSpeed("run");
  if (moveSpeed <= 0.f) moveSpeed = views[0].matcher->cycleSpeed("walk");
  if (moveSpeed <= 0.f) moveSpeed = 2.0f;
  const float stopDistance = calibrateStopDistance(charModel->skeleton(), charModel->clips(), mmConfig, moveSpeed);
  // se empieza a frenar un poco antes de lo que tarda en detenerse; nunca menos que el radio de giro
  const float arriveRadius = std::clamp(stopDistance + 0.2f, 0.5f, 1.4f);
  std::cout << "[Tactics] velocidad de movimiento: " << moveSpeed << " m/s, distancia de frenado: " << stopDistance
            << " m, radio de llegada: " << arriveRadius << " m\n";

  // espacio del juego -> mundo de LVE (misma transformación que usa tactics::gameToLve)
  const glm::mat4 modelToLve = glm::translate(glm::mat4(1.f), glm::vec3(0.f, kFloorLveY, 0.f)) *
                               glm::scale(glm::mat4(1.f), glm::vec3(kMmToLve)) *
                               glm::rotate(glm::mat4(1.f), glm::pi<float>(), glm::vec3(1.f, 0.f, 0.f));

  // ---------------- cámara, entrada y HUD
  GLFWwindow* win = lveWindow.getGLFWwindow();
  glfwSetScrollCallback(win, scrollCallback);
  LveCamera camera{};
  TacticalCamera tcam;
  const float fovY = glm::radians(50.f);
  bool prevLeft = false, prevRight = false, prevTab = false, prevEnter = false, prevEsc = false;
  float hudTime = 0.f, hudWorst = 0.f;
  int hudFrames = 0;
  std::string info;

  auto focusOnUnit = [&](int id) {
    if (id < 0) return;
    tcam.goal = gameToLve(views[id].matcher->position());
    tcam.hasGoal = true;
  };
  focusOnUnit(0);
  game.select(0);

  auto currentTime = std::chrono::high_resolution_clock::now();
  while (!lveWindow.shouldClose()) {
    glfwPollEvents();
    auto newTime = std::chrono::high_resolution_clock::now();
    float frameTime = std::chrono::duration<float, std::chrono::seconds::period>(newTime - currentTime).count();
    currentTime = newTime;
    hudTime += frameTime;
    hudFrames++;
    hudWorst = std::max(hudWorst, frameTime);
    frameTime = std::min(frameTime, 0.05f);

    // ---- cámara
    tcam.update(win, frameTime, gScroll);
    gScroll = 0.f;
    camera.setViewTarget(tcam.position(), tcam.focus);
    camera.setPerspectiveProjection(fovY, lveRenderer.getAspectRatio(), 0.1f, 100.f);

    // ---- mouse -> casilla
    double mx = 0, my = 0;
    int ww = 0, wh = 0;
    glfwGetCursorPos(win, &mx, &my);
    glfwGetWindowSize(win, &ww, &wh);
    bool haveHover = false;
    GridPos hover{};
    glm::vec3 ground;
    if (mx >= 0 && my >= 0 && mx < ww && my < wh &&
        cursorToGround(mx, my, ww, wh, fovY, camera.getInverseView(), ground)) {
      haveHover = game.grid().worldToCell(ground, hover);
    }

    bool anyMoving = false;
    for (const auto& v : views) anyMoving = anyMoving || v.moving;

    // ---- entrada del jugador
    const bool left = glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    const bool right = glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    const bool tab = glfwGetKey(win, GLFW_KEY_TAB) == GLFW_PRESS;
    const bool enter = glfwGetKey(win, GLFW_KEY_ENTER) == GLFW_PRESS;
    const bool esc = glfwGetKey(win, GLFW_KEY_ESCAPE) == GLFW_PRESS;

    if (!anyMoving) {
      if (left && !prevLeft && haveHover) {
        const int uid = game.unitAt(hover);
        if (uid >= 0 && game.unit(uid)->team == 0) {
          game.select(uid);
          focusOnUnit(uid);
        } else if (game.selected() >= 0) {
          const MovePlan plan = game.planMove(hover);
          const int sel = game.selected();
          if (plan.valid && game.commitMove(plan)) {
            UnitView& v = views[sel];
            v.waypoints.clear();
            for (size_t i = 1; i < plan.path.size(); i++) v.waypoints.push_back(game.grid().cellCenter(plan.path[i]));
            v.home = game.grid().cellCenter(plan.path.back());
            v.next = 0;
            v.moving = true;
            v.moveTimer = 0.f;
            v.moveLimit = 2.5f + plan.cost * game.grid().cellSize() / (moveSpeed * 0.5f);
            focusOnUnit(sel);
          }
        }
      }
      if ((right && !prevRight) || (esc && !prevEsc)) game.deselect();
      if (tab && !prevTab) {
        game.selectNext();
        focusOnUnit(game.selected());
      }
      if (enter && !prevEnter) game.endTurn();
    }
    prevLeft = left;
    prevRight = right;
    prevTab = tab;
    prevEnter = enter;
    prevEsc = esc;

    // ---- unidades: seguir el camino con motion matching
    std::vector<SkinnedCharacter*> characters;
    for (auto& v : views) {
      glm::vec2 desired(0.f);
      if (!v.matcher->ready()) {  // sin los huesos que pide motion matching: teletransporte
        v.moving = false;
        v.matcher->setPosition(v.home);
      } else if (v.moving) {
        v.moveTimer += frameTime;
        if (v.moveTimer > v.moveLimit) v.moving = false;  // nunca bloquear el turno
        glm::vec3 to = v.waypoints[v.next] - v.matcher->position();
        to.y = 0.f;
        const float dist = glm::length(to);
        const bool last = v.next + 1 >= v.waypoints.size();
        if (dist < (last ? arriveRadius : kCornerRadius)) {
          if (last) v.moving = false;
          else v.next++;
        } else {
          float speed = moveSpeed;
          if (last) speed = std::min(moveSpeed, 0.8f + dist * 1.6f);  // frena al acercarse al destino
          desired = glm::vec2(to.x, to.z) / dist * speed;
        }
      }
      v.matcher->update(frameTime, desired);

      if (!v.moving && glm::length(v.matcher->velocity()) < 0.35f) {  // corrige el pequeño desvío final
        glm::vec3 p = v.matcher->position();
        glm::vec3 d = v.home - p;
        d.y = 0.f;
        if (glm::length(d) > 0.003f) v.matcher->setPosition(p + d * (1.f - std::exp(-6.f * frameTime)));
      }
      v.character->setPose(v.matcher->pose());
      v.character->modelMatrix = modelToLve * v.matcher->worldMatrix();
      characters.push_back(v.character.get());
    }
    anyMoving = false;
    for (const auto& v : views) anyMoving = anyMoving || v.moving;

    // ---- casillas (se dibujan una sola vez cada una, con el color de mayor prioridad)
    const bool showZones = game.selected() >= 0 && !anyMoving;
    MovePlan preview;
    std::vector<char> inPath(static_cast<size_t>(game.grid().cellCount()), 0);
    if (showZones && haveHover) {
      preview = game.planMove(hover);
      for (const auto& p : preview.path) inPath[game.grid().index(p)] = 1;
    }
    std::vector<TileInstance> tiles;
    const Unit* selUnit = game.selectedUnit();
    for (int z = 0; z < kGridD; z++) {
      for (int x = 0; x < kGridW; x++) {
        const GridPos p{x, z};
        if (game.grid().isBlocked(p)) continue;
        glm::vec4 col(1.f, 1.f, 1.f, 0.07f);
        if (showZones) {
          const Zone zone = game.zoneOf(p);
          if (zone == Zone::Blue) col = {0.2f, 0.5f, 1.f, 0.30f};
          if (zone == Zone::Yellow) col = {1.f, 0.78f, 0.15f, 0.30f};
        }
        const int uid = game.unitAt(p);
        if (uid >= 0 && game.unit(uid)->team == 0) col = {0.3f, 0.75f, 1.f, 0.28f};
        if (selUnit && selUnit->cell == p) col = {0.25f, 1.f, 0.45f, 0.55f};
        if (inPath[game.grid().index(p)] && !(selUnit && selUnit->cell == p)) {
          col = {0.4f, 1.f, 1.f, p == preview.path.back() ? 0.8f : 0.55f};
        }
        if (haveHover && p == hover) col = glm::mix(col, glm::vec4(1.f), 0.45f);

        TileInstance t;
        t.center = gameToLve(game.grid().cellCenter(p));
        t.center.y -= 0.004f;  // un poco sobre el suelo (en LVE arriba es -Y)
        t.halfSize = game.grid().cellSize() * kMmToLve * 0.5f * 0.92f;
        t.color = col;
        tiles.push_back(t);
      }
    }

    // ---- HUD en el título de la ventana
    if (hudTime >= 0.25f) {
      info.clear();
      if (preview.valid) {
        char b[96];
        std::snprintf(b, sizeof(b), " | mover: %.1f casillas = %d PA (%s)", preview.cost, preview.apCost,
                      preview.zone == Zone::Blue ? "azul" : "carrera");
        info = b;
      }
      char title[320];
      if (selUnit) {
        std::snprintf(title, sizeof(title), "TACTICS | Turno %d | %s PA %d/%d%s | %.0f FPS (peor %.0f ms) | Enter: fin de turno",
                      game.turn(), selUnit->name.c_str(), selUnit->ap, selUnit->maxAp, info.c_str(),
                      hudFrames / hudTime, hudWorst * 1000.f);
      } else {
        std::snprintf(title, sizeof(title), "TACTICS | Turno %d | sin unidad seleccionada (clic en un soldado o Tab) | %.0f FPS",
                      game.turn(), hudFrames / hudTime);
      }
      glfwSetWindowTitle(win, title);
      hudTime = 0.f;
      hudFrames = 0;
      hudWorst = 0.f;
    }

    // ---- dibujar
    if (auto commandBuffer = lveRenderer.beginFrame()) {
      int frameIndex = lveRenderer.getFrameIndex();
      FrameInfo frameInfo{frameIndex, frameTime, commandBuffer, camera, globalDescriptorSets[frameIndex], gameObjects};

      GlobalUbo ubo{};
      ubo.projection = camera.getProjection();
      ubo.view = camera.getView();
      ubo.inverseView = camera.getInverseView();
      ubo.ambientLightColor = {1.f, 1.f, 1.f, 0.22f};
      int lightIndex = 0;
      for (auto& kv : frameInfo.gameObjects) {  // luces fijas (sin la rotación del tutorial)
        auto& obj = kv.second;
        if (obj.pointLight == nullptr || lightIndex >= MAX_LIGHTS) continue;
        ubo.pointLights[lightIndex].position = glm::vec4(obj.transform.translation, 1.f);
        ubo.pointLights[lightIndex].color = glm::vec4(obj.color, obj.pointLight->lightIntensity);
        lightIndex++;
      }
      ubo.numLights = lightIndex;
      uboBuffers[frameIndex]->writeToBuffer(&ubo);
      uboBuffers[frameIndex]->flush();

      lveRenderer.beginSwapChainRenderPass(commandBuffer);
      simpleRenderSystem.renderGameObjects(frameInfo);   // suelo y jarrones
      skinnedRenderSystem.render(frameInfo, characters);  // soldados
      tileRenderSystem.render(frameInfo, tiles);          // casillas translúcidas al final
      lveRenderer.endSwapChainRenderPass(commandBuffer);
      lveRenderer.endFrame();
    }
  }

  vkDeviceWaitIdle(lveDevice.device());
}

}  // namespace lve

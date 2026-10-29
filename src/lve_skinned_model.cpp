#include "lve_skinned_model.hpp"

#include <glm/gtc/type_ptr.hpp>
#include <tinygltf/tiny_gltf.h>  // la implementación está en tinygltf_impl.cpp

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <unordered_map>

#ifndef ENGINE_DIR
#define ENGINE_DIR "../"
#endif

namespace lve {

// ======================================================================
//  Vertex / buffers
// ======================================================================

std::vector<VkVertexInputBindingDescription> LveSkinnedModel::Vertex::getBindingDescriptions() {
  std::vector<VkVertexInputBindingDescription> d(1);
  d[0].binding = 0;
  d[0].stride = sizeof(Vertex);
  d[0].inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
  return d;
}

std::vector<VkVertexInputAttributeDescription>
LveSkinnedModel::Vertex::getAttributeDescriptions() {
  std::vector<VkVertexInputAttributeDescription> a{};
  a.push_back({0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, position)});
  a.push_back({1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, color)});
  a.push_back({2, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, normal)});
  a.push_back({3, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(Vertex, uv)});
  a.push_back({4, 0, VK_FORMAT_R32G32B32A32_UINT, offsetof(Vertex, joints)});
  a.push_back({5, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Vertex, weights)});
  return a;
}

LveSkinnedModel::LveSkinnedModel(LveDevice& device, const Builder& builder) : lveDevice{device} {
  skeleton_ = builder.skeleton;
  clips_ = builder.clips;
  createVertexBuffers(builder.vertices);
  createIndexBuffers(builder.indices);
}

std::unique_ptr<LveSkinnedModel> LveSkinnedModel::createModelFromFile(
    LveDevice& device, const std::string& filepath) {
  Builder builder{};
  builder.loadGLTF(ENGINE_DIR + filepath);
  return std::make_unique<LveSkinnedModel>(device, builder);
}

void LveSkinnedModel::createVertexBuffers(const std::vector<Vertex>& vertices) {
  vertexCount = static_cast<uint32_t>(vertices.size());
  assert(vertexCount >= 3 && "Vertex count must be at least 3");
  VkDeviceSize bufferSize = sizeof(vertices[0]) * vertexCount;
  uint32_t vertexSize = sizeof(vertices[0]);

  LveBuffer stagingBuffer{
      lveDevice,
      vertexSize,
      vertexCount,
      VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT};
  stagingBuffer.map();
  stagingBuffer.writeToBuffer((void*)vertices.data());

  vertexBuffer = std::make_unique<LveBuffer>(
      lveDevice,
      vertexSize,
      vertexCount,
      VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
  lveDevice.copyBuffer(stagingBuffer.getBuffer(), vertexBuffer->getBuffer(), bufferSize);
}

void LveSkinnedModel::createIndexBuffers(const std::vector<uint32_t>& indices) {
  indexCount = static_cast<uint32_t>(indices.size());
  if (indexCount == 0) return;

  VkDeviceSize bufferSize = sizeof(indices[0]) * indexCount;
  uint32_t indexSize = sizeof(indices[0]);

  LveBuffer stagingBuffer{
      lveDevice,
      indexSize,
      indexCount,
      VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT};
  stagingBuffer.map();
  stagingBuffer.writeToBuffer((void*)indices.data());

  indexBuffer = std::make_unique<LveBuffer>(
      lveDevice,
      indexSize,
      indexCount,
      VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
  lveDevice.copyBuffer(stagingBuffer.getBuffer(), indexBuffer->getBuffer(), bufferSize);
}

void LveSkinnedModel::bind(VkCommandBuffer commandBuffer) {
  VkBuffer buffers[] = {vertexBuffer->getBuffer()};
  VkDeviceSize offsets[] = {0};
  vkCmdBindVertexBuffers(commandBuffer, 0, 1, buffers, offsets);
  if (indexBuffer) {
    vkCmdBindIndexBuffer(commandBuffer, indexBuffer->getBuffer(), 0, VK_INDEX_TYPE_UINT32);
  }
}

void LveSkinnedModel::draw(VkCommandBuffer commandBuffer) {
  if (indexBuffer) {
    vkCmdDrawIndexed(commandBuffer, indexCount, 1, 0, 0, 0);
  } else {
    vkCmdDraw(commandBuffer, vertexCount, 1, 0, 0);
  }
}

// ======================================================================
//  glTF helpers
// ======================================================================

namespace {

tinygltf::Model loadGltfFile(const std::string& filepath) {
  tinygltf::TinyGLTF loader;
  tinygltf::Model gltf;
  std::string err, warn;
  bool ok = false;
  bool binary = filepath.size() >= 4 && filepath.substr(filepath.size() - 4) == ".glb";
  ok = binary ? loader.LoadBinaryFromFile(&gltf, &err, &warn, filepath)
              : loader.LoadASCIIFromFile(&gltf, &err, &warn, filepath);
  if (!warn.empty()) std::cerr << "[glTF warn] " << warn << "\n";
  if (!ok) throw std::runtime_error("glTF: no se pudo cargar '" + filepath + "': " + err);
  return gltf;
}

const unsigned char* accessorData(
    const tinygltf::Model& m, const tinygltf::Accessor& a, size_t& stride) {
  const auto& view = m.bufferViews[a.bufferView];
  const auto& buf = m.buffers[view.buffer];
  int s = a.ByteStride(view);
  stride = s > 0 ? static_cast<size_t>(s)
                 : static_cast<size_t>(
                       tinygltf::GetComponentSizeInBytes(a.componentType) *
                       tinygltf::GetNumComponentsInType(a.type));
  return buf.data.data() + view.byteOffset + a.byteOffset;
}

// Lee cualquier accessor numérico como floats (count * numComponents). Respeta `normalized`.
std::vector<float> readFloats(const tinygltf::Model& m, int accessorIndex) {
  const auto& a = m.accessors[accessorIndex];
  const int nc = tinygltf::GetNumComponentsInType(a.type);
  const int cs = tinygltf::GetComponentSizeInBytes(a.componentType);
  std::vector<float> out(a.count * nc, 0.f);
  if (a.bufferView < 0) return out;

  size_t stride;
  const unsigned char* base = accessorData(m, a, stride);
  for (size_t i = 0; i < a.count; i++) {
    for (int c = 0; c < nc; c++) {
      const unsigned char* e = base + i * stride + c * cs;
      float v = 0.f;
      switch (a.componentType) {
        case TINYGLTF_COMPONENT_TYPE_FLOAT: std::memcpy(&v, e, 4); break;
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE:
          v = *e;
          if (a.normalized) v /= 255.f;
          break;
        case TINYGLTF_COMPONENT_TYPE_BYTE:
          v = *reinterpret_cast<const int8_t*>(e);
          if (a.normalized) v = std::max(v / 127.f, -1.f);
          break;
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: {
          uint16_t s;
          std::memcpy(&s, e, 2);
          v = s;
          if (a.normalized) v /= 65535.f;
          break;
        }
        case TINYGLTF_COMPONENT_TYPE_SHORT: {
          int16_t s;
          std::memcpy(&s, e, 2);
          v = s;
          if (a.normalized) v = std::max(v / 32767.f, -1.f);
          break;
        }
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT: {
          uint32_t s;
          std::memcpy(&s, e, 4);
          v = static_cast<float>(s);
          break;
        }
        default: break;
      }
      out[i * nc + c] = v;
    }
  }
  return out;
}

// Para índices y joints (enteros sin normalizar)
std::vector<uint32_t> readUInts(const tinygltf::Model& m, int accessorIndex) {
  const auto& a = m.accessors[accessorIndex];
  const int nc = tinygltf::GetNumComponentsInType(a.type);
  const int cs = tinygltf::GetComponentSizeInBytes(a.componentType);
  std::vector<uint32_t> out(a.count * nc, 0);
  if (a.bufferView < 0) return out;

  size_t stride;
  const unsigned char* base = accessorData(m, a, stride);
  for (size_t i = 0; i < a.count; i++) {
    for (int c = 0; c < nc; c++) {
      const unsigned char* e = base + i * stride + c * cs;
      uint32_t v = 0;
      switch (a.componentType) {
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE: v = *e; break;
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: {
          uint16_t s;
          std::memcpy(&s, e, 2);
          v = s;
          break;
        }
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT: std::memcpy(&v, e, 4); break;
        default: break;
      }
      out[i * nc + c] = v;
    }
  }
  return out;
}

glm::mat4 nodeLocalMatrix(const tinygltf::Node& n) {
  if (n.matrix.size() == 16) {
    glm::mat4 m;
    for (int i = 0; i < 16; i++) glm::value_ptr(m)[i] = static_cast<float>(n.matrix[i]);
    return m;
  }
  BoneTransform bt;
  if (n.translation.size() == 3) bt.t = glm::vec3(n.translation[0], n.translation[1], n.translation[2]);
  if (n.rotation.size() == 4) {  // glTF: (x, y, z, w)
    bt.r = glm::quat(
        static_cast<float>(n.rotation[3]),
        static_cast<float>(n.rotation[0]),
        static_cast<float>(n.rotation[1]),
        static_cast<float>(n.rotation[2]));
  }
  if (n.scale.size() == 3) bt.s = glm::vec3(n.scale[0], n.scale[1], n.scale[2]);
  return toMat4(bt);
}

BoneTransform nodeLocalTRS(const tinygltf::Node& n) {
  if (n.matrix.size() == 16) return decomposeTRS(nodeLocalMatrix(n));
  BoneTransform bt;
  if (n.translation.size() == 3) bt.t = glm::vec3(n.translation[0], n.translation[1], n.translation[2]);
  if (n.rotation.size() == 4) {
    bt.r = glm::normalize(glm::quat(
        static_cast<float>(n.rotation[3]),
        static_cast<float>(n.rotation[0]),
        static_cast<float>(n.rotation[1]),
        static_cast<float>(n.rotation[2])));
  }
  if (n.scale.size() == 3) bt.s = glm::vec3(n.scale[0], n.scale[1], n.scale[2]);
  return bt;
}

// nodeToBone: índice de nodo glTF -> índice de hueso (ya reordenado)
void parseAnimations(
    const tinygltf::Model& gltf,
    const std::unordered_map<int, int>& nodeToBone,
    int boneCount,
    std::vector<AnimationClip>& out) {
  for (const auto& anim : gltf.animations) {
    AnimationClip clip;
    clip.name = anim.name.empty() ? "clip" + std::to_string(out.size()) : anim.name;
    clip.channels.resize(boneCount);

    for (const auto& ch : anim.channels) {
      auto it = nodeToBone.find(ch.target_node);
      if (it == nodeToBone.end()) continue;  // anima algo que no es hueso
      const auto& sampler = anim.samplers[ch.sampler];

      std::vector<float> times = readFloats(gltf, sampler.input);
      std::vector<float> vals = readFloats(gltf, sampler.output);
      if (times.empty()) continue;
      clip.duration = std::max(clip.duration, times.back());

      const bool cubic = sampler.interpolation == "CUBICSPLINE";  // [in-tangent, valor, out-tangent]
      auto valueIndex = [&](size_t i) { return cubic ? 3 * i + 1 : i; };
      BoneChannel& bc = clip.channels[it->second];

      if (ch.target_path == "translation" || ch.target_path == "scale") {
        Track<glm::vec3>& tr = (ch.target_path == "translation") ? bc.t : bc.s;
        tr.times = times;
        tr.values.resize(times.size());
        for (size_t i = 0; i < times.size(); i++) {
          size_t k = valueIndex(i) * 3;
          tr.values[i] = glm::vec3(vals[k], vals[k + 1], vals[k + 2]);
        }
      } else if (ch.target_path == "rotation") {
        bc.r.times = times;
        bc.r.values.resize(times.size());
        for (size_t i = 0; i < times.size(); i++) {
          size_t k = valueIndex(i) * 4;  // (x, y, z, w)
          bc.r.values[i] = glm::normalize(glm::quat(vals[k + 3], vals[k], vals[k + 1], vals[k + 2]));
        }
      }
      // "weights" (morph targets) se ignoran aquí
    }
    out.push_back(std::move(clip));
  }
}

}  // namespace

// ======================================================================
//  Builder::loadGLTF
// ======================================================================

void LveSkinnedModel::Builder::loadGLTF(const std::string& filepath) {
  tinygltf::Model gltf = loadGltfFile(filepath);
  if (gltf.skins.empty()) {
    throw std::runtime_error("glTF sin skin (huesos): " + filepath);
  }
  const tinygltf::Skin& skin = gltf.skins[0];
  const int nJoints = static_cast<int>(skin.joints.size());

  // --- jerarquía de nodos
  std::vector<int> parentNode(gltf.nodes.size(), -1);
  for (size_t i = 0; i < gltf.nodes.size(); i++) {
    for (int c : gltf.nodes[i].children) parentNode[c] = static_cast<int>(i);
  }
  std::unordered_map<int, int> nodeToOldJoint;
  for (int j = 0; j < nJoints; j++) nodeToOldJoint[skin.joints[j]] = j;

  // padre = antecesor más cercano que también sea hueso
  std::vector<int> oldParent(nJoints, -1);
  std::vector<std::vector<int>> children(nJoints);
  std::vector<int> roots;
  for (int j = 0; j < nJoints; j++) {
    int n = parentNode[skin.joints[j]];
    while (n >= 0 && !nodeToOldJoint.count(n)) n = parentNode[n];
    oldParent[j] = (n >= 0) ? nodeToOldJoint[n] : -1;
    if (oldParent[j] >= 0) children[oldParent[j]].push_back(j);
    else roots.push_back(j);
  }

  // --- reordenar: DFS => padres siempre antes que hijos
  std::vector<int> order;
  std::vector<int> newIndex(nJoints, -1);
  for (int r : roots) {
    std::vector<int> stack{r};
    while (!stack.empty()) {
      int j = stack.back();
      stack.pop_back();
      newIndex[j] = static_cast<int>(order.size());
      order.push_back(j);
      for (auto it = children[j].rbegin(); it != children[j].rend(); ++it) stack.push_back(*it);
    }
  }

  // --- inverse bind matrices
  std::vector<float> ibm;
  if (skin.inverseBindMatrices >= 0) ibm = readFloats(gltf, skin.inverseBindMatrices);

  skeleton = Skeleton{};
  skeleton.names.resize(nJoints);
  skeleton.parent.resize(nJoints);
  skeleton.inverseBind.resize(nJoints);
  skeleton.bindPose.resize(nJoints);
  std::unordered_map<int, int> nodeToBone;
  for (int nj = 0; nj < nJoints; nj++) {
    int oj = order[nj];
    const tinygltf::Node& node = gltf.nodes[skin.joints[oj]];
    skeleton.names[nj] = node.name;
    skeleton.parent[nj] = (oldParent[oj] < 0) ? -1 : newIndex[oldParent[oj]];
    skeleton.inverseBind[nj] =
        (ibm.size() >= static_cast<size_t>(16 * (oj + 1))) ? glm::make_mat4(&ibm[16 * oj])
                                                            : glm::mat4(1.f);
    skeleton.bindPose[nj] = nodeLocalTRS(node);
    nodeToBone[skin.joints[oj]] = nj;
  }

  // transformación de los nodos no-hueso por encima de la raíz (Armature, etc.)
  if (!order.empty()) {
    glm::mat4 M(1.f);
    int n = parentNode[skin.joints[order[0]]];
    while (n >= 0) {
      M = nodeLocalMatrix(gltf.nodes[n]) * M;
      n = parentNode[n];
    }
    skeleton.rootTransform = M;
  }

  // --- malla(s) skinned
  vertices.clear();
  indices.clear();
  for (const tinygltf::Node& node : gltf.nodes) {
    if (node.mesh < 0 || node.skin != 0) continue;
    const tinygltf::Mesh& mesh = gltf.meshes[node.mesh];

    for (const tinygltf::Primitive& prim : mesh.primitives) {
      if (prim.mode != TINYGLTF_MODE_TRIANGLES && prim.mode != -1) continue;
      auto pPos = prim.attributes.find("POSITION");
      auto pJoi = prim.attributes.find("JOINTS_0");
      auto pWei = prim.attributes.find("WEIGHTS_0");
      if (pPos == prim.attributes.end() || pJoi == prim.attributes.end() ||
          pWei == prim.attributes.end()) {
        std::cerr << "[glTF] primitiva sin POSITION/JOINTS_0/WEIGHTS_0 ignorada\n";
        continue;
      }
      auto pNor = prim.attributes.find("NORMAL");
      auto pUv = prim.attributes.find("TEXCOORD_0");

      std::vector<float> pos = readFloats(gltf, pPos->second);
      std::vector<float> wei = readFloats(gltf, pWei->second);
      std::vector<uint32_t> joi = readUInts(gltf, pJoi->second);
      std::vector<float> nor, uv;
      if (pNor != prim.attributes.end()) nor = readFloats(gltf, pNor->second);
      if (pUv != prim.attributes.end()) uv = readFloats(gltf, pUv->second);

      glm::vec3 color{0.8f};
      if (prim.material >= 0) {
        const auto& bc = gltf.materials[prim.material].pbrMetallicRoughness.baseColorFactor;
        if (bc.size() >= 3) color = glm::vec3(bc[0], bc[1], bc[2]);
      }

      const uint32_t base = static_cast<uint32_t>(vertices.size());
      const size_t n = pos.size() / 3;
      for (size_t i = 0; i < n; i++) {
        Vertex v{};
        v.position = {pos[3 * i], pos[3 * i + 1], pos[3 * i + 2]};
        v.color = color;
        if (nor.size() >= 3 * (i + 1)) v.normal = {nor[3 * i], nor[3 * i + 1], nor[3 * i + 2]};
        if (uv.size() >= 2 * (i + 1)) v.uv = {uv[2 * i], uv[2 * i + 1]};

        glm::vec4 w{wei[4 * i], wei[4 * i + 1], wei[4 * i + 2], wei[4 * i + 3]};
        float sum = w.x + w.y + w.z + w.w;
        v.weights = (sum > 1e-6f) ? w / sum : glm::vec4(1.f, 0.f, 0.f, 0.f);
        for (int k = 0; k < 4; k++) {
          uint32_t oj = joi[4 * i + k];
          v.joints[k] = (oj < static_cast<uint32_t>(nJoints)) ? newIndex[oj] : 0;
        }
        vertices.push_back(v);
      }

      if (prim.indices >= 0) {
        for (uint32_t idx : readUInts(gltf, prim.indices)) indices.push_back(base + idx);
      } else {
        for (size_t i = 0; i < n; i++) indices.push_back(base + static_cast<uint32_t>(i));
      }
    }
  }
  if (vertices.empty()) throw std::runtime_error("glTF sin mallas skinned: " + filepath);

  clips.clear();
  parseAnimations(gltf, nodeToBone, nJoints, clips);

  std::cout << "[glTF] " << filepath << ": " << vertices.size() << " vértices, " << nJoints
            << " huesos, " << clips.size() << " animaciones\n";
}

// ======================================================================
//  Solo animaciones de otro archivo (empareja por nombre de hueso)
// ======================================================================

std::vector<AnimationClip> LveSkinnedModel::loadAnimationsFromFile(
    const std::string& filepath, const Skeleton& skeleton) {
  tinygltf::Model gltf = loadGltfFile(ENGINE_DIR + filepath);

  std::unordered_map<std::string, int> boneByName;
  for (int b = 0; b < skeleton.boneCount(); b++) {
    boneByName[normalizeBoneName(skeleton.names[b])] = b;
  }
  std::unordered_map<int, int> nodeToBone;
  for (size_t n = 0; n < gltf.nodes.size(); n++) {
    auto it = boneByName.find(normalizeBoneName(gltf.nodes[n].name));
    if (it != boneByName.end()) nodeToBone[static_cast<int>(n)] = it->second;
  }
  if (nodeToBone.empty()) {
    throw std::runtime_error("Ningún hueso coincide por nombre en: " + filepath);
  }

  std::vector<AnimationClip> clips;
  parseAnimations(gltf, nodeToBone, skeleton.boneCount(), clips);
  // nombra el clip con el archivo si el clip no tiene nombre útil
  std::string base = filepath.substr(filepath.find_last_of("/\\") + 1);
  for (auto& c : clips) {
    if (clips.size() == 1 || c.name.rfind("clip", 0) == 0) c.name = base;
  }
  std::cout << "[glTF] " << filepath << ": " << clips.size() << " animaciones ("
            << nodeToBone.size() << " huesos emparejados)\n";
  return clips;
}

}  // namespace lve

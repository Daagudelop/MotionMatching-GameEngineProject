#version 450

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 color;
layout(location = 2) in vec3 normal;
layout(location = 3) in vec2 uv;
layout(location = 4) in uvec4 inJoints;
layout(location = 5) in vec4 inWeights;

layout(location = 0) out vec3 fragColor;
layout(location = 1) out vec3 fragPosWorld;
layout(location = 2) out vec3 fragNormalWorld;

struct PointLight {
  vec4 position; // ignore w
  vec4 color;    // w is intensity
};

layout(set = 0, binding = 0) uniform GlobalUbo {
  mat4 projection;
  mat4 view;
  mat4 invView;
  vec4 ambientLightColor; // w is intensity
  PointLight pointLights[10];
  int numLights;
} ubo;

// set 1: matrices de hueso (global * inverseBind), una por hueso
layout(std430, set = 1, binding = 0) readonly buffer Joints {
  mat4 joints[];
};

layout(push_constant) uniform Push {
  mat4 modelMatrix;
  mat4 normalMatrix;
} push;

void main() {
  mat4 skin =
      inWeights.x * joints[inJoints.x] +
      inWeights.y * joints[inJoints.y] +
      inWeights.z * joints[inJoints.z] +
      inWeights.w * joints[inJoints.w];

  vec4 positionWorld = push.modelMatrix * skin * vec4(position, 1.0);
  gl_Position = ubo.projection * ubo.view * positionWorld;

  // aprox. válida mientras el skinning no tenga escalas no uniformes
  fragNormalWorld = normalize(mat3(push.normalMatrix) * mat3(skin) * normal);
  fragPosWorld = positionWorld.xyz;
  fragColor = color;
}

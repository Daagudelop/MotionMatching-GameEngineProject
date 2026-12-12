#version 450

layout(location = 0) out vec4 fragColor;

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

layout(push_constant) uniform Push {
  vec4 centerSize; // xyz = centro, w = mitad del lado
  vec4 color;
} push;

const vec2 CORNERS[6] = vec2[](
  vec2(-1.0, -1.0), vec2(1.0, -1.0), vec2(1.0, 1.0),
  vec2(-1.0, -1.0), vec2(1.0, 1.0), vec2(-1.0, 1.0)
);

void main() {
  vec2 c = CORNERS[gl_VertexIndex];
  vec3 p = push.centerSize.xyz + vec3(c.x, 0.0, c.y) * push.centerSize.w;
  gl_Position = ubo.projection * ubo.view * vec4(p, 1.0);
  fragColor = push.color;
}

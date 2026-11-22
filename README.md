# Little Vulkan Engine + Motion Matching

Extensión del [Little Vulkan Engine](https://github.com/blurrypiano/littleVulkanEngine) de Brendan Galea que añade **animación esquelética con skinning en GPU** y un sistema de **motion matching** para controlar un personaje en tiempo real con el teclado.

El motor base (ventana, dispositivo Vulkan, swap chain, pipelines, descriptores, luces puntuales, cámara…) se mantiene tal cual en el repositorio original. Todo lo que aparece en la sección [Qué se añadió](#qué-se-añadió) es trabajo nuevo de este proyecto.

> Este repositorio **no es** el tutorial original. Si buscas la serie de vídeos y los tutoriales 0–27, ve al [repositorio de blurrypiano](https://github.com/blurrypiano/littleVulkanEngine). Los `tutorials/*.md` y las instrucciones de plataforma heredadas se conservan por trazabilidad.

---

## Contenido

- [Qué es motion matching](#qué-es-motion-matching)
- [Qué se añadió](#qué-se-añadió)
- [Cómo funciona](#cómo-funciona)
- [Controles](#controles)
- [Compilación](#compilación)
- [Usar tu propio personaje y animaciones](#usar-tu-propio-personaje-y-animaciones)
- [Configuración](#configuración)
- [Estructura del proyecto](#estructura-del-proyecto)
- [Limitaciones conocidas](#limitaciones-conocidas)
- [Créditos y licencias](#créditos-y-licencias)

---

## Qué es motion matching

En lugar de una máquina de estados con transiciones dibujadas a mano (idle → walk → run…), motion matching guarda **todos los fotogramas** de una base de datos de animaciones como vectores de características (posición y velocidad de los pies, velocidad de la cadera, trayectoria futura deseada). En cada búsqueda se construye un vector de consulta con el estado actual y la intención del jugador, se busca el fotograma más parecido y se salta a él. El resultado es un movimiento que responde de forma natural al input sin definir transiciones explícitas.

## Qué se añadió

Respecto al motor base, este proyecto incorpora:

| Área | Archivos | Descripción |
| --- | --- | --- |
| Animación | `lve_animation.{hpp,cpp}` | Esqueleto, clips con keyframes por canal (T/R/S), muestreo, mezcla de poses y cinemática directa. **No depende de Vulkan.** |
| Motion matching | `lve_motion_matching.{hpp,cpp}` | Base de datos de características, búsqueda, trayectoria, root motion, steering e *inertialization*. **No depende de Vulkan.** |
| Carga glTF | `lve_skinned_model.{hpp,cpp}`, `tinygltf_impl.cpp` | Malla con huesos y pesos desde `.glb`/`.gltf`; carga de clips sueltos desde otros archivos, emparejando huesos por nombre. |
| Personaje | `lve_skinned_character.{hpp,cpp}` | Instancia de un modelo con pose actual y *storage buffer* de matrices de hueso (uno por frame en vuelo). |
| Render | `systems/skinned_render_system.*`, `shaders/skinned.{vert,frag}` | Sistema de render y shaders para skinning por GPU (set 1, binding 0: matrices `global * inverseBind`). |
| Aplicación | `first_app.cpp` | Escena de demostración, input del personaje, HUD en el título de la ventana y depuración visual de la trayectoria. |
| Dispositivo | `lve_device.cpp` | La selección de GPU ahora prefiere discreta > integrada > otras (antes tomaba la primera apta) y lista las GPU detectadas. |
| Dependencias | `external/tinygltf/` | [tinygltf](https://github.com/syoyo/tinygltf) (con `json.hpp` y `stb_image`) para leer glTF. |
| Recursos | `models/character/` | Personaje y clips (ver [Créditos](#créditos-y-licencias)). |

## Cómo funciona

```
 .glb (malla + esqueleto)         .glb de clips (idle, walk, run, start, stop…)
            │                                   │
            └───────────────┬───────────────────┘
                            ▼
                 MotionDatabase::build
          (muestrea cada clip a 30 fps → vectores de 27 dim.)
                            │
   teclado ──► velocidad    ▼
   deseada ──► MotionMatcher::update  ── cada 0.05 s ──► búsqueda por fuerza bruta
                            │                                      │
                            │◄──────── salto de fotograma si mejora el coste ──┘
                            ▼
        root motion + steering ─► inertialization ─► Pose final
                            ▼
        SkinnedCharacter::setPose ─► matrices de hueso (CPU) ─► storage buffer ─► skinned.vert
```

### Vector de características (27 dimensiones)

Todo se expresa en el marco local del *root* (proyección de la cadera sobre el suelo, orientada según las caderas):

| Dimensiones | Contenido | Peso por defecto |
| --- | --- | --- |
| 0–5 | Posición de pie izquierdo y derecho | `wFootPos = 0.75` |
| 6–11 | Velocidad de ambos pies | `wFootVel = 1.0` |
| 12–14 | Velocidad de la cadera | `wHipVel = 1.0` |
| 15–20 | Trayectoria futura: posición XZ a +0.2, +0.4 y +0.6 s | `wTrajPos = 1.0` |
| 21–26 | Trayectoria futura: dirección (sen, cos) a +0.2, +0.4 y +0.6 s | `wTrajDir = 1.5` |

Las características se normalizan con media por dimensión y desviación típica **por grupo**, y luego se aplican los pesos.

### Búsqueda y transiciones

- **Consulta:** las dimensiones de pose se copian del fotograma que se está reproduciendo; la trayectoria se calcula haciendo que la velocidad actual converja exponencialmente a la deseada (`trajectoryTau`, o `brakeTau` al frenar).
- **Búsqueda:** fuerza bruta sobre todas las filas de la base de datos, cada `searchInterval` (0.05 s).
- **Cuándo saltar:** el coste nuevo debe ser menor que `coste_actual * transitionThreshold` y mejorar al menos `minCostImprovement`. Para evitar vibración se espera `minTransitionTime`, salvo que la mejora sea muy clara (`urgentThreshold`), por ejemplo al soltar las teclas.
- **Clips cíclicos vs. no cíclicos:** se deciden por palabras clave en el nombre del clip (`idle`, `walk`, `run`… frente a `start`, `stop`, `turn`). En los clips no cíclicos los últimos 0.6 s no son buscables.
- **Parada:** los clips de tipo `stop` se reproducen más rápido (`stopClipSpeed`) y, al quedar el personaje quieto, se salta a un idle sin esperar a que termine.

### Movimiento y suavizado

- **Root motion:** el personaje se desplaza lo que se movió la cadera entre dos estados de la animación; las poses se evalúan con el movimiento horizontal y el yaw de la cadera eliminados (`rootRemovedPose`).
- **Steering:** giro automático hacia la dirección deseada con aceleración angular limitada, para que arranque y termine suave y funcione aunque no haya clips de giro.
- **Inertialization:** tras un salto no se hace crossfade con el clip anterior; se sigue el clip nuevo y se desvanece la diferencia de pose **y de velocidad** (offsets por hueso con `inertializationHalflife`). Es más fluido y no produce "fantasmas". El crossfade clásico sigue disponible con `useInertialization = false`.

## Controles

| Tecla | Acción |
| --- | --- |
| `W` `A` `S` `D` | Mover la cámara en el plano XZ |
| `Q` / `E` | Bajar / subir la cámara |
| Flechas | Girar la cámara |
| `I` `J` `K` `L` | Mover el personaje (adelante, izquierda, atrás, derecha) |
| `U` (mantener) | Correr |
| `M` | Activar motion matching |
| `1`…`9` | Reproducir directamente el clip N (desactiva motion matching) |

El **título de la ventana** funciona como HUD: modo actual, FPS, peor frame, clip en reproducción, velocidad y saltos por segundo. Los **tres puntos amarillos** en la escena son la trayectoria predicha a +0.2, +0.4 y +0.6 s. Cada salto se imprime en consola (`logTransitions`).

## Compilación

### Requisitos

- Compilador con C++17
- CMake ≥ 3.11
- [Vulkan SDK](https://vulkan.lunarg.com/) (incluye `glslangValidator`, necesario para compilar los shaders)
- [GLFW](https://www.glfw.org/) ≥ 3.3
- [GLM](https://github.com/g-truc/glm)
- `tinyobjloader` y `tinygltf` ya vienen incluidos en `external/`

Los archivos `.spv` están en `.gitignore`: **hay que compilar los shaders** (target `Shaders`) antes de ejecutar.

### Windows (Visual Studio)

1. Copia `envWindowsExample.cmake` a `.env.cmake` y ajusta las rutas:

   ```cmake
   set(GLFW_PATH       C:/libs/glfw-3.x.bin.WIN64)
   set(GLM_PATH        C:/libs/glm)
   set(VULKAN_SDK_PATH C:/VulkanSDK/<version>)
   ```

2. Genera el proyecto:

   ```powershell
   mkdir build
   cmake -S . -B .\build\
   ```

3. Abre la solución generada en `build/`, compila primero el proyecto **Shaders** y luego **LveEngine**, y ejecútalo. El directorio de trabajo del depurador ya está fijado en `build/`, y los recursos se buscan en `../` (`ENGINE_DIR`).

### Windows (MinGW)

Define `MINGW_PATH` en `.env.cmake` y ejecuta `./mingwBuild.bat`.

### Linux

```bash
sudo apt install vulkan-tools libvulkan-dev vulkan-validationlayers-dev spirv-tools \
                 libglfw3-dev libglm-dev cmake
./unixBuild.sh
```

### macOS

Instala el [Vulkan SDK](https://vulkan.lunarg.com/) y Homebrew, luego `brew install cmake glfw glm` y `./unixBuild.sh`.

> Estas dos últimas plataformas siguen las instrucciones del proyecto original; el desarrollo de esta extensión se ha hecho en Windows con Visual Studio.

## Usar tu propio personaje y animaciones

1. **Personaje:** coloca un `.glb` con malla y esqueleto en `models/character/character.glb`. Se usa el primer *skin* del archivo.
2. **Clips:** todo `.glb` dentro de `models/character/` (excepto `character.glb`) se carga automáticamente como fuente de animaciones. Los huesos se emparejan **por nombre** con los del esqueleto del personaje, así que deben compartir rig. Los clips vacíos se descartan.
3. **Nombres de clip:** el nombre del archivo/clip decide su comportamiento (ver `loopKeywords`, `nonLoopKeywords`, `excludeKeywords` y `stopKeywords` en `MotionMatchingConfig`). Por ejemplo `walking.glb` → cíclico, `stop_walking.glb` → no cíclico y de parada.
4. **Huesos:** motion matching necesita localizar `Hips`, `LeftFoot`, `RightFoot`, `LeftUpLeg` y `RightUpLeg`. Se buscan por **sufijo** sin distinguir mayúsculas ni signos, de modo que `mixamorig:Hips` coincide con `Hips`. Si tu rig usa otros nombres, cámbialos en `MotionMatchingConfig`. Si no se encuentran, la app arranca en modo reproducción en vez de motion matching.
5. **Orientación:** el sistema asume +Y arriba y que el personaje mira a +Z en reposo. Si tu modelo mira a −Z, activa `mmConfig.flipForward = true`.
6. **Escala y suelo:** ajusta `kCharacterScale` y la altura del suelo en `first_app.cpp`. Ten en cuenta que LVE usa **+Y hacia abajo**, por lo que el modelo se rota 180° sobre X al pasar del espacio glTF al mundo de LVE.

Para convertir FBX de [Mixamo](https://www.mixamo.com/) a glTF puedes usar `FBX2glTF` (hay un ejecutable para Windows en `models/character/`). Descarga las animaciones **sin** la opción *In Place*: motion matching necesita el desplazamiento de la cadera para calcular velocidades y root motion.

## Configuración

Todos los parámetros están en `MotionMatchingConfig` (`src/lve_motion_matching.hpp`). Los más útiles:

| Parámetro | Por defecto | Efecto |
| --- | --- | --- |
| `fps` | 30 | Resolución de muestreo de la base de datos |
| `trajectoryTimes` | 0.2 / 0.4 / 0.6 s | Horizonte de la trayectoria futura |
| `searchInterval` | 0.05 s | Frecuencia de búsqueda |
| `transitionThreshold` | 0.8 | Más bajo = salta menos |
| `minTransitionTime` | 0.2 s | Tiempo mínimo entre saltos |
| `urgentThreshold` | 0.35 | Permite saltar antes si la mejora es clara |
| `useInertialization` | `true` | Inertialization en lugar de crossfade |
| `inertializationHalflife` | 0.1 s | Más bajo = transición más rápida |
| `blendTime` | 0.2 s | Duración del crossfade (si no hay inertialization) |
| `trajectoryTau` / `brakeTau` | 0.25 / 0.12 s | Rapidez con la que la velocidad alcanza la deseada |
| `steerTurnRate` / `steerAccel` | 2.0 rad/s / 8.0 rad/s² | Giro automático |
| `queryTurnLimit` | 0.7 rad | Cuánto giro se anticipa al decidir el clip |
| `stopClipSpeed` | 1.5 | Velocidad de reproducción de los clips de parada |
| `excludeKeywords` | `{"strafe"}` | Clips cargados pero no usados como candidatos |
| `logTransitions` | `true` | Imprime cada salto en consola |

Un buen punto de partida para depurar: sube `wTrajDir`/`wTrajPos` si el personaje reacciona lento al input, y sube `minTransitionTime` o baja `transitionThreshold` si "brinca" entre clips.

## Estructura del proyecto

```
src/
├── first_app.cpp / .hpp            Aplicación, escena e input   (modificado)
├── lve_device.cpp                  Selección de GPU             (modificado)
├── lve_animation.*                 Esqueleto, clips, FK         (nuevo)
├── lve_motion_matching.*           Motion matching              (nuevo)
├── lve_skinned_model.*             Malla + glTF                 (nuevo)
├── lve_skinned_character.*         Instancia + buffers de hueso (nuevo)
├── tinygltf_impl.cpp               Implementación de tinygltf   (nuevo)
├── systems/
│   └── skinned_render_system.*     Render con skinning          (nuevo)
└── ...                             Resto del motor original
shaders/
├── skinned.vert / skinned.frag     Skinning por GPU             (nuevo)
└── ...                             Shaders originales
models/character/                   Personaje y clips (glb / fbx)
external/                           tinyobjloader (original) y tinygltf (nuevo)
tutorials/                          Documentación del proyecto original
```

## Limitaciones conocidas

- La búsqueda es por **fuerza bruta** (sin KD-tree ni aceleración); funciona bien con la base de datos pequeña actual, pero escalará linealmente con más clips.
- Los clips de *strafe* se cargan pero **no** se usan como candidatos: el sistema no modela movimiento lateral sin giro.
- No hay clips de giro en el conjunto actual; el giro lo resuelve el steering automático.
- Las matrices de hueso se calculan en CPU y se suben una vez por frame.
- El skinning usa una aproximación para normales válida solo sin escalas no uniformes.
- La escala y la altura del suelo del personaje están fijadas en el código de la demo.

## Créditos y licencias

- **Motor base:** [Little Vulkan Engine](https://github.com/blurrypiano/littleVulkanEngine) © 2020 Brendan Galea, licencia MIT (ver [`LICENSE.md`](LICENSE.md)).
- **Motion matching, animación esquelética y skinning:** Daniel Felipe Agudelo Parra.
- **Librerías:** [GLM](https://github.com/g-truc/glm), [GLFW](https://www.glfw.org/), [tinyobjloader](https://github.com/tinyobjloader/tinyobjloader), [tinygltf](https://github.com/syoyo/tinygltf) (con `json.hpp` y `stb_image`).
- **Personaje y animaciones:** modelo *X Bot* y clips descargados de [Mixamo](https://www.mixamo.com/) (Adobe). Revisa sus términos de uso antes de redistribuir los archivos de `models/character/`.
- *Vulkan* y el logo de Vulkan son marcas registradas de [Khronos Group Inc.](http://www.khronos.org)

### Referencias sobre motion matching

- Simon Clavet, *Motion Matching and The Road to Next-Gen Animation* (GDC 2016).
- Daniel Holden, [*Spring-It-On: The Game Developer's Spring-Roll-Call*](https://theorangeduck.com/page/spring-roll-call) e [*Inertialization*](https://theorangeduck.com/page/dead-blending) (The Orange Duck).
- David Bollo, *Inertialization: High-Performance Animation Transitions in Gears of War* (GDC 2018).


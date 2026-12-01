# Gemelo Digital Inteligente UNT — Facultad de Ciencias Económicas I (`C++17` + `OpenGL 3.3 Core` + `GLSL 330`)

> **Aviso de alcance académico:** Esta aplicación constituye un modelo académico experimental desarrollado para la asignatura de **Computación Gráfica — Escuela Profesional de Informática (Ciclo IV, Sección B)** de la **Universidad Nacional de Trujillo (UNT)** (Docente: **Ing. Peralta Luján José Luis**) y **no constituye una certificación oficial de seguridad ni sustituye inspecciones INDECI**.


**Repositorio Oficial (Entregable 2):** https://github.com/edissonaq/gemelo-digital-unt  
**Descarga de Activos 3D (`.glb`) y Ejecutable Portable (`v1.0.0`):** https://github.com/edissonaq/gemelo-digital-unt/releases/tag/v1.0.0

## Integrantes del Equipo
- **Anticona Quispe Edinson Daniel** (`Daniel`)
- **Cipiran Mercedes Omar Eduardo** (`Omar`)
- **García Jara Jhordan David** (`Jhordan`)
- **Horna Fabian Abdias Isai** (`Abdías`) — [@Salvojo](https://github.com/Salvojo)
- **Llanos Avila Eduardo** (`Eduardo`)

---

## Arquitectura Modular (`13` Subsistemas en `motor_cpp_opengl/include/`)
1. `renderer.hpp` — Renderizador `OpenGL 3.3 Core`, *Shadow Mapping* `2048×2048` con `PCF 3×3`, *instancing* por GPU (`204` pupitres en `1` llamada de dibujo) y gizmos `TRS`.
2. `scene_resources.hpp` — Carga nativa `glTF 2.0` (`.glb`) e importación jerárquica en vivo `.obj` y `.fbx` mediante `Assimp` (`aiNode`).
3. `animation.hpp` — *Linear Blend Skinning* (`LBS`) de `27` articulaciones óseas, interpolación cuaterniónica `slerp` y `4` clips (`01_Idle`, `02_Walk`, `03_Turn`, `04_React`).
4. `physics_collisions.hpp` — Árbol `BVH` binario (`23,159` nodos sobre `51,134` triángulos), intersección exacta Möller–Trumbore y colisión deslizante anti-traspaso (`0` traspasos de muros).
5. `navigation.hpp` — Grafo 3D multicapa (`3` pisos, `3` escaleras en U, `20` puertas reales y `2` salidas exteriores abiertas en Piso 1, `0` aristas cruzando muros) con `A*`, `Dijkstra` y bloqueo dinámico por nodos y aristas.
6. `simulation.hpp` — Paso fijo `dt = 1/60 s`, velocidad de evacuación calibrada (`2.00 m/s`), aceleración humana acotada (`||a|| <= 3.2 m/s²`), *Social Force*, obstáculos móviles y `FSM` de `5` estados.
7. `interface_ui.hpp` — HUD translúcido a pantalla completa (`F11` / `Tab`), `5` modos de cámara (perspectiva/ortográfica), **Modo Pizarra Docente** y Matriz de Confusión `11×11`.
8. `audio_input.hpp` y 9. `stt.hpp` — Captura de micrófono `OpenAL` a `16 kHz` con `VAD` + transcripción neuronal local `Whisper.cpp` (`ggml-base.bin`) en hilo asíncrono.
10. `ai_orchestrator.hpp` — Orquestador híbrido `Gemini` sobre `HTTPS TLS` (con inyección de `ESTADO_ESCENA_JSON` vivo) + `NLU` local determinista + Validador de seguridad C++ de `6` capas (`100 %` rechazo de inyecciones).
11. `tts.hpp` y 12. `visemes.hpp` — Síntesis vocal multivoz `ElevenLabs` (`5` timbres masculinos con marcas temporales por carácter), conmutación local `< 100 ms` (`~2.5 ms` medidos) a `libespeak-ng` y `9` *morph targets* faciales por `GL_TEXTURE_BUFFER` en `world_pbr.vert` (desfase medido por correlación cruzada de Pearson entre `-6 ms` y `-2 ms`).
13. `metrics.hpp` — Exportación reproducible `CSV` (`UTF-8-BOM` `;`) / `JSON` y botón de purga inmediata de grabaciones y transcripciones de voz (Sección 9.5).

---

## Shaders Propios (`GLSL 330 core` en `motor_cpp_opengl/shaders/`)
- `world_pbr.vert` / `world_pbr.frag` — Pipeline `M · V · P`, *skinning* `LBS` de `27` huesos, `9` *morph targets* vía `TBO`, iluminación Blinn–Phong + Fresnel de Schlick, *Normal Mapping* `TBN` (Gram–Schmidt), sombras `PCF 3×3` y atenuación óptica Beer–Lambert.
- `shadow_depth.vert` / `shadow_depth.frag` — Pase de profundidad solar `2048×2048`.
- `hazard_fx.vert` / `hazard_fx.frag` — Fuego procedural `FBM` y penachos volumétricos de humo.
- `debug_lines.vert` / `debug_lines.frag` — Visualización 3D de grafo `A*`, nodos `BVH`, rayos inversos, esqueletos y planos de corte.

---

## Compilación Reproducible (Windows x64 · MSYS2 UCRT64 + CMake + Ninja)

### Dependencias en MSYS2 UCRT64
```bash
pacman -S --needed mingw-w64-ucrt-x86_64-toolchain mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja \
  mingw-w64-ucrt-x86_64-glfw mingw-w64-ucrt-x86_64-glew mingw-w64-ucrt-x86_64-glm \
  mingw-w64-ucrt-x86_64-assimp mingw-w64-ucrt-x86_64-openal mingw-w64-ucrt-x86_64-curl \
  mingw-w64-ucrt-x86_64-espeak-ng mingw-w64-ucrt-x86_64-whisper.cpp
```

### Compilar desde cero (`0` warnings con `-O3 -Wall -Wextra`)
```powershell
cd motor_cpp_opengl
$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```
El objetivo `deploy_standalone_runtime` empaqueta automáticamente todas las `.dll` y `espeak-ng-data` junto a `build/gemelo_unt.exe`.

### Modelo de voz y activos 3D (no se versionan en Git por su tamaño)
Descarga `Activos_3D_Gemelo_Digital_UNT.zip` del [release v1.0.0](https://github.com/edissonaq/gemelo-digital-unt/releases/tag/v1.0.0) y descomprímelo en la raíz del repositorio (junto a `motor_cpp_opengl/`). Trae los `.glb` del campus, los avatares y el pupitre, y el modelo local de Whisper `motor_cpp_opengl/models/ggml-base.bin` (148 MB). Sin ese modelo falla el caso 8 de las pruebas (STT acústico). Si solo necesitas el modelo, desde `motor_cpp_opengl/`:
```powershell
New-Item -ItemType Directory -Force models | Out-Null
curl.exe -L -o models/ggml-base.bin https://huggingface.co/ggerganov/whisper.cpp/resolve/main/ggml-base.bin
```
El ejecutable portable del release ya trae el modelo y los activos.

---

## Verificación Automatizada y Experimentos Reproducibles
```powershell
# 1. Suite de pruebas unitarias e integrales: 13/13 suites y 641/641 aserciones (0 fallos, con el modelo y los activos del release)
.\build\gemelo_unt_tests.exe

# 2. Batería experimental completa de los 5 escenarios (Normal, Incendio P1, Sismo, Masiva 20/30 y Escalera P3 bloqueada)
.\build\gemelo_unt.exe --run-experiments logs

# 3. Benchmark reproducible de rendimiento GPU (con VSync y sin VSync: 5, 20 y 30 agentes)
.\build\gemelo_unt.exe --benchmark-render logs

# 4. Ejecución interactiva a pantalla completa
.\EJECUTAR_GEMELO_UNT.bat
```

---

## Configuración Segura de APIs y Modo Offline (Sección 3 y 9.5)
- **Cero secretos en el repositorio:** ninguna llave privada se incluye en el código fuente ni en Git (`.env` está excluido en `.gitignore`).
- Copiar `motor_cpp_opengl/.env.example` a `motor_cpp_opengl/.env` para activar el **Modo Híbrido** (`GEMINI_API_KEY` + `ELEVENLABS_API_KEY`, con límites estrictos `LLM_MAX_COST_USD=0.50` y `LLM_MAX_REQUESTS_PER_SESSION=60`).
- Si no existe `.env` o se configura `OFFLINE_MODE=1` (o si se corta la red en plena demostración), el sistema conmuta en `~2.5 ms` a operación `100 %` local (`Whisper.cpp` + `NLU C++` + `libespeak-ng`) manteniendo `60 FPS`.

---

## Estructura de Activos 3D Requeridos en Tiempo de Ejecución (Entregable 3)
Al clonar únicamente el código fuente, colocar en la raíz del proyecto las tres carpetas del **Entregable 3**:
- `escenarios_finales/campus_conectado/campus_3_pisos.glb` (`89.50 m`, `51,134` triángulos)
- `props_finales/pupitre_universitario/pupitre_universitario.glb` (`3,800` triángulos × `204` instancias)
- `avatares_finales/{Daniel,Omar,Jhordan,Abdias,Eduardo}/*.glb` (`27` huesos, `4` clips, `9` *morph targets*)

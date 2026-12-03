#include "Effects.h"
#include "Config.h"
#include "LedGeometry.h"
#include "Math3D.h"
#include "Model3D.h"
#include "Orientation.h"
#include "Params.h"
#include "Scene3D.h"

// ============================================================================
// ЭФФЕКТЫ 8 и 9 — 3D-СЦЕНА НА ЦИЛИНДРИЧЕСКОЙ МАТРИЦЕ
//
// Эффект 8 «Сцена, привязанная к гравитации»
//   Объект зафиксирован в мировом пространстве: вертикаль сцены всегда
//   по гравитации, поворот лампы в руках не вращает объект. Видна та
//   часть объекта, которая оказалась напротив наблюдателя, — эффект
//   «окна» в неподвижный мир. Наклон лампы меняет ракурс: посмотрев
//   сверху, пользователь видит верх объекта.
//
// Эффект 9 «Сцена, привязанная к корпусу»
//   Объект жёстко связан с корпусом и вращается вместе с ним: лампа —
//   контейнер сцены, а не окно в мир. Никакой стабилизации относительно
//   земли, изображение следует за поворотом корпуса без задержки.
//
// Оба эффекта используют один и тот же рендер, различается только система
// отсчёта, в которой живёт объект:
//
//   эффект 8: система сцены = калибровочная (мировая) система;
//              глаз в ней неподвижен, объект неподвижен;
//   эффект 9: система сцены = система корпуса;
//              глаз перемещается вместе с поворотом корпуса.
//
// Смещение между ними задаётся кватернионом ориентации, который
// рассчитывается по гироскопу с коррекцией наклона по гравитации.
// ============================================================================

// ---------------------------------------------------------------------------
// Чтение параметров эффекта
// ---------------------------------------------------------------------------
static void sceneReadParams(uint8_t eff, SceneOptions& opt,
                            float& distMm, float& eyeHmm) {
  opt.figure  = (uint8_t)constrain(paramsValue(eff, SCENE_P_FIGURE),
                                    0, SCENE_FIGURE_COUNT - 1);
  opt.sizePct = (float)constrain(paramsValue(eff, SCENE_P_SIZE), 5, 100);
  opt.hue     = (uint8_t)paramsRealValue(eff, SCENE_P_COLOR);
  opt.edgeMm  = (float)constrain(paramsValue(eff, SCENE_P_EDGE), 0, 30);
  opt.zoomPct = (float)constrain(paramsValue(eff, SCENE_P_ZOOM), 25, 300);

  distMm = (float)constrain(paramsValue(eff, SCENE_P_DIST), 200, 1200);
  eyeHmm = (float)constrain(paramsValue(eff, SCENE_P_EYEH), -200, 600);
}

// ---------------------------------------------------------------------------
// Подготовка модели с SD-карты
//
// Файл читается один раз на выбранную модель; переключение параметра
// MODEL перечитывает файл (занимает десятки миллисекунд).
// ---------------------------------------------------------------------------
static void scenePrepareModel(uint8_t eff) {
  uint8_t want = (uint8_t)constrain(paramsValue(eff, SCENE_P_MODEL), 0, MODEL_MAX_FILES - 1);

  // Карта могла быть вставлена уже после включения — пробуем смонтировать
  // раз в несколько секунд, но не чаще (монтирование блокирует шину)
  if (!model3dCardReady()) {
    static uint32_t lastTryMs = 0;
    if (millis() - lastTryMs > 5000) {
      lastTryMs = millis();
      model3dInit();
    }
    return;
  }

  if (model3dLoadedIndex() == want) {
    // модель уже загружена — переключаем клип и двигаем анимацию
    uint8_t clip = (uint8_t)constrain(paramsValue(eff, SCENE_P_CLIP), 0,
                                      MODEL_MAX_CLIPS - 1);
    model3dSetClip(clip);
    model3dSetTime((float)millis() * 0.001f);
    return;
  }

  model3dLoad(want);
}

// ---------------------------------------------------------------------------
// Положение наблюдателя в калибровочной системе
//
// Азимут задан столбцом с «прицелом»: во время калибровки пользователь
// поворачивает лампу так, чтобы прицел смотрел в глаза, поэтому именно
// этот столбец указывает на наблюдателя.
//
// У человека два глаза, разнесённые примерно на 63 мм, поэтому считаются
// две точки: левая и правая. Рендер идёт из обеих, и видимой оказывается
// та поверхность, что ближе к поверхности цилиндра.
//
// Направление вправо от наблюдателя: right = forward x up, где forward —
// от наблюдателя к оси лампы.
// ---------------------------------------------------------------------------
static void eyePairInCalFrame(float distMm, float eyeHmm, Vec3& eyeL, Vec3& eyeR) {
  float ang = (float)SCENE_COL_DIR * (float)SCENE_CROSSHAIR_COL *
              (2.0f * PI / (float)MATRIX_WIDTH);
  Vec3 center(sinf(ang) * distMm, eyeHmm, cosf(ang) * distMm);

#if SCENE_BINOCULAR
  Vec3 right(cosf(ang), 0.0f, -sinf(ang));
  float half = SCENE_IPD_MM * 0.5f;
  eyeL = center - right * half;
  eyeR = center + right * half;
#else
  eyeL = center;
  eyeR = center;
#endif
}

// ---------------------------------------------------------------------------
// Эффект 8 — сцена привязана к гравитации
// ---------------------------------------------------------------------------
static void renderEffect_SceneGravity() {
  const uint8_t eff = EFFECT_SCENE_GRAV;

  SceneOptions opt;
  float distMm = 0.0f, eyeHmm = 0.0f;
  sceneReadParams(eff, opt, distMm, eyeHmm);
  if (opt.figure == SCENE_FIG_MODEL) scenePrepareModel(eff);

  // Система сцены = калибровочная (мировая): объект и наблюдатель в ней
  // неподвижны, а корпус лампы поворачивается.
  const Quat bodyToScene = orientationRel();
  Vec3 eyeL, eyeR;
  eyePairInCalFrame(distMm, eyeHmm, eyeL, eyeR);

  scene3dRender(opt, bodyToScene, eyeL, eyeR);
}

// ---------------------------------------------------------------------------
// Эффект 9 — сцена привязана к корпусу
// ---------------------------------------------------------------------------
static void renderEffect_SceneBody() {
  const uint8_t eff = EFFECT_SCENE_BODY;

  SceneOptions opt;
  float distMm = 0.0f, eyeHmm = 0.0f;
  sceneReadParams(eff, opt, distMm, eyeHmm);
  if (opt.figure == SCENE_FIG_MODEL) scenePrepareModel(eff);

  // Система сцены = система корпуса: объект неподвижен в ней,
  // а наблюдатель перемещается при повороте лампы.
  const Quat bodyToScene;                              // тождественный поворот
  Vec3 eyeL, eyeR;
  eyePairInCalFrame(distMm, eyeHmm, eyeL, eyeR);
  const Quat bodyToCal = orientationRel();
  eyeL = bodyToCal.rotateInverse(eyeL);
  eyeR = bodyToCal.rotateInverse(eyeR);

  scene3dRender(opt, bodyToScene, eyeL, eyeR);
}

// ---------------------------------------------------------------------------
// Класс эффекта (режимы 8 и 9)
// ---------------------------------------------------------------------------
void EffectScene3D::init() {
  // Сцена читает модель с SD-карты при каждом кадре, отдельного состояния
  // у эффекта нет.
}

void EffectScene3D::update() {
  // Параметры читаются прямо в render().
}

void EffectScene3D::render() {
  if (mode == EFFECT_SCENE_BODY) {
    renderEffect_SceneBody();
  } else {
    renderEffect_SceneGravity();
  }
}

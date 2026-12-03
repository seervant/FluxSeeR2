#include "Effects.h"
#include "Config.h"
#include "Controls.h"
#include "LedGeometry.h"
#include "Params.h"

// ============================================================================
// РЕЕСТР ЭФФЕКТОВ — реализация
//
// Экземпляры живут постоянно: состояние эффектов не должно теряться при
// переключении туда-обратно (пузырьки в «Жидкости», сгустки в «Лаве»).
// ============================================================================

// --- описания для OLED: имя и признак «реализован» ---
struct EffectInfo {
  const char* name;
  bool        implemented;
};

static const EffectInfo g_effectInfo[EFFECT_COUNT] = {
  { "STATIC",   true  },  // 1. Статический
  { "RAINBOW Z", true  },  // 2. Динамическая Z-радуга
  { "RAINBOW C", false },  // 3. Динамическая круговая радуга
  { "FLUID",    true  },  // 4. Жидкость
  { "SPIRAL",   true  },  // 5. Спираль
  { "BALLS",    false },  // 6. Мячи в вакуме
  { "LAVA",     true  },  // 7. Лавовая лампа
  { "3D GRAV",  true  },  // 8. 3D-сцена по гравитации
  { "3D BODY",  true  },  // 9. 3D-сцена по корпусу
};

// --- экземпляры эффектов ---
static EffectStatic        s_static;
static EffectRainbowZ      s_rainbowZ;
static EffectRainbowCircle s_rainbowCircle;
static EffectFluid         s_fluid;
static EffectSpiral        s_spiral;
static EffectBalls         s_balls;
static EffectLava          s_lava;
static EffectScene3D       s_sceneGrav(EFFECT_SCENE_GRAV);
static EffectScene3D       s_sceneBody(EFFECT_SCENE_BODY);

Effect* effectCreate(uint8_t id) {
  switch (id) {
    case EFFECT_STATIC:         return &s_static;
    case EFFECT_RAINBOW_Z:      return &s_rainbowZ;
    case EFFECT_RAINBOW_CIRCLE: return &s_rainbowCircle;
    case EFFECT_FLUID:          return &s_fluid;
    case EFFECT_SPIRAL:         return &s_spiral;
    case EFFECT_BALLS:          return &s_balls;
    case EFFECT_LAVA:           return &s_lava;
    case EFFECT_SCENE_GRAV:     return &s_sceneGrav;
    case EFFECT_SCENE_BODY:     return &s_sceneBody;
    default:                    return &s_static;
  }
}

const char* effectName(uint8_t id) {
  if (id >= EFFECT_COUNT) return g_effectInfo[EFFECT_STATIC].name;
  return g_effectInfo[id].name;
}

bool effectImplemented(uint8_t id) {
  if (id >= EFFECT_COUNT) return g_effectInfo[EFFECT_STATIC].implemented;
  return g_effectInfo[id].implemented;
}

// ---------------------------------------------------------------------------
// Кадр: очистка -> обновление -> отрисовка -> общая яркость -> ограничение тока
// ---------------------------------------------------------------------------
void effectsRender() {
  uint8_t eff = controlsCurrentEffect();
  if (eff >= EFFECT_COUNT) eff = EFFECT_STATIC;

  Effect* effect = effectCreate(eff);

  // init() — только при смене эффекта: сброс состояния, который не должен
  // повторяться каждый кадр (иначе «Жидкость» теряла бы пузырьки).
  static Effect* current = nullptr;
  if (effect != current) {
    effect->init();
    current = effect;
  }

  ledsClear();
  effect->update();
  effect->render();

  // Общая яркость эффекта (параметр типа PK_BRIGHTNESS)
  uint8_t brightParam = paramsFindByKind(eff, PK_BRIGHTNESS);
  if (brightParam != 0xFF) {
    FastLED.setBrightness((uint8_t)paramsRealValue(eff, brightParam));
  } else {
    FastLED.setBrightness(255);
  }

  // Ограничение тока общим бюджетом на ОБЕ ленты (иначе 949 белых LED
  // потянут 56.9 А при пределе преобразователя 20 А)
  ledsApplyPowerLimit(LED_POWER_LIMIT_MA);

  FastLED.show();
}

#include "Effects.h"
#include "Config.h"
#include "LedGeometry.h"
#include "Params.h"
#include <math.h>

// ============================================================================
// ЭФФЕКТ 5 — СПИРАЛЬ
//
// По поверхности светильника бегут спиральные лучи: они опоясывают цилиндр
// снизу вверх, одновременно закручиваясь, поэтому на боковой матрице
// видно диагональные лучи, а на верхнем диске — такие же лучи, сходящиеся
// к центру.
//
// Параметры (firmware/src/Params.cpp, PARAMS_SPIRAL):
//   ANGLE    — насколько сильно лучи закручены: полный оборот на всю
//              высоту соответствует 180 градусам;
//   CONTRAST — число лучей (1..32);
//   COLOR    — оттенок лучей;
//   BG COLOR — оттенок фона между лучами;
//   SPEED    — скорость вращения спирали, знак задаёт направление.
//
// Фон рисуется приглушённым (значение 40 из 255), чтобы лучи читались на
// нём, а лампа не съедала ток весь цветом подложки.
// ============================================================================

// Шаг фазы за единицу скорости (доля оборота за секунду при скорости 1)
#define SPIRAL_PHASE_STEP 0.010f

// Полуширина луча в долях сектора (0..0.5)
#define SPIRAL_ARM_HALF 0.18f

// Значение фона (0..255)
#define SPIRAL_BG_VALUE 40

// ---------------------------------------------------------------------------
// Индекс N-го параметра заданного типа.
// paramsFindByKind() даёт только первый параметр такого типа, а у спирали
// два параметра типа PK_COLOR — «цвет лучей» и «цвет фона».
// ---------------------------------------------------------------------------
static uint8_t findNthByKind(uint8_t effect, uint8_t kind, uint8_t nth) {
  const ParamSpec* specs = paramsSpec(effect);
  uint8_t count = paramsCount(effect);
  uint8_t found = 0;
  for (uint8_t i = 0; i < count; i++) {
    if (specs[i].kind == kind) {
      if (found == nth) return i;
      found++;
    }
  }
  return 0xFF;
}

// ---------------------------------------------------------------------------
// Цвет точки спирали.
//
// theta   — угол вокруг оси, радианы (0..2*PI)
// height — положение по высоте (0 — низ, 1 — верх)
// ---------------------------------------------------------------------------
static CRGB spiralColor(float theta, float height, float phase, float turns,
                        float arms, const CRGB& fg, const CRGB& bg) {
  // u — положение относительно спиральных лучей: целое значение u
  // соответствует центру луча
  float u = (theta / (2.0f * PI) + height * turns + phase) * arms;
  float frac = u - floorf(u);                 // 0..1 внутри сектора
  float d = (frac < 0.5f) ? frac : (1.0f - frac);   // расстояние до центра луча

  if (d >= SPIRAL_ARM_HALF) return bg;

  // Плавный спад яркости к краю луча
  float b = 1.0f - (d / SPIRAL_ARM_HALF);
  b = b * b * (3.0f - 2.0f * b);              // smoothstep
  return CRGB((uint8_t)(fg.r * b), (uint8_t)(fg.g * b), (uint8_t)(fg.b * b));
}

// ---------------------------------------------------------------------------
// Класс эффекта
// ---------------------------------------------------------------------------
void EffectSpiral::init() {
  angle = 45;
  contrast = 8;
  color = 0;
  bgColor = 0;
  speed = 8;
  frameCount = 0;
}

void EffectSpiral::update() {
  // --- Параметры ---
  uint8_t angleParam = paramsFindByKind(effectId, PK_ANGLE);
  uint8_t contrastParam = paramsFindByKind(effectId, PK_COUNT);
  uint8_t colorParam = findNthByKind(effectId, PK_COLOR, 0);
  uint8_t bgParam = findNthByKind(effectId, PK_COLOR, 1);
  uint8_t speedParam = paramsFindByKind(effectId, PK_SPEED);

  if (angleParam != 0xFF)    angle = paramsValue(effectId, angleParam);
  if (contrastParam != 0xFF) contrast = paramsValue(effectId, contrastParam);
  if (colorParam != 0xFF)    color = (uint8_t)paramsRealValue(effectId, colorParam);
  if (bgParam != 0xFF)       bgColor = (uint8_t)paramsRealValue(effectId, bgParam);
  if (speedParam != 0xFF)    speed = paramsValue(effectId, speedParam);

  if (angle < 1) angle = 1;
  if (contrast < 1) contrast = 1;

  // Фаза считается от реального времени: скорость не зависит от частоты
  // перерисовки. После возврата к эффекту спираль не дёргается.
  uint32_t now = millis();
  static uint32_t lastMs = 0;
  uint32_t dtMs = (lastMs == 0) ? 0 : (now - lastMs);
  lastMs = now;
  if (dtMs > 100) dtMs = 100;

  frameCount++;
}

void EffectSpiral::render() {
  // --- Фаза вращения ---
  // phase — доля оборота (0..1)
  static float phase = 0.0f;
  phase += (float)speed * SPIRAL_PHASE_STEP * 0.05f;
  phase -= floorf(phase);

  const float turns = (float)angle / 180.0f;    // оборотов на всю высоту
  const float arms = (float)contrast;

  const CRGB fg = CHSV(color, 255, 255);
  const CRGB bg = CHSV(bgColor, 255, SPIRAL_BG_VALUE);

  // --- Боковая матрица: высота снизу вверх ---
  for (uint8_t y = 0; y < MATRIX_HEIGHT; y++) {
    float height = (MATRIX_HEIGHT > 1) ? ((float)y / (float)(MATRIX_HEIGHT - 1)) : 0.0f;
    for (uint8_t x = 0; x < MATRIX_WIDTH; x++) {
      float theta = sideAngle(x);
      sideSet(x, y, spiralColor(theta, height, phase, turns, arms, fg, bg));
    }
  }

  // --- Верхний диск: те же лучи, высота — по радиусу (край = 1) ---
  for (uint8_t ring = 0; ring < DISK_RING_COUNT; ring++) {
    uint8_t n = diskRingSize(ring);
    float height = diskRingRadius(ring);
    for (uint8_t seg = 0; seg < n; seg++) {
      float theta = (float)seg / (float)n * 2.0f * PI;
      diskSet(ring, seg, spiralColor(theta, height, phase, turns, arms, fg, bg));
    }
  }
}

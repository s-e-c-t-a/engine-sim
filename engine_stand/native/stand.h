#ifndef ENGINE_SIM_STAND_H
#define ENGINE_SIM_STAND_H

#include <stdint.h>

#if defined(_WIN32)
#define STAND_EXPORT __declspec(dllexport)
#else
#define STAND_EXPORT __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EngineStand EngineStand;

enum { STAND_ABI_VERSION = 2, STAND_STEP_US = 100, STAND_AUDIO_HZ = 44100 };

typedef struct EngineStandState {
    double phase_degrees;
    double rpm;
    double manifold_kpa;
    double piston_mm[4];  // measured wrist-pin height above the crank axis
    double cylinder_kpa[4];
    double fuel_mg;       // injected, not necessarily burned
} EngineStandState;

STAND_EXPORT int engine_stand_abi(void);
STAND_EXPORT int engine_stand_step_us(void);
STAND_EXPORT EngineStand *engine_stand_create(double initial_phase_degrees);
STAND_EXPORT void engine_stand_destroy(EngineStand *stand);
STAND_EXPORT void engine_stand_read_state(EngineStand *stand, EngineStandState *state);
STAND_EXPORT void engine_stand_set_throttle(EngineStand *stand, double opening);
// Lambda at spark request (negative if unavailable) and crank inertia times acceleration.
STAND_EXPORT double engine_stand_read_combustion(EngineStand *stand, double lambda[4]);
// Advance exactly one virtual step. Result: mask of lit cylinders, or <0 on error.
STAND_EXPORT int engine_stand_step(EngineStand *stand, uint8_t coils, uint8_t injectors,
    int starter, int ignition_on, double load_nm);
// Drain the exhaust synthesizer synchronously, with no background audio clock.
STAND_EXPORT int engine_stand_read_audio(EngineStand *stand, int16_t *samples, int capacity);

#ifdef __cplusplus
}
#endif

#endif

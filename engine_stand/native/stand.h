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

enum { STAND_ABI_VERSION = 3, STAND_STEP_US = 100, STAND_AUDIO_HZ = 44100 };

typedef struct EngineStandState {
    double phase_degrees;
    double rpm;
    double manifold_kpa;
    double piston_mm[4];  // measured wrist-pin height above the crank axis
    double cylinder_kpa[4];
    double fuel_mg;       // injected, not necessarily burned
    double manifold_kelvin; // gas temperature at the plenum IAT sensor location
} EngineStandState;

STAND_EXPORT int engine_stand_abi(void);
STAND_EXPORT int engine_stand_step_us(void);
STAND_EXPORT EngineStand *engine_stand_create(double initial_phase_degrees);
STAND_EXPORT void engine_stand_destroy(EngineStand *stand);
STAND_EXPORT void engine_stand_read_state(EngineStand *stand, EngineStandState *state);
STAND_EXPORT void engine_stand_set_throttle(EngineStand *stand, double opening);
STAND_EXPORT int engine_stand_set_idle_bypass(EngineStand *stand, double opening);
STAND_EXPORT int engine_stand_set_intake_temperature(EngineStand *stand, double kelvin);
// Lambda at spark request (negative if unavailable) and crank inertia times acceleration.
STAND_EXPORT double engine_stand_read_combustion(EngineStand *stand, double lambda[4]);
// Reaction torque applied by the dynamometer in the last step, in N·m.
STAND_EXPORT double engine_stand_read_brake_torque(EngineStand *stand);
// Lambda inferred from mixed collector gas. Negative means unavailable; +inf is fuel-free air.
STAND_EXPORT double engine_stand_read_collector_lambda(EngineStand *stand);
// Compression spark at the start of the last step. Negative values mean no sample.
typedef struct EngineStandCharge {
    double air_equivalent_mg; // from unreacted oxygen, includes oxygen in residual gas
    double cylinder_fuel_mg;  // unreacted fuel present in the cylinder
    double injected_fuel_mg;  // delivered to the port since the previous compression spark
} EngineStandCharge;
STAND_EXPORT void engine_stand_read_charge(EngineStand *stand, EngineStandCharge charge[4]);
// Last sample with the intake valve open, published on closure.
// volume_cc == 0 until the first closure. Air-equivalent masses derive from oxygen.
typedef struct EngineStandIntakeClosure {
    double phase_degrees;
    double plenum_kpa;
    double plenum_kelvin;
    double runner_kpa;
    double runner_kelvin;
    double cylinder_kpa;
    double cylinder_kelvin;
    double volume_cc;
    double air_equivalent_mg;
    double before_open_mg;
    double intake_net_mg;
} EngineStandIntakeClosure;
STAND_EXPORT void engine_stand_read_intake_closure(EngineStand *stand,
    EngineStandIntakeClosure closure[4]);
// Advance exactly one virtual step. Result: mask of lit cylinders, or <0 on error.
STAND_EXPORT int engine_stand_step(EngineStand *stand, uint8_t coils, uint8_t injectors,
    int starter, int ignition_on, double load_nm);
typedef struct EngineStandPins {
    uint32_t tick;
    uint8_t coils;
    uint8_t injectors;
} EngineStandPins;
// Integrate one physics interval. Pin changes are sorted offsets on the ECU
// clock. The first entry supplies the levels at offset zero.
STAND_EXPORT int engine_stand_timed_step(EngineStand *stand, const EngineStandPins *events,
    uint32_t count, uint32_t clock_hz, int starter, int ignition_on, double load_nm);
STAND_EXPORT double engine_stand_signed_rpm(EngineStand *stand);
// Drain the exhaust synthesizer synchronously, with no background audio clock.
STAND_EXPORT int engine_stand_read_audio(EngineStand *stand, int16_t *samples, int capacity);

#ifdef __cplusplus
}
#endif

#endif

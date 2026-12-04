#include "stand.h"

#include "direct_throttle_linkage.h"
#include "piston_engine_simulator.h"
#include "standard_valvetrain.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>

namespace {
constexpr int cylinders = 4;
constexpr std::array<double, cylinders> compressionTdc{0.0, 540.0, 180.0, 360.0};
constexpr int minDwellUs = 500;
constexpr int maxDwellUs = 5000;
constexpr uint32_t usPerSecond = 1000000;
constexpr double injectorKgPerSecond = 3.2 * units::g / units::sec;
constexpr double stepSeconds = STAND_STEP_US * 1.0e-6;
constexpr GasSystem::Mix freshAir{0, 0.79, 0.21};
constexpr double airMolarMass = (0.79 * 28 + 0.21 * 32) * units::g;
constexpr double milligram = units::g / 1000;

double airEquivalentMg(double oxygenMoles) {
    return oxygenMoles / freshAir.p_o2 * airMolarMass / milligram;
}

double phase(Engine &engine) {
    return engine.getOutputCrankshaft()->getCycleAngle() / units::deg;
}
} // namespace

// Synthetic I4 for MTR1 profile 1: representative geometry, not a 21126
// calibration and not loaded from a local .mr script.
struct EngineStand {
    Engine engine;
    Vehicle vehicle;
    Transmission transmission;
    PistonEngineSimulator simulation;
    Function lobe, valveFlow, turbulence, flameSpeed;
    Camshaft intakeCam, exhaustCam;
    StandardValvetrain valvetrain;
    std::array<int, cylinders> dwellTicks{};
    uint32_t clockHz = 0;
    std::array<double, cylinders> sparkLambda{};
    std::array<EngineStandCharge, cylinders> sparkCharge{};
    std::array<double, cylinders> injectedSinceSparkMg{};
    std::array<bool, cylinders> hasPreviousCompressionSpark{};
    std::array<EngineStandIntakeClosure, cylinders> openIntake{};
    std::array<EngineStandIntakeClosure, cylinders> intakeClosure{};
    std::array<bool, cylinders> intakeWasOpen{};
    double crankNetNm = 0;
    bool initialized = false;

    ~EngineStand() {
        simulation.releaseSimulation();
        if (initialized) engine.destroy();
        intakeCam.destroy();
        exhaustCam.destroy();
        lobe.destroy();
        valveFlow.destroy();
        turbulence.destroy();
        flameSpeed.destroy();
    }

    void initialize(double initialPhase) {
        Engine::Parameters p{};
        p.name = "test-i4-60-2 (engine-sim)";
        p.cylinderBanks = p.crankshaftCount = p.exhaustSystemCount = p.intakeCount = 1;
        p.cylinderCount = cylinders;
        p.starterTorque = 60.0 * units::Nm;
        p.starterSpeed = units::rpm(350);
        p.initialSimulationFrequency = 1.0e6 / STAND_STEP_US;
        auto throttle = std::make_unique<DirectThrottleLinkage>();
        throttle->initialize({1.0});
        p.throttle = throttle.get();
        engine.initialize(p);
        throttle.release(); // Engine owns the throttle.
        initialized = true;
        engine.setSpeedControl(0.018);

        Crankshaft *shaft = engine.getOutputCrankshaft();
        Crankshaft::Parameters crank{};
        crank.mass = 12.0;
        crank.flywheelMass = 8.0;
        crank.momentOfInertia = 0.23;
        crank.crankThrow = 37.8 * units::mm;
        crank.tdc = 90 * units::deg;
        crank.frictionTorque = 5 * units::Nm;
        crank.rodJournals = cylinders;
        shaft->initialize(crank);

        auto *bank = engine.getCylinderBank(0);
        CylinderBank::Parameters bankParams{};
        bankParams.crankshaft = shaft;
        bankParams.bore = 82 * units::mm;
        bankParams.deckHeight = 198 * units::mm;
        bankParams.cylinderCount = cylinders;
        bank->initialize(bankParams);

        auto *intake = engine.getIntake(0);
        Intake::Parameters inlet{};
        inlet.volume = 1.5 * units::L;
        inlet.CrossSectionArea = 35 * units::cm2;
        inlet.InputFlowK = GasSystem::k_carb(100);
        inlet.RunnerFlowRate = GasSystem::k_carb(150);
        inlet.IdleThrottlePlatePosition = 0.995;
        intake->initialize(inlet);
        intake->m_system.changeMix(freshAir);

        auto *exhaust = engine.getExhaustSystem(0);
        ExhaustSystem::Parameters outlet{};
        outlet.length = 1.0 * units::m;
        outlet.collectorCrossSectionArea = 50 * units::cm2;
        outlet.outletFlowRate = GasSystem::k_carb(700);
        outlet.primaryTubeLength = 0.35 * units::m;
        outlet.primaryFlowRate = GasSystem::k_carb(150);
        outlet.velocityDecay = 0.9;
        outlet.audioVolume = 1.0;
        exhaust->initialize(outlet);

        constexpr int halfLobe = 53; // in camshaft degrees
        constexpr double lift = 9 * units::mm;
        lobe.initialize(2 * halfLobe + 1, units::deg);
        for (int d = -halfLobe; d <= halfLobe; ++d) {
            lobe.addSample(d * units::deg, lift * (1 + std::cos(constants::pi * d / halfLobe)) * 0.5);
        }
        valveFlow.initialize(2, lift);
        valveFlow.addSample(0, 0);
        valveFlow.addSample(lift, GasSystem::k_28inH2O(160));
        Camshaft::Parameters cam{};
        cam.lobes = cylinders;
        cam.crankshaft = shaft;
        cam.lobeProfile = &lobe;
        intakeCam.initialize(cam);
        exhaustCam.initialize(cam);
        valvetrain.initialize({&intakeCam, &exhaustCam});

        auto *head = engine.getHead(0);
        CylinderHead::Parameters h{};
        h.Bank = bank;
        h.IntakePortFlow = h.ExhaustPortFlow = &valveFlow;
        h.Valvetrain = &valvetrain;
        h.CombustionChamberVolume = 40 * units::cc;
        h.IntakeRunnerVolume = 70 * units::cc;
        h.ExhaustRunnerVolume = 60 * units::cc;
        h.IntakeRunnerCrossSectionArea = 8 * units::cm2;
        h.ExhaustRunnerCrossSectionArea = 8 * units::cm2;
        head->initialize(h);
        head->setAllIntakes(intake);
        head->setAllExhaustSystems(exhaust);
        head->setAllHeaderPrimaryLengths(0.20 * units::m);

        turbulence.initialize(2, 30);
        turbulence.addSample(0, 0);
        turbulence.addSample(30, 15);
        flameSpeed.initialize(10, 5);
        flameSpeed.addSample(0, 3);
        for (int x = 5; x <= 45; x += 5) flameSpeed.addSample(x, 1.5 * x);
        Fuel::Parameters fuel{};
        fuel.molecularMass = 114.23 * units::g;
        fuel.burningEfficiencyRandomness = 0;
        fuel.turbulenceToFlameSpeedRatio = &flameSpeed;
        engine.getFuel()->initialize(fuel);

        CombustionChamber::Parameters chamber{};
        chamber.Head = head;
        chamber.Fuel = engine.getFuel();
        chamber.CrankcasePressure = chamber.StartingPressure = units::atm;
        chamber.StartingTemperature = units::celcius(25.0);
        chamber.MeanPistonSpeedToTurbulence = &turbulence;
        for (int i = 0; i < cylinders; ++i) {
            shaft->setRodJournalAngle(i, std::fmod(compressionTdc[i], 360.0) * units::deg);
            intakeCam.setLobeCenterline(i, (compressionTdc[i] + 460) * units::deg);
            exhaustCam.setLobeCenterline(i, (compressionTdc[i] + 267) * units::deg);
            auto *piston = engine.getPiston(i);
            auto *rod = engine.getConnectingRod(i);

            ConnectingRod::Parameters r{};
            r.crankshaft = shaft;
            r.piston = piston;
            r.journal = i;
            r.length = 133.3 * units::mm;
            r.mass = 0.414 * units::kg;
            r.momentOfInertia = 0.0016;
            rod->initialize(r);

            Piston::Parameters pp{};
            pp.Rod = rod;
            pp.Bank = bank;
            pp.CylinderIndex = i;
            pp.BlowbyFlowCoefficient = GasSystem::k_28inH2O(0.1);
            pp.CompressionHeight = 26.7 * units::mm;
            pp.mass = 0.244 * units::kg;
            piston->initialize(pp);
            chamber.Piston = piston;
            engine.getChamber(i)->initialize(chamber);
            engine.getChamber(i)->m_intakeRunnerAndManifold.changeMix(freshAir);
        }

        // Neutral transmission. The requested shaft load is applied by the dyno.
        vehicle.initialize({1000.0, 0.0, 1.0, 4.0, 0.29, 0.0});
        simulation.setSimulationFrequency(1000000 / STAND_STEP_US);
        simulation.setExternalCombustion(true);
        simulation.initialize({});
        simulation.loadSimulation(&engine, &vehicle, &transmission, shaft->getTdc() - initialPhase * units::deg);

        auto params = simulation.synthesizer().getAudioParameters();
        params.volume = 0.35f;
        params.levelerTarget = 16000.0f;
        params.convolution = params.inputSampleNoise = params.airNoise = 0;
        simulation.synthesizer().setAudioParameters(params);
    }
};

int engine_stand_abi(void) { return STAND_ABI_VERSION; }
int engine_stand_step_us(void) { return STAND_STEP_US; }

EngineStand *engine_stand_create(double initialPhase) {
    if (!std::isfinite(initialPhase) || initialPhase < 0 || initialPhase >= 720) return nullptr;
    try {
        auto stand = std::make_unique<EngineStand>();
        stand->initialize(initialPhase);
        return stand.release();
    }
    catch (...) {
        return nullptr;
    }
}

void engine_stand_destroy(EngineStand *stand) {
    delete stand;
}

void engine_stand_read_state(EngineStand *stand, EngineStandState *state) {
    Engine &engine = stand->engine;
    state->phase_degrees = phase(engine);
    state->rpm = engine.getRpm();
    state->manifold_kpa = engine.getManifoldPressure() / units::kPa;
    state->fuel_mg = engine.getTotalFuelMassConsumed() / (units::g / 1000);
    state->manifold_kelvin = engine.getIntake(0)->m_system.temperature();
    for (int i = 0; i < cylinders; ++i) {
        state->piston_mm[i] = engine.getPiston(i)->relativeY() / units::mm;
        state->cylinder_kpa[i] = engine.getChamber(i)->m_system.pressure() / units::kPa;
    }
}

void engine_stand_set_throttle(EngineStand *stand, double opening) {
    stand->engine.setSpeedControl(opening);
}

int engine_stand_set_idle_bypass(EngineStand *stand, double opening) {
    if (stand == nullptr || !std::isfinite(opening) || opening < 0 || opening > 1) return -1;
    // Test-i4 bypass capacity at full opening, at the carburetor flow rating pressure.
    stand->engine.getIntake(0)->setIdleFlowK(opening * GasSystem::k_carb(4));
    return 0;
}

int engine_stand_set_intake_temperature(EngineStand *stand, double kelvin) {
    if (stand == nullptr || !std::isfinite(kelvin) || kelvin < 150 || kelvin > 500) return -1;
    stand->engine.getIntake(0)->setAirTemperature(kelvin);
    return 0;
}

double engine_stand_read_combustion(EngineStand *stand, double lambda[4]) {
    std::copy(stand->sparkLambda.begin(), stand->sparkLambda.end(), lambda);
    return stand->crankNetNm;
}

double engine_stand_read_brake_torque(EngineStand *stand) {
    const auto &brake = stand->simulation.m_dyno;
    return brake.m_enabled ? brake.getTorque() / units::Nm : 0;
}

double engine_stand_read_collector_lambda(EngineStand *stand) {
    const auto mix = stand->engine.getExhaustSystem(0)->getSystem()->mix();
    const double oxygen = mix.p_o2 + mix.reactedOxygen;
    const double fuel = mix.p_fuel + mix.reactedFuel;
    // The collector initially contains inert fill gas. Wait until it carries a sample.
    constexpr double minFraction = 1e-9;
    if (fuel > minFraction) {
        return oxygen / (fuel * stand->engine.getFuel()->getMolecularAfr());
    }
    return oxygen > minFraction ? std::numeric_limits<double>::infinity() : -1;
}

void engine_stand_read_charge(EngineStand *stand, EngineStandCharge charge[4]) {
    std::copy(stand->sparkCharge.begin(), stand->sparkCharge.end(), charge);
}

void engine_stand_read_intake_closure(EngineStand *stand, EngineStandIntakeClosure closure[4]) {
    std::copy(stand->intakeClosure.begin(), stand->intakeClosure.end(), closure);
}

static int advanceFrame(EngineStand *stand, const EngineStandPins *events, uint32_t count,
                        int starter, int ignitionOn, double loadNm, uint32_t clockHz, bool sampled) {
    if (stand == nullptr || (starter != 0 && starter != 1) ||
        (ignitionOn != 0 && ignitionOn != 1) || !std::isfinite(loadNm) || loadNm < 0 ||
        (stand->clockHz != 0 && stand->clockHz != clockHz)) return -1;

    stand->clockHz = clockHz;
    const int ticksPerUs = static_cast<int>(clockHz / usPerSecond);
    const uint32_t frameTicks = STAND_STEP_US * ticksPerUs;
    const double before = phase(stand->engine);
    auto *crank = stand->engine.getOutputCrankshaft();
    const double rpmBefore = stand->engine.getRpm();
    stand->sparkLambda.fill(-1);
    stand->sparkCharge.fill({-1, -1, -1});
    const double fuelMolarMass = stand->engine.getFuel()->getMolecularMass();
    std::array<double, cylinders> oxygenBeforeStep{};
    for (int i = 0; i < cylinders; ++i) {
        oxygenBeforeStep[i] = stand->engine.getChamber(i)->m_system.n_o2();
    }

    auto &sim = stand->simulation;
    int lit = 0;
    const auto applyPins = [&](const EngineStandPins &pins, int ticks, double angle) {
        const double dt = sampled ? stepSeconds : static_cast<double>(ticks) / clockHz;
        for (int i = 0; i < cylinders; ++i) {
            const int bit = 1 << i;
            const auto &gas = stand->engine.getChamber(i)->m_system;
            bool spark = false;
            int &age = stand->dwellTicks[i];
            if (!ignitionOn) {
                age = 0; // Cutting ignition cancels dwell.
            }
            else if (pins.coils & bit) {
                age = std::min(maxDwellUs * ticksPerUs + 1, age + ticks);
            }
            else {
                spark = age >= minDwellUs * ticksPerUs && age <= maxDwellUs * ticksPerUs;
                age = 0;
            }
            if (spark) {
                const auto &mix = gas.mix();
                if (mix.p_fuel > 0) {
                    stand->sparkLambda[i] = mix.p_o2 / (mix.p_fuel * stand->engine.getFuel()->getMolecularAfr());
                }
                if (std::abs(std::remainder(angle - compressionTdc[i], 720.0)) < 90.0) {
                    stand->sparkCharge[i] = {
                        airEquivalentMg(gas.n_o2()),
                        gas.n_fuel() * fuelMolarMass / milligram,
                        stand->hasPreviousCompressionSpark[i] ? stand->injectedSinceSparkMg[i] : -1,
                    };
                    stand->injectedSinceSparkMg[i] = 0;
                    stand->hasPreviousCompressionSpark[i] = true;
                }
            }
            const double dose = ignitionOn && (pins.injectors & bit)
                ? (injectorKgPerSecond * dt) / fuelMolarMass
                : 0.0;
            stand->injectedSinceSparkMg[i] += dose * fuelMolarMass / milligram;
            if (sim.applyExternalCombustion(i, spark, dose)) lit |= bit;
        }
    };

    if (sampled) {
        applyPins(events[0], static_cast<int>(frameTicks), before);
    }
    else {
        sim.setFluidAdvance([&] {
            const double displacement = std::remainder(phase(stand->engine) - before, 720.0);
            const uint32_t fluidSteps = sim.getFluidSimulationSteps();
            uint32_t begin = 0;
            uint32_t event = 0;
            for (uint32_t substep = 1; substep <= fluidSteps; ++substep) {
                const uint32_t limit = frameTicks * substep / fluidSteps;
                while (begin < limit) {
                    if (event + 1 < count && events[event + 1].tick == begin) ++event;
                    const uint32_t end = event + 1 < count
                        ? std::min(limit, events[event + 1].tick) : limit;
                    const int length = static_cast<int>(end - begin);
                    applyPins(events[event], length, before + displacement * begin / frameTicks);
                    sim.advanceFluid(static_cast<double>(length) / clockHz);
                    begin = end;
                }
            }
        });
    }

    sim.m_starterMotor.m_enabled = starter != 0;
    sim.m_dyno.m_enabled = loadNm > 0;
    sim.m_dyno.m_maxTorque = loadNm * units::Nm;
    sim.startFixedFrame(1);
    sim.simulateStep();
    sim.setFluidAdvance({});
    stand->crankNetNm = crank->getMomentOfInertia() *
        units::rpm(stand->engine.getRpm() - rpmBefore) / stepSeconds;
    sim.endFrame();

    const double after = phase(stand->engine);
    const auto &plenum = stand->engine.getIntake(0)->m_system;
    for (int i = 0; i < cylinders; ++i) {
        const auto *chamber = stand->engine.getChamber(i);
        const bool open = chamber->getCylinderHead()->intakeValveLift(i) > 0;
        const bool wasOpen = stand->intakeWasOpen[i];
        auto &sample = stand->openIntake[i];
        if (open) {
            const auto &runner = chamber->m_intakeRunnerAndManifold;
            const auto &gas = chamber->m_system;
            const double beforeOpenMg = wasOpen ? sample.before_open_mg
                : airEquivalentMg(oxygenBeforeStep[i]);
            const double priorFlowMg = wasOpen ? sample.intake_net_mg : 0;
            sample = {after, plenum.pressure() / units::kPa, plenum.temperature(),
                runner.pressure() / units::kPa, runner.temperature(),
                gas.pressure() / units::kPa, gas.temperature(), gas.volume() / units::cc,
                airEquivalentMg(gas.n_o2()), beforeOpenMg,
                priorFlowMg + airEquivalentMg(chamber->getLastTimestepIntakeOxygen())};
        }
        else if (wasOpen) {
            stand->intakeClosure[i] = sample;
        }
        stand->intakeWasOpen[i] = open;
    }
    if (!std::isfinite(after) || !std::isfinite(stand->engine.getRpm()) ||
        (sampled && std::abs(std::remainder(after - before, 720.0)) >= 3.0)) {
        return -2; // The 100 us CKP sample must not skip a half-tooth.
    }
    return lit;
}

int engine_stand_step(EngineStand *stand, uint8_t coils, uint8_t injectors,
                      int starter, int ignitionOn, double loadNm) {
    if ((coils | injectors) > 15) return -1;
    const uint32_t clockHz = stand != nullptr && stand->clockHz != 0 ? stand->clockHz : usPerSecond;
    const EngineStandPins state{0, coils, injectors};
    return advanceFrame(stand, &state, 1, starter, ignitionOn, loadNm, clockHz, true);
}

int engine_stand_timed_step(EngineStand *stand, const EngineStandPins *events, uint32_t count,
                            uint32_t clockHz, int starter, int ignitionOn, double loadNm) {
    if (clockHz < usPerSecond || clockHz % usPerSecond != 0 ||
        events == nullptr || count == 0 || events[0].tick != 0) return -1;
    const uint32_t frameTicks = STAND_STEP_US * (clockHz / usPerSecond);
    for (uint32_t i = 0; i < count; ++i) {
        if ((events[i].coils | events[i].injectors) > 15 || events[i].tick >= frameTicks ||
            (i > 0 && events[i].tick <= events[i - 1].tick)) return -1;
    }
    return advanceFrame(stand, events, count, starter, ignitionOn, loadNm, clockHz, false);
}

double engine_stand_signed_rpm(EngineStand *stand) {
    const auto &engine = stand->engine;
    return engine.isSpinningCw() ? engine.getRpm() : -engine.getRpm();
}

int engine_stand_read_audio(EngineStand *stand, int16_t *samples, int capacity) {
    return stand->simulation.synthesizer().renderOffline(capacity, samples);
}

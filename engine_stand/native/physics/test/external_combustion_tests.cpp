#include <gtest/gtest.h>

#include "../include/gas_system.h"
#include "../include/intake.h"
#include "../include/synthesizer.h"

#include <algorithm>
#include <array>
#include <cmath>

TEST(ExternalCombustionTests, PortInjectionAddsFuelWithoutReplacingAir) {
    GasSystem runner;
    runner.initialize(units::atm, 0.1 * units::L, units::celcius(25), {0.0, 0.79, 0.21});
    const double oxygen = runner.n_o2(), inert = runner.n_inert();
    const double dose = 1e-5 * units::mol;
    runner.injectFuel(dose);
    EXPECT_NEAR(runner.n_o2(), oxygen, 1e-12);
    EXPECT_NEAR(runner.n_inert(), inert, 1e-12);
    EXPECT_NEAR(runner.n_fuel(), dose, 1e-12);
    EXPECT_NEAR(runner.temperature(), units::celcius(25), 1e-9);
    EXPECT_GT(runner.pressure(), units::atm);
}

TEST(ExternalCombustionTests, AirOnlyModeDoesNotUseLegacyPremix) {
    Intake::Parameters p{};
    p.volume = units::L;
    p.CrossSectionArea = 20 * units::cm2;
    p.InputFlowK = GasSystem::k_carb(100);
    p.IdleFlowK = GasSystem::k_carb(10);
    Intake external, legacy;
    external.initialize(p);
    legacy.initialize(p);
    external.m_system.changePressure(-0.2 * units::atm);
    legacy.m_system.changePressure(-0.2 * units::atm);
    external.process(0.0001, false);
    legacy.process(0.0001);
    EXPECT_GT(external.m_system.n_o2(), 0.0);
    EXPECT_EQ(external.m_system.n_fuel(), 0.0);
    EXPECT_EQ(external.m_totalFuelInjected, 0.0);
    EXPECT_GT(legacy.m_system.n_fuel(), 0.0);
    EXPECT_GT(legacy.m_totalFuelInjected, 0.0);
}

TEST(ExternalCombustionTests, OfflineAudioDrainsOnlyGeneratedSamples) {
    Synthesizer synth;
    Synthesizer::Parameters p;
    p.initialAudioParameters.convolution = 0;
    p.initialAudioParameters.airNoise = 0;
    p.initialAudioParameters.inputSampleNoise = 0;
    synth.initialize(p);
    std::array<int16_t, 512> pcm{};
    EXPECT_EQ(synth.renderOffline(static_cast<int>(pcm.size()), pcm.data()), 0);
    for (int i = 0; i < 100; ++i) {
        const double value = 2000 * std::sin(i * 0.14);
        synth.writeInput(&value);
    }
    const int first = synth.renderOffline(100, pcm.data());
    const int remainder = synth.renderOffline(static_cast<int>(pcm.size()) - first, pcm.data() + first);
    EXPECT_EQ(first, 100);
    EXPECT_NEAR(first + remainder, 441, 1); // interpolation can include t=0
    EXPECT_TRUE(std::any_of(pcm.begin(), pcm.end(), [](int16_t v) { return v != 0; }));
    EXPECT_EQ(synth.renderOffline(static_cast<int>(pcm.size()), pcm.data()), 0);
    synth.destroy();
}

// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "OGSimulation/PCTimeManagement/TimeConfig.h"
#include "OGSimulation/StaticStreamPolicy.h"
#include "OGSimulationJolt/JoltTickWorldHost.h"

#include <cstdint>

TEST_CASE("JoltStaticStream.RingDepth.TheClientRingDepthIsTheShortestEvictDelayThePolicyAccepts", "[JoltTickWorldHost]")
{
    const uint32_t ringDepth = JoltTickWorldHostConfig{}.clientRingDepthTicks;
    const uint32_t window = static_cast<uint32_t>(TimeConfig{}.rollbackWindowHardCap);
    CHECK(ringDepth == 22u);
    CHECK(window == 20u);

    StaticStreamGuardInputs inputs;
    inputs.velocityWriters = { { 20.f, 0.f }, { 0.f, 20.f } };
    inputs.tickSeconds = 1.0 / 60.0;
    inputs.rollbackWindowTicks = window;
    const StaticStreamConfig config = staticStreamConfig(staticStreamGuard(inputs), 90.5096664f, 64.f, ringDepth);
    CHECK(config.evictDelayTicks == ringDepth);
    CHECK(checkStaticStreamConfig(config, ringDepth) == StaticStreamConfigError::None);

    StaticStreamConfig windowOnly = config;
    windowOnly.evictDelayTicks = window;
    CHECK(checkStaticStreamConfig(windowOnly, ringDepth) == StaticStreamConfigError::EvictDelayBelowRingDepth);
    StaticStreamConfig oneShort = config;
    oneShort.evictDelayTicks = ringDepth - 1u;
    CHECK(checkStaticStreamConfig(oneShort, ringDepth) == StaticStreamConfigError::EvictDelayBelowRingDepth);
}

#endif

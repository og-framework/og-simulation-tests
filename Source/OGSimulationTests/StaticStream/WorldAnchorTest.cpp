// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "glm/vec3.hpp"
#include "OGSimulation/WorldAnchor.h"

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

namespace
{
    double ulpOf(float value)
    {
        const float magnitude = std::fabs(value);
        return static_cast<double>(std::nextafter(magnitude, std::numeric_limits<float>::infinity()))
            - static_cast<double>(magnitude);
    }

    std::vector<WorldAnchor> anchors()
    {
        return {
            WorldAnchor{ glm::dvec3(0.0, 0.0, 0.0) },
            WorldAnchor{ glm::dvec3(30000.0, 0.0, 30000.0) },
            WorldAnchor{ glm::dvec3(-100032.0, 5000.0, 64000.0) },
            WorldAnchor{ glm::dvec3(12352.0, -2500.0, -98304.0) },
        };
    }
}

TEST_CASE("WorldAnchor.RoundTrip.WorldToSimToWorldIsWithinOneUlpOfTheSimValue", "[StaticGeometry]")
{
    std::mt19937_64 random(0x27a11c40u);
    uint32_t checked = 0u;
    for (const WorldAnchor& anchor : anchors())
    {
        for (const double reach : { 1.0, 64.0, 4000.0, 100000.0 })
        {
            std::uniform_real_distribution<double> offset(-reach, reach);
            for (int sample = 0; sample < 2000; ++sample)
            {
                const glm::dvec3 world = anchor.world + glm::dvec3(offset(random), offset(random), offset(random));
                const glm::vec3 sim = anchor.toSim(world);
                const glm::dvec3 back = anchor.toWorld(sim);
                for (int axis = 0; axis < 3; ++axis)
                {
                    INFO("anchor " << anchor.world[axis] << " world " << world[axis] << " sim " << sim[axis]);
                    REQUIRE(std::fabs(back[axis] - world[axis]) <= ulpOf(sim[axis]));
                    ++checked;
                }
            }
        }
    }
    CHECK(checked == 4u * 4u * 2000u * 3u);
}

TEST_CASE("WorldAnchor.RoundTrip.SimToWorldToSimIsExact", "[StaticGeometry]")
{
    std::mt19937 random(0x27a11c41u);
    std::uniform_real_distribution<float> offset(-4000.f, 4000.f);
    for (const WorldAnchor& anchor : anchors())
    {
        for (int sample = 0; sample < 2000; ++sample)
        {
            const glm::vec3 sim(offset(random), offset(random), offset(random));
            const glm::vec3 again = anchor.toSim(anchor.toWorld(sim));
            for (int axis = 0; axis < 3; ++axis)
            {
                REQUIRE(std::bit_cast<uint32_t>(again[axis]) == std::bit_cast<uint32_t>(sim[axis]));
            }
        }

        const glm::vec3 positiveZero(0.f);
        const glm::vec3 negativeZero(-0.f);
        const glm::vec3 fromPositive = anchor.toSim(anchor.toWorld(positiveZero));
        const glm::vec3 fromNegative = anchor.toSim(anchor.toWorld(negativeZero));
        for (int axis = 0; axis < 3; ++axis)
        {
            const bool zeroAnchor = anchor.world[axis] == 0.0;
            INFO("anchor " << anchor.world[axis]);
            CHECK(std::bit_cast<uint32_t>(fromPositive[axis]) == 0x00000000u);
            CHECK(std::bit_cast<uint32_t>(negativeZero[axis]) == 0x80000000u);
            CHECK(std::bit_cast<uint32_t>(fromNegative[axis]) == (zeroAnchor ? 0x80000000u : 0x00000000u));
        }
    }
}

TEST_CASE("WorldAnchor.Zero.TheZeroAnchorKeepsTheSignOfEveryZeroBothWays", "[StaticGeometry]")
{
    const WorldAnchor anchor;
    for (const float x : { 0.f, -0.f })
    {
        for (const float y : { 0.f, -0.f })
        {
            for (const float z : { 0.f, -0.f })
            {
                const glm::vec3 sim(x, y, z);
                const glm::dvec3 world = anchor.toWorld(sim);
                const glm::vec3 back = anchor.toSim(world);
                const glm::dvec3 backD = anchor.toSimD(glm::dvec3(sim));
                for (int axis = 0; axis < 3; ++axis)
                {
                    INFO("sim " << x << "," << y << "," << z << " axis " << axis);
                    CHECK(std::signbit(world[axis]) == std::signbit(sim[axis]));
                    CHECK(std::bit_cast<uint32_t>(back[axis]) == std::bit_cast<uint32_t>(sim[axis]));
                    CHECK(std::signbit(backD[axis]) == std::signbit(sim[axis]));
                }
            }
        }
    }
}

TEST_CASE("WorldAnchor.ToWorld.IsTheAnchorPlusTheSimValueAwayFromAnExactZero", "[StaticGeometry]")
{
    std::mt19937 random(0x31a11c40u);
    std::uniform_real_distribution<float> offset(-4000.f, 4000.f);
    uint32_t checked = 0u;
    for (const WorldAnchor& anchor : anchors())
    {
        for (int sample = 0; sample < 2000; ++sample)
        {
            const glm::vec3 sim(offset(random), offset(random), offset(random));
            const glm::dvec3 world = anchor.toWorld(sim);
            for (int axis = 0; axis < 3; ++axis)
            {
                const double sum = anchor.world[axis] + static_cast<double>(sim[axis]);
                INFO("anchor " << anchor.world[axis] << " sim " << sim[axis]);
                REQUIRE(sum != 0.0);
                REQUIRE(std::bit_cast<uint64_t>(world[axis]) == std::bit_cast<uint64_t>(sum));
                ++checked;
            }
        }
    }
    CHECK(checked == 4u * 2000u * 3u);

    const WorldAnchor far{ glm::dvec3(30000.0, -2500.0, 64.0) };
    const glm::dvec3 cancelled = far.toWorld(glm::vec3(-30000.f, 2500.f, -64.f));
    for (int axis = 0; axis < 3; ++axis)
    {
        CHECK(std::bit_cast<uint64_t>(cancelled[axis]) == 0x8000000000000000ull);
    }
}

TEST_CASE("WorldAnchor.ToSimD.IsTheDoubleDifferenceThatToSimNarrowsOnce", "[StaticGeometry]")
{
    std::mt19937_64 random(0x31a11c41u);
    uint32_t checked = 0u;
    for (const WorldAnchor& anchor : anchors())
    {
        std::uniform_real_distribution<double> offset(-100000.0, 100000.0);
        for (int sample = 0; sample < 2000; ++sample)
        {
            const glm::dvec3 world = anchor.world + glm::dvec3(offset(random), offset(random), offset(random));
            const glm::dvec3 simD = anchor.toSimD(world);
            const glm::vec3 sim = anchor.toSim(world);
            for (int axis = 0; axis < 3; ++axis)
            {
                REQUIRE(std::bit_cast<uint64_t>(simD[axis]) == std::bit_cast<uint64_t>(world[axis] - anchor.world[axis]));
                REQUIRE(std::bit_cast<uint32_t>(sim[axis]) == std::bit_cast<uint32_t>(static_cast<float>(simD[axis])));
                ++checked;
            }
        }
    }
    CHECK(checked == 4u * 2000u * 3u);
}

TEST_CASE("WorldAnchor.Y.TheDatumIsSubtractedSoHeightsNearItKeepTheirPrecision", "[StaticGeometry]")
{
    const WorldAnchor anchor{ glm::dvec3(30000.0, 5000.0, 30000.0) };
    const double step = 0x1p-13;
    const glm::dvec3 world(30000.0 + step, 5000.0 + step, 30000.0 - step);
    const glm::vec3 sim = anchor.toSim(world);
    CHECK(sim.x == 0x1p-13f);
    CHECK(sim.y == 0x1p-13f);
    CHECK(sim.z == -0x1p-13f);
    CHECK(static_cast<float>(world.y) == 5000.f);
}

#endif

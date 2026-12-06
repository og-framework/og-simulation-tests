// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "glm/vec3.hpp"
#include "OGSimulation/WorldAnchor.h"
#include "OGSimulation/WorldAnchorRange.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace
{
    using worldAnchorRange::AnchorFault;

    std::vector<worldAnchorRange::RangeCrossing> frameOf(worldAnchorRange::Crossings& range,
        std::initializer_list<worldAnchorRange::CountedBody> bodies)
    {
        const std::vector<worldAnchorRange::CountedBody> list(bodies);
        return range.frame(list);
    }
}

TEST_CASE("WorldAnchorRange.Anchor.AChunkAlignedIntegerAnchorIsAcceptedAndAnythingElseIsRefused", "[StaticGeometry]")
{
    const double chunk = 64.0;
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(0.0), 0.0, 0.0, chunk) == AnchorFault::None);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(29952.0, 0.0, 29952.0), 0.0, 0.0, chunk) == AnchorFault::None);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(30016.0, -493.0, -64.0), 0.0, 0.0, chunk) == AnchorFault::None);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(30000.0, 0.0, 30000.0), 48.0, -16.0, chunk) == AnchorFault::None);

    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(30000.0, 0.0, 30000.0), 0.0, 0.0, chunk) == AnchorFault::NotChunkAligned);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(64.0, 0.0, 65.0), 0.0, 0.0, chunk) == AnchorFault::NotChunkAligned);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(1.0, 0.0, 64.0), 0.0, 0.0, chunk) == AnchorFault::NotChunkAligned);

    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(0.0, 0.5, 0.0), 0.0, 0.0, chunk) == AnchorFault::NotIntegerMetres);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(64.25, 0.0, 0.0), 0.0, 0.0, chunk) == AnchorFault::NotIntegerMetres);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(0.0, 0.0, -0.125), 0.0, 0.0, chunk) == AnchorFault::NotIntegerMetres);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(nan, 0.0, 0.0), 0.0, 0.0, chunk) == AnchorFault::NotIntegerMetres);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(0.0, infinity, 0.0), 0.0, 0.0, chunk) == AnchorFault::NotIntegerMetres);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(16777216.0 + 64.0, 0.0, 0.0), 0.0, 0.0, chunk) == AnchorFault::NotIntegerMetres);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(16777216.0, 0.0, 0.0), 0.0, 0.0, chunk) == AnchorFault::None);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(0.0), -(16777216.0 + 64.0), 0.0, chunk) == AnchorFault::NotChunkAligned);
    CHECK(worldAnchorRange::checkAnchor(glm::dvec3(0.0), -16777216.0, 0.0, chunk) == AnchorFault::None);
}

TEST_CASE("WorldAnchorRange.Distance.ThePointAtTheLimitIsInsideAndOneMetreOutIsBeyond", "[StaticGeometry]")
{
    const double limit = static_cast<double>(worldAnchorRange::kDefaultRangeMetres);
    CHECK(limit == 4000.0);
    for (const glm::vec3& axis : { glm::vec3(1.f, 0.f, 0.f), glm::vec3(0.f, 1.f, 0.f), glm::vec3(0.f, 0.f, -1.f) })
    {
        CHECK(worldAnchorRange::distance(axis * 4000.f) == 4000.0);
        CHECK_FALSE(worldAnchorRange::beyond(axis * 3999.f, limit));
        CHECK_FALSE(worldAnchorRange::beyond(axis * 4000.f, limit));
        CHECK(worldAnchorRange::beyond(axis * 4001.f, limit));
    }
    CHECK(worldAnchorRange::distance(glm::vec3(3.f, 4.f, 12.f)) == 13.0);
    CHECK(worldAnchorRange::distance(glm::vec3(-0.f, 0.f, -0.f)) == 0.0);
}

TEST_CASE("WorldAnchorRange.Start.TheFirstSpawnPointBeyondTheRangeIsFoundInTheSimFrame", "[StaticGeometry]")
{
    const WorldAnchor anchor{ glm::dvec3(29952.0, 0.0, 29952.0) };
    const std::vector<glm::dvec3> near{ anchor.world + glm::dvec3(10.0, 2.0, -10.0), anchor.world + glm::dvec3(-3999.0, 0.0, 0.0) };
    CHECK_FALSE(worldAnchorRange::firstBeyond(anchor, near, 4000.0).has_value());

    const std::vector<glm::dvec3> oneOut{ anchor.world + glm::dvec3(10.0, 2.0, -10.0), anchor.world + glm::dvec3(0.0, 0.0, 4001.0),
        anchor.world + glm::dvec3(0.0, 9000.0, 0.0) };
    const std::optional<std::size_t> first = worldAnchorRange::firstBeyond(anchor, oneOut, 4000.0);
    REQUIRE(first.has_value());
    CHECK(*first == 1u);

    const std::vector<glm::dvec3> originMap{ glm::dvec3(13.0513, 5.2657, -16.7586) };
    CHECK(worldAnchorRange::firstBeyond(anchor, originMap, 4000.0) == std::optional<std::size_t>(0u));
    CHECK_FALSE(worldAnchorRange::firstBeyond(WorldAnchor{}, originMap, 4000.0).has_value());
    CHECK_FALSE(worldAnchorRange::firstBeyond(anchor, std::vector<glm::dvec3>{}, 4000.0).has_value());
}

TEST_CASE("WorldAnchorRange.Running.EachOutwardCrossingIsCountedOnce", "[StaticGeometry]")
{
    worldAnchorRange::Crossings range(30.0);
    CHECK(range.limitMetres() == 30.0);
    CHECK(frameOf(range, { { 1u, glm::vec3(10.f, 0.f, 0.f) }, { 2u, glm::vec3(0.f, 0.f, 29.f) } }).empty());

    const std::vector<worldAnchorRange::RangeCrossing> out = frameOf(range, { { 1u, glm::vec3(31.f, 0.f, 0.f) }, { 2u, glm::vec3(0.f, 0.f, 29.f) } });
    REQUIRE(out.size() == 1u);
    CHECK(out[0].simId == 1u);
    CHECK(out[0].distance == 31.0);

    CHECK(frameOf(range, { { 1u, glm::vec3(40.f, 0.f, 0.f) }, { 2u, glm::vec3(0.f, 0.f, 29.f) } }).empty());
    CHECK(frameOf(range, { { 1u, glm::vec3(20.f, 0.f, 0.f) } }).empty());

    const std::vector<worldAnchorRange::RangeCrossing> again = frameOf(range, { { 1u, glm::vec3(0.f, -31.f, 0.f) }, { 2u, glm::vec3(0.f, 0.f, 32.f) } });
    REQUIRE(again.size() == 2u);
    CHECK(again[0].simId == 1u);
    CHECK(again[1].simId == 2u);
    CHECK(again[1].distance == 32.0);

    CHECK(frameOf(range, {}).empty());
    const std::vector<worldAnchorRange::RangeCrossing> afterAbsence = frameOf(range, { { 2u, glm::vec3(0.f, 0.f, 32.f) } });
    REQUIRE(afterAbsence.size() == 1u);
    CHECK(afterAbsence[0].simId == 2u);
}

#endif

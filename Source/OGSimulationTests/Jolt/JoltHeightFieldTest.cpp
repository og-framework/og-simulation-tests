// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"
#include "JoltWorldTestRig.h"

#include "OGSimulationJolt/JoltStaticWorldBuilder.h"

#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>

#include "glm/gtc/matrix_transform.hpp"
#include "OGSimulation/SimulationFrame.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace joltTestRig;

namespace
{
    constexpr double kTanTwentyDegrees = 0.36397023426620236;
    constexpr int32_t kChunkQuads = 64;
    constexpr uint32_t kChunkSamples = kChunkQuads + 1;

    StaticShapeDescriptor element(StaticShape shape, const glm::mat4& localToWorld, uint64_t stableKey, float friction = 0.7f,
        float restitution = 0.3f)
    {
        StaticShapeDescriptor descriptor;
        descriptor.shape = std::move(shape);
        descriptor.localToWorld = localToWorld;
        descriptor.categories = CollisionCategories{ bit(kWorld) };
        descriptor.blockingCategories = CollisionCategories{ kAllMappedCategories };
        descriptor.friction = friction;
        descriptor.restitution = restitution;
        descriptor.stableKey = stableKey;
        return descriptor;
    }

    glm::mat4 at(const glm::vec3& position)
    {
        return glm::translate(glm::mat4(1.f), position);
    }

    StaticHeightField flatField(uint32_t samplesPerSide, float spacing, float height)
    {
        StaticHeightField field;
        field.samplesPerSide = samplesPerSide;
        field.spacing = spacing;
        field.heights.assign(size_t(samplesPerSide) * samplesPerSide, height);
        return field;
    }

    struct CapturedLog
    {
        std::shared_ptr<std::vector<std::string>> lines = std::make_shared<std::vector<std::string>>();

        JoltWorldLoggerFn logger() const
        {
            return [lines = lines](const char* line) { lines->emplace_back(line); };
        }

        size_t countContaining(const std::string& text) const
        {
            return size_t(std::count_if(lines->begin(), lines->end(), [&text](const std::string& line) { return line.find(text) != std::string::npos; }));
        }

        std::string summary() const
        {
            for (const std::string& line : *lines)
            {
                if (line.rfind("JoltStaticWorldBuilder: built ", 0) == 0)
                {
                    return line;
                }
            }
            return {};
        }
    };

    struct StaticRig
    {
        StaticRig(const StaticWorldDescription& description, JoltStaticWorldBuilderOptions options = {})
        {
            JoltWorldConfig config = brawlerWorldConfig(4);
            config.staticLayers = staticLayerKeysOf(description);
            world = std::make_unique<JoltWorld>(lease.runtime, config, &logJoltProblems);
            builder = std::make_unique<JoltStaticWorldBuilder>(*world, log.logger(), options);
            report = builder->build(description);
        }

        RuntimeLease lease;
        CapturedLog log;
        std::unique_ptr<JoltWorld> world;
        std::unique_ptr<JoltStaticWorldBuilder> builder;
        StaticWorldBuildReport report;
    };

    class StaticClassOnly final : public JPH::ObjectLayerFilter
    {
    public:
        explicit StaticClassOnly(const JoltLayerTable& table) : m_table(table) {}

        bool ShouldCollide(JPH::ObjectLayer layer) const override { return m_table.keyOf(layer).broadPhaseClass == JoltBroadPhaseClass::Static; }

    private:
        const JoltLayerTable& m_table;
    };

    std::optional<double> downRay(const JoltWorld& world, float x, float z, float top = 5.f, float bottom = -1.f)
    {
        const JPH::RRayCast ray{ JPH::RVec3(x, top, z), JPH::Vec3(0.f, bottom - top, 0.f) };
        JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
        world.query().CastRay(ray, JPH::RayCastSettings(), collector, {}, StaticClassOnly(world.layers()));
        if (!collector.HadHit())
        {
            return std::nullopt;
        }
        return double(top) + double(bottom - top) * double(collector.mHit.mFraction);
    }

    std::optional<double> downRay(const JPH::Shape& shape, float x, float z, float top = 5.f, float bottom = -1.f)
    {
        const JPH::RayCast ray{ JPH::Vec3(x, top, z), JPH::Vec3(0.f, bottom - top, 0.f) };
        JPH::RayCastResult hit;
        if (!shape.CastRay(ray, JPH::SubShapeIDCreator(), hit))
        {
            return std::nullopt;
        }
        return double(top) + double(bottom - top) * double(hit.mFraction);
    }

    float jitter(int32_t column, int32_t row)
    {
        uint32_t mixed = uint32_t(column) * 73856093u ^ uint32_t(row) * 19349663u;
        mixed ^= mixed >> 15;
        mixed *= 0x2C1B3C6Du;
        mixed ^= mixed >> 12;
        return (float(mixed % 1001u) / 1000.f - 0.5f) * 0.1f;
    }

    float seamHeight(int32_t column, int32_t row)
    {
        const float t = float(row) / float(kChunkQuads);
        const float edge = 1.f + 0.4f * (2.f * t - 1.f) * (2.f * t - 1.f) * (2.f * t - 1.f) + jitter(column, row);
        if (column == 0)
        {
            return edge;
        }
        const float u = float(column) / float(kChunkQuads);
        if (column < 0)
        {
            return edge + 0.4f * 4.f * u * (1.f + u);
        }
        return edge + 198.f * u * u * (3.f - 2.f * u);
    }

    StaticHeightField seamChunk(int32_t firstColumn)
    {
        StaticHeightField field;
        field.samplesPerSide = kChunkSamples;
        field.spacing = 1.f;
        for (int32_t row = 0; row <= kChunkQuads; ++row)
        {
            for (int32_t column = 0; column <= kChunkQuads; ++column)
            {
                field.heights.push_back(seamHeight(firstColumn + column, row));
            }
        }
        return field;
    }

    JPH::ShapeRefC localField(const StaticHeightField& field, const glm::vec3& offset, uint32_t blockSize, uint32_t bitsPerSample,
        std::optional<JoltHeightBounds> range)
    {
        JPH::HeightFieldShapeSettings settings;
        settings.mOffset = JPH::Vec3(offset.x, offset.y, offset.z);
        settings.mScale = JPH::Vec3(field.spacing, 1.f, field.spacing);
        settings.mSampleCount = field.samplesPerSide;
        settings.mBlockSize = blockSize;
        settings.mBitsPerSample = bitsPerSample;
        if (range.has_value())
        {
            settings.mMinHeightValue = range->minimum - offset.y;
            settings.mMaxHeightValue = range->maximum - offset.y;
        }
        settings.mHeightSamples.assign(field.heights.begin(), field.heights.end());
        JPH::Shape::ShapeResult result = settings.Create();
        REQUIRE(result.IsValid());
        return result.Get();
    }

    struct SeamMeasure
    {
        double maxDifference = 0.0;
        uint32_t rays = 0;
        uint32_t misses = 0;
    };

    template <typename Cast>
    SeamMeasure measureSeam(const Cast& cast)
    {
        SeamMeasure measure;
        constexpr float kInside = 1e-5f;
        for (uint32_t step = 0; step < uint32_t(kChunkQuads) * 20u; ++step)
        {
            const float z = 0.025f + 0.05f * float(step);
            const std::optional<double> west = cast(true, -kInside, z);
            const std::optional<double> east = cast(false, kInside, z);
            ++measure.rays;
            if (!west.has_value() || !east.has_value())
            {
                ++measure.misses;
                continue;
            }
            measure.maxDifference = std::max(measure.maxDifference, std::abs(*west - *east));
        }
        return measure;
    }

    const glm::vec3 kWestOrigin(-float(kChunkQuads), 0.f, 0.f);
    const glm::vec3 kEastOrigin(0.f, 0.f, 0.f);

    StaticWorldDescription seamWorld()
    {
        StaticWorldDescription description;
        description.shapes.push_back(element(seamChunk(-kChunkQuads), at(kWestOrigin), 11));
        description.shapes.push_back(element(seamChunk(0), at(kEastOrigin), 12));
        return description;
    }

    SeamMeasure localSeam(uint32_t bitsPerSample, std::optional<JoltHeightBounds> range, float lift = 0.f)
    {
        const glm::vec3 up(0.f, lift, 0.f);
        const JPH::ShapeRefC west = localField(seamChunk(-kChunkQuads), kWestOrigin + up, 5, bitsPerSample, range);
        const JPH::ShapeRefC east = localField(seamChunk(0), kEastOrigin + up, 5, bitsPerSample, range);
        return measureSeam([&](bool isWest, float x, float z) { return downRay(isWest ? *west : *east, x, z, lift + 5.f, lift - 1.f); });
    }

    struct RestResult
    {
        float finalHeight = 0.f;
        float lowest = 0.f;
        float highest = 0.f;
    };

    RestResult dropCapsule(const StaticWorldDescription& description, const glm::vec3& start, uint32_t ticks)
    {
        StaticRig rig(description);
        JoltWorld& world = *rig.world;
        world.applyBodySlotOccupancy(bodySlotOccupancyOf({ 0 }));
        placeBrawler(world, 0, start.x, start.y, start.z);
        RestResult result{ 0.f, 1e9f, -1e9f };
        for (uint32_t tick = 1; tick <= ticks; ++tick)
        {
            world.applyBodySlotOccupancy(bodySlotOccupancyOf({ 0 }));
            world.step(kDt);
            const float height = joltHeight(world.bodies().GetCenterOfMassPosition(world.slotBodyId(0, kTemplateCapsule)));
            if (tick + 60u > ticks)
            {
                result.lowest = std::min(result.lowest, height);
                result.highest = std::max(result.highest, height);
            }
            result.finalHeight = height;
        }
        return result;
    }
} // namespace

TEST_CASE("JoltHeightField.Survey", "[.][JoltHeightFieldSurvey]")
{
    constexpr float kFloor = 1.25f;
    StaticWorldDescription fieldWorld;
    fieldWorld.shapes.push_back(element(flatField(33, 0.5f, 0.f), at(glm::vec3(-8.f, kFloor, -8.f)), 1));
    StaticWorldDescription boxWorld;
    boxWorld.shapes.push_back(element(StaticBox{ glm::vec3(8.f, 0.5f, 8.f) }, at(glm::vec3(0.f, kFloor - 0.5f, 0.f)), 1));
    for (const uint32_t ticks : { 120u, 240u, 480u })
    {
        const RestResult onField = dropCapsule(fieldWorld, glm::vec3(0.3f, kFloor + 2.f, 0.2f), ticks);
        const RestResult onBox = dropCapsule(boxWorld, glm::vec3(0.3f, kFloor + 2.f, 0.2f), ticks);
        std::printf("[HFSurvey.Rest] ticks=%u field final=%.7f last60=[%.7f, %.7f] box final=%.7f last60=[%.7f, %.7f] expected=%.7f\n",
            ticks, onField.finalHeight, onField.lowest, onField.highest, onBox.finalHeight, onBox.lowest, onBox.highest, kFloor + 0.96f);
    }

    StaticRig rig(seamWorld());
    const SeamMeasure product = measureSeam([&](bool, float x, float z) { return downRay(*rig.world, x, z); });
    const SeamMeasure derived16 = localSeam(16, std::nullopt);
    const SeamMeasure fixed16 = localSeam(16, JoltHeightBounds{ 0.f, 200.f });
    const SeamMeasure derived8 = localSeam(8, std::nullopt);
    const SeamMeasure fixed8 = localSeam(8, JoltHeightBounds{ 0.f, 200.f });
    std::printf("[HFSurvey.Seam] product max=%.6f mm rays=%u misses=%u\n", product.maxDifference * 1e3, product.rays, product.misses);
    std::printf("[HFSurvey.Seam] local16 derived max=%.6f mm fixed max=%.6f mm misses=%u/%u\n", derived16.maxDifference * 1e3,
        fixed16.maxDifference * 1e3, derived16.misses, fixed16.misses);
    std::printf("[HFSurvey.Seam] local8 derived max=%.6f mm fixed max=%.6f mm misses=%u/%u\n", derived8.maxDifference * 1e3,
        fixed8.maxDifference * 1e3, derived8.misses, fixed8.misses);
    const SeamMeasure wide16 = localSeam(16, JoltHeightBounds{ -10000.f, 10000.f });
    std::printf("[HFSurvey.Seam] local16 fixed [-10000, 10000] max=%.6f mm misses=%u\n", wide16.maxDifference * 1e3, wide16.misses);
    std::printf("[HFSurvey.Seam] %s\n", rig.log.summary().c_str());
    for (const float lift : { 0.f, 500.f, 1000.f, 1500.f, 2000.f, 5000.f, 10000.f })
    {
        const SeamMeasure perShape = localSeam(16, std::nullopt, lift);
        const SeamMeasure wideBelow = localSeam(16, JoltHeightBounds{ lift - 10000.f, lift + 10000.f }, lift);
        const SeamMeasure wideAbove = localSeam(16, JoltHeightBounds{ lift, lift + 20000.f }, lift);
        std::printf("[HFSurvey.Lift] lift=%.0f per-shape=%.6f mm [lift-10km, lift+10km]=%.6f mm [lift, lift+20km]=%.6f mm misses=%u/%u/%u\n",
            lift, perShape.maxDifference * 1e3, wideBelow.maxDifference * 1e3, wideAbove.maxDifference * 1e3, perShape.misses,
            wideBelow.misses, wideAbove.misses);
    }
}

TEST_CASE("JoltHeightField.ACapsuleDroppedOnAFlatFieldRestsAtItsHeightPlusItsHalfHeight", "[Jolt][StaticGeometry]")
{
    constexpr float kFloor = 1.25f;
    constexpr float kCapsuleHalfHeight = 0.96f;
    StaticWorldDescription description;
    SECTION("the height carried by the translation")
    {
        description.shapes.push_back(element(flatField(33, 0.5f, 0.f), at(glm::vec3(-8.f, kFloor, -8.f)), 1));
    }
    SECTION("the height carried by the samples")
    {
        description.shapes.push_back(element(flatField(33, 0.5f, 0.75f), at(glm::vec3(-8.f, kFloor - 0.75f, -8.f)), 1));
    }
    const RestResult rest = dropCapsule(description, glm::vec3(0.3f, kFloor + 2.f, 0.2f), 240);
    CHECK(rest.finalHeight == Catch::Approx(kFloor + kCapsuleHalfHeight).margin(0.001f));
    CHECK(rest.lowest == Catch::Approx(kFloor + kCapsuleHalfHeight).margin(0.001f));
    CHECK(rest.highest == Catch::Approx(kFloor + kCapsuleHalfHeight).margin(0.001f));
}

TEST_CASE("JoltHeightField.ADownRayOnATwentyDegreePlaneHitsItsAnalyticHeight", "[Jolt][StaticGeometry]")
{
    constexpr uint32_t kSamples = 33;
    constexpr float kSpacing = 0.5f;
    const glm::vec3 origin(-8.f, 0.5f, -8.f);
    StaticHeightField field;
    field.samplesPerSide = kSamples;
    field.spacing = kSpacing;
    for (uint32_t row = 0; row < kSamples; ++row)
    {
        for (uint32_t column = 0; column < kSamples; ++column)
        {
            field.heights.push_back(float(kTanTwentyDegrees * double(column) * double(kSpacing)));
        }
    }
    StaticWorldDescription description;
    description.shapes.push_back(element(field, at(origin), 1));
    StaticRig rig(description);

    double worst = 0.0;
    uint32_t rays = 0;
    uint32_t misses = 0;
    for (float x = origin.x + 0.13f; x < origin.x + 16.f; x += 0.37f)
    {
        for (float z = origin.z + 0.11f; z < origin.z + 16.f; z += 0.41f)
        {
            ++rays;
            const std::optional<double> hit = downRay(*rig.world, x, z, 8.f, -1.f);
            if (!hit.has_value())
            {
                ++misses;
                continue;
            }
            const double expected = double(origin.y) + kTanTwentyDegrees * (double(x) - double(origin.x));
            worst = std::max(worst, std::abs(*hit - expected));
        }
    }
    std::printf("[JoltHeightField] 20-degree plane: %u rays, worst %.4f mm from the analytic height\n", rays, worst * 1e3);
    CHECK(rays > 1500u);
    CHECK(misses == 0u);
    CHECK(worst <= 0.0005);
}

TEST_CASE("JoltHeightField.CollisionEndsAtTheLastSampleWhereJoltPadsTheBlocks", "[Jolt][StaticGeometry]")
{
    uint32_t samples = 0;
    uint32_t padded = 0;
    SECTION("11 samples: no block size in [2, 8] divides them, so Jolt pads to 12")
    {
        samples = 11;
        padded = 1;
    }
    SECTION("12 samples: block size 6, no padding")
    {
        samples = 12;
        padded = 0;
    }
    StaticWorldDescription description;
    description.shapes.push_back(element(flatField(samples, 1.f, 0.f), at(glm::vec3(0.f)), 1));
    StaticRig rig(description);
    REQUIRE(rig.builder->stats().shapesBuilt == 1);
    CHECK(rig.builder->stats().paddedHeightFields == padded);

    const float edge = float(samples - 1);
    uint32_t insideMisses = 0;
    uint32_t outsideHits = 0;
    for (float along = 0.25f; along < edge; along += 0.5f)
    {
        insideMisses += downRay(*rig.world, edge - 0.01f, along).has_value() ? 0u : 1u;
        insideMisses += downRay(*rig.world, along, edge - 0.01f).has_value() ? 0u : 1u;
        outsideHits += downRay(*rig.world, edge + 0.01f, along).has_value() ? 1u : 0u;
        outsideHits += downRay(*rig.world, along, edge + 0.01f).has_value() ? 1u : 0u;
    }
    outsideHits += downRay(*rig.world, edge + 0.01f, edge + 0.01f).has_value() ? 1u : 0u;
    outsideHits += downRay(*rig.world, edge + 0.6f, edge - 0.5f).has_value() ? 1u : 0u;
    CHECK(insideMisses == 0u);
    CHECK(outsideHits == 0u);
}

TEST_CASE("JoltHeightField.AHoleSampleRemovesExactlyTheTrianglesThatUseIt", "[Jolt][StaticGeometry]")
{
    constexpr uint32_t kSamples = 9;
    uint32_t holeColumn = 0;
    uint32_t holeRow = 0;
    uint32_t expectedMisses = 0;
    SECTION("an inner sample: its two diagonal quads and one triangle of each of the other two")
    {
        holeColumn = 4;
        holeRow = 3;
        expectedMisses = 6;
    }
    SECTION("the corner sample: the one quad it starts")
    {
        holeColumn = 0;
        holeRow = 0;
        expectedMisses = 2;
    }
    StaticHeightField field;
    field.samplesPerSide = kSamples;
    field.spacing = 1.f;
    for (uint32_t row = 0; row < kSamples; ++row)
    {
        for (uint32_t column = 0; column < kSamples; ++column)
        {
            field.heights.push_back(0.1f * float(column) + 0.05f * float(row));
        }
    }
    field.holes.assign(size_t(kSamples) * kSamples, 0);
    field.holes[holeRow * kSamples + holeColumn] = 1;
    StaticWorldDescription description;
    description.shapes.push_back(element(field, at(glm::vec3(0.f)), 1));
    StaticRig rig(description);
    REQUIRE(rig.builder->stats().shapesBuilt == 1);

    uint32_t misses = 0;
    uint32_t wrong = 0;
    for (uint32_t row = 0; row + 1 < kSamples; ++row)
    {
        for (uint32_t column = 0; column + 1 < kSamples; ++column)
        {
            for (uint32_t triangle = 0; triangle < 2; ++triangle)
            {
                const uint32_t thirdColumn = triangle == 0 ? column : column + 1;
                const uint32_t thirdRow = triangle == 0 ? row + 1 : row;
                const auto uses = [&](uint32_t c, uint32_t r) { return c == holeColumn && r == holeRow; };
                const bool removed = uses(column, row) || uses(column + 1, row + 1) || uses(thirdColumn, thirdRow);
                const float x = (float(column) + float(column + 1) + float(thirdColumn)) / 3.f;
                const float z = (float(row) + float(row + 1) + float(thirdRow)) / 3.f;
                const bool hit = downRay(*rig.world, x, z).has_value();
                misses += hit ? 0u : 1u;
                wrong += hit == removed ? 1u : 0u;
            }
        }
    }
    CHECK(misses == expectedMisses);
    CHECK(wrong == 0u);
}

TEST_CASE("JoltHeightField.TheQuadDiagonalRunsFromSampleIJToSampleIPlusOneJPlusOne", "[Jolt][StaticGeometry]")
{
    StaticHeightField field = flatField(4, 1.f, 0.f);
    field.heights[1 * 4 + 2] = 1.f;
    StaticWorldDescription description;
    description.shapes.push_back(element(field, at(glm::vec3(0.f)), 1));
    StaticRig rig(description);
    REQUIRE(rig.builder->stats().shapesBuilt == 1);

    CHECK(downRay(*rig.world, 1.5f, 1.5f).value_or(-1.0) == Catch::Approx(0.0).margin(0.0005));
    CHECK(downRay(*rig.world, 1.75f, 1.25f).value_or(-1.0) == Catch::Approx(0.5).margin(0.0005));
    CHECK(downRay(*rig.world, 1.25f, 1.75f).value_or(-1.0) == Catch::Approx(0.0).margin(0.0005));
}

TEST_CASE("JoltHeightField.SeamsAcrossASharedChunkEdgeStayWithinATenthOfAMillimetre", "[Jolt][StaticGeometry]")
{
    StaticRig rig(seamWorld());
    REQUIRE(rig.builder->stats().shapesBuilt == 2);
    const SeamMeasure product = measureSeam([&](bool, float x, float z) { return downRay(*rig.world, x, z); });
    const SeamMeasure derived = localSeam(16, std::nullopt);
    const SeamMeasure fixed = localSeam(16, JoltHeightBounds{ 0.f, 200.f });
    const SeamMeasure eightBits = localSeam(8, std::nullopt);
    const SeamMeasure tensOfKilometres = localSeam(16, JoltHeightBounds{ -10000.f, 10000.f });
    const SeamMeasure sameStepMinimumAtTheSurface = localSeam(16, JoltHeightBounds{ 0.f, 20000.f });
    const SeamMeasure liftedTenKilometres = localSeam(16, std::nullopt, 10000.f);
    std::printf("[JoltHeightField] seam over %u rays: per-shape range %.4f mm, world-fixed range [0, 200] m %.4f mm, "
        "world-fixed range [-10000, 10000] m %.4f mm, world-fixed range [0, 20000] m %.4f mm, 8 bits %.4f mm, "
        "per-shape range lifted 10 km %.4f mm\n", product.rays, product.maxDifference * 1e3, fixed.maxDifference * 1e3,
        tensOfKilometres.maxDifference * 1e3, sameStepMinimumAtTheSurface.maxDifference * 1e3, eightBits.maxDifference * 1e3,
        liftedTenKilometres.maxDifference * 1e3);
    CHECK(product.rays == 1280u);
    CHECK(product.misses == 0u);
    CHECK(fixed.misses == 0u);
    CHECK(sameStepMinimumAtTheSurface.misses == 0u);
    CHECK(liftedTenKilometres.misses == 0u);
    CHECK(product.maxDifference == derived.maxDifference);
    CHECK(product.maxDifference <= 0.0001);
    CHECK(fixed.maxDifference <= 0.0001);
    CHECK(eightBits.maxDifference > 0.0001);
    CHECK(tensOfKilometres.maxDifference > 0.0001);
    CHECK(sameStepMinimumAtTheSurface.maxDifference <= 0.0001);
    CHECK(liftedTenKilometres.maxDifference > 0.0001);
}

TEST_CASE("JoltHeightField.SamplesOutsideTheHeightBoundsAreCountedAndLogged", "[Jolt][StaticGeometry]")
{
    StaticHeightField field;
    field.samplesPerSide = 3;
    field.spacing = 1.f;
    field.heights = { 9.f, -1.f, -3.f, 8.5f, 0.f, 0.f, 0.f, 0.f, 20.f };
    field.holes = { 0, 0, 0, 0, 0, 0, 0, 0, 1 };
    StaticWorldDescription description;
    description.shapes.push_back(element(field, at(glm::vec3(0.f, 2.f, 0.f)), 1));

    SECTION("with the manifest's bounds: three samples lie outside once the translation is added; the hole is not counted")
    {
        JoltStaticWorldBuilderOptions options;
        options.heightFieldBounds = JoltHeightBounds{ 0.f, 10.f };
        StaticRig rig(description, options);
        CHECK(rig.builder->stats().shapesBuilt == 1);
        CHECK(rig.builder->stats().heightFieldSamplesOutsideBounds == 3u);
        CHECK(rig.log.countContaining("a height field leaves its bounds") == 1u);
        CHECK(rig.log.countContaining("3 of 9 height samples lie outside the configured height bounds [0.000, 10.000] m") == 1u);
    }
    SECTION("without bounds nothing is counted")
    {
        StaticRig rig(description);
        CHECK(rig.builder->stats().shapesBuilt == 1);
        CHECK(rig.builder->stats().heightFieldSamplesOutsideBounds == 0u);
        CHECK(rig.log.countContaining("a height field leaves its bounds") == 0u);
    }
}

TEST_CASE("JoltHeightField.TheReportCountsHeightFieldsAndTheSummaryNamesThemOnlyWhenPresent", "[Jolt][StaticGeometry]")
{
    StaticWorldDescription description;
    description.shapes.push_back(element(StaticBox{ glm::vec3(1.f, 0.5f, 1.f) }, at(glm::vec3(20.f, 0.f, 0.f)), 1));
    SECTION("two height fields beside a box: one body each, never in the box's chunk")
    {
        description.shapes.push_back(element(flatField(9, 1.f, 0.f), at(glm::vec3(0.f)), 2));
        description.shapes.push_back(element(flatField(9, 1.f, 0.f), at(glm::vec3(-10.f, 0.f, 0.f)), 3));
        StaticRig rig(description);
        CHECK(rig.report.countOf<StaticHeightField>() == 2u);
        CHECK(rig.report.countOf<StaticBox>() == 1u);
        CHECK(rig.builder->stats().groups == 1u);
        CHECK(rig.builder->stats().chunks == 1u);
        REQUIRE(rig.builder->stats().bodies.size() == 3u);
        CHECK(rig.log.summary().find("(box=1 sphere=0 capsule=0 convex=0 trimesh=0 heightfield=2) into 3 static bodies") != std::string::npos);
        for (size_t index = 1; index < 3; ++index)
        {
            const JPH::BodyID body = rig.builder->stats().bodies[index];
            CHECK(rig.world->bodies().GetShape(body)->GetSubType() == JPH::EShapeSubType::HeightField);
            CHECK(rig.world->bodies().GetFriction(body) == 0.7f);
            CHECK(rig.world->bodies().GetRestitution(body) == 0.3f);
        }
    }
    SECTION("a height field takes its own surface, and one with friction = restitution = 0 takes the fallback surface")
    {
        description.shapes.push_back(element(flatField(9, 1.f, 0.f), at(glm::vec3(0.f)), 2, 0.5f, 0.1f));
        description.shapes.push_back(element(flatField(9, 1.f, 0.f), at(glm::vec3(-10.f, 0.f, 0.f)), 3, 0.f, 0.f));
        StaticRig rig(description);
        CHECK(rig.builder->stats().zeroSurfaceElements == 1u);
        uint32_t ownSurface = 0;
        uint32_t fallbackSurface = 0;
        for (const JPH::BodyID body : rig.builder->stats().bodies)
        {
            if (rig.world->bodies().GetShape(body)->GetSubType() != JPH::EShapeSubType::HeightField)
            {
                continue;
            }
            const float friction = rig.world->bodies().GetFriction(body);
            const float restitution = rig.world->bodies().GetRestitution(body);
            ownSurface += friction == 0.5f && restitution == 0.1f ? 1u : 0u;
            fallbackSurface += friction == kUnrealDefaultPhysicalMaterialSurface.friction
                && restitution == kUnrealDefaultPhysicalMaterialSurface.restitution ? 1u : 0u;
        }
        CHECK(ownSurface == 1u);
        CHECK(fallbackSurface == 1u);
    }
    SECTION("no height field: the summary line is the one it was before height fields existed")
    {
        StaticRig rig(description);
        CHECK(rig.report.countOf<StaticHeightField>() == 0u);
        CHECK(rig.log.summary().find("(box=1 sphere=0 capsule=0 convex=0 trimesh=0) into 1 static bodies") != std::string::npos);
        CHECK(rig.log.summary().find("heightfield") == std::string::npos);
    }
}

TEST_CASE("JoltHeightField.ARotatedScaledOrMalformedFieldIsSkippedAsInvalid", "[Jolt][StaticGeometry]")
{
    struct Variant
    {
        const char* name;
        StaticHeightField field;
        glm::mat4 localToWorld;
        const char* error;
    };
    const StaticHeightField good = flatField(5, 1.f, 0.f);
    std::vector<Variant> variants;
    variants.push_back({ "yawed", good, glm::rotate(glm::mat4(1.f), glm::radians(10.f), glm::vec3(0.f, 1.f, 0.f)), "translation only" });
    variants.push_back({ "scaled", good, glm::scale(glm::mat4(1.f), glm::vec3(2.f)), "translation only" });
    variants.push_back({ "mirrored", good, glm::scale(glm::mat4(1.f), glm::vec3(-1.f, 1.f, 1.f)), "translation only" });
    StaticHeightField one = good;
    one.samplesPerSide = 1;
    one.heights = { 0.f };
    variants.push_back({ "one sample", one, glm::mat4(1.f), "less than 2" });
    StaticHeightField zeroSpacing = good;
    zeroSpacing.spacing = 0.f;
    variants.push_back({ "zero spacing", zeroSpacing, glm::mat4(1.f), "spacing" });
    StaticHeightField shortHeights = good;
    shortHeights.heights.pop_back();
    variants.push_back({ "short heights", shortHeights, glm::mat4(1.f), "heights does not hold" });
    StaticHeightField notANumber = good;
    notANumber.heights[7] = std::nanf("");
    variants.push_back({ "NaN height", notANumber, glm::mat4(1.f), "non-finite" });
    StaticHeightField noCollisionValue = good;
    noCollisionValue.heights[7] = JPH::HeightFieldShapeConstants::cNoCollisionValue;
    variants.push_back({ "Jolt's no-collision value", noCollisionValue, glm::mat4(1.f), "non-finite" });
    StaticHeightField shortHoles = good;
    shortHoles.holes.assign(24, 0);
    variants.push_back({ "short holes", shortHoles, glm::mat4(1.f), "holes is neither" });
    StaticHeightField holeTwo = good;
    holeTwo.holes.assign(25, 0);
    holeTwo.holes[3] = 2;
    variants.push_back({ "hole value 2", holeTwo, glm::mat4(1.f), "other than 0 or 1" });
    StaticHeightField tags = good;
    tags.surfaceTags.assign(25, 0);
    variants.push_back({ "a tag per sample", tags, glm::mat4(1.f), "surfaceTags" });

    for (const Variant& variant : variants)
    {
        INFO(variant.name);
        StaticWorldDescription description;
        description.shapes.push_back(element(variant.field, variant.localToWorld, 1));
        description.shapes.push_back(element(good, at(glm::vec3(10.f, 0.f, 0.f)), 2));
        StaticRig rig(description);
        CHECK(rig.builder->stats().skippedInvalidShape == 1u);
        CHECK(rig.builder->stats().shapesBuilt == 1u);
        CHECK(rig.report.countOf<StaticHeightField>() == 1u);
        CHECK(rig.log.countContaining(variant.error) == 1u);
    }
    StaticHeightField tagged = good;
    tagged.surfaceTags.assign(16, 3);
    StaticWorldDescription description;
    description.shapes.push_back(element(tagged, glm::mat4(1.f), 1));
    StaticRig rig(description);
    CHECK(rig.builder->stats().skippedInvalidShape == 0u);
    CHECK(rig.report.countOf<StaticHeightField>() == 1u);
}

#endif // WITH_LOW_LEVEL_TESTS

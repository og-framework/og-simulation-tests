// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "glm/mat4x4.hpp"
#include "glm/vec3.hpp"
#include "OGSimulation/QueryGeometry.h"
#include "OGSimulation/StaticBatch.h"
#include "OGSimulation/StaticGeometry.h"
#include "OGSimulation/StaticWorldChecksum.h"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <random>
#include <utility>
#include <variant>
#include <vector>

namespace
{
    StaticShapeDescriptor placed(StaticShape shape, uint64_t key, glm::vec3 translation)
    {
        StaticShapeDescriptor descriptor;
        descriptor.shape = std::move(shape);
        descriptor.localToWorld = glm::mat4{ 1.f };
        descriptor.localToWorld[3][0] = translation.x;
        descriptor.localToWorld[3][1] = translation.y;
        descriptor.localToWorld[3][2] = translation.z;
        descriptor.categories = CollisionCategories{ 0x10u };
        descriptor.blockingCategories = CollisionCategories{ 0x3fu };
        descriptor.friction = 0.75f;
        descriptor.restitution = 0.25f;
        descriptor.stableKey = key;
        return descriptor;
    }

    StaticBatch oneBoxBatch()
    {
        StaticBatch batch;
        batch.key = gridBatchKey(3, -2);
        batch.version = 1u;
        batch.boundsMin = glm::vec3(192.f, -50.f, -128.f);
        batch.boundsMax = glm::vec3(256.f, 50.f, -64.f);
        batch.shapes.shapes.push_back(placed(StaticBox{ glm::vec3(0.5f, 0.25f, 2.f) }, 0x0123456789ABCD01ull,
            glm::vec3(200.f, 1.f, -100.f)));
        return batch;
    }

    StaticBatch chunkBatch()
    {
        StaticBatch batch;
        batch.key = gridBatchKey(-1, 4);
        batch.boundsMin = glm::vec3(-64.f, -20.f, 256.f);
        batch.boundsMax = glm::vec3(0.f, 20.f, 320.f);
        StaticHeightField field;
        field.samplesPerSide = 5u;
        field.spacing = 16.f;
        for (uint32_t sample = 0u; sample < 25u; ++sample)
        {
            field.heights.push_back(0.125f * static_cast<float>(sample % 7u) - 0.25f);
        }
        batch.shapes.shapes.push_back(placed(std::move(field), 0x77ull, glm::vec3(-64.f, 0.f, 256.f)));
        batch.shapes.shapes.push_back(placed(StaticBox{ glm::vec3(1.f, 2.f, 1.f) }, 0x78ull, glm::vec3(-30.f, 2.f, 290.f)));
        batch.shapes.shapes.push_back(placed(StaticSphere{ 0.5f }, 0x79ull, glm::vec3(-10.f, 1.f, 300.f)));
        return batch;
    }

    float flipLowBit(float value)
    {
        return std::bit_cast<float>(std::bit_cast<uint32_t>(value) ^ 1u);
    }
}

TEST_CASE("StaticBatch.Key.GridKeysRoundTripAndPinTheirPacking", "[StaticGeometry]")
{
    CHECK(gridBatchKey(3, -2).value == 0x00000003fffffffeull);
    CHECK(gridBatchKey(-1, -1).value == 0xffffffffffffffffull);
    for (int32_t cx = -70; cx <= 70; cx += 7)
    {
        for (int32_t cz = -70; cz <= 70; cz += 5)
        {
            const StaticBatchKey key = gridBatchKey(cx, cz);
            REQUIRE(gridBatchX(key) == cx);
            REQUIRE(gridBatchZ(key) == cz);
        }
    }
    CHECK(gridBatchKey(1, 0) != gridBatchKey(0, 1));
    CHECK(gridBatchKey(0, 1) < gridBatchKey(1, 0));
}

TEST_CASE("StaticBatch.Hash.PinsTheContentHashOfOneBoxBatch", "[StaticGeometry]")
{
    const StaticBatch batch = oneBoxBatch();
    CHECK(staticWorldChecksum(batch.shapes) == 0xe1d1113d379e01dfull);
    CHECK(staticBatchContentHash(batch) == 0x85a57da8d479cac2ull);
}

TEST_CASE("StaticBatch.Hash.OneShapeBitChangesTheContentHash", "[StaticGeometry]")
{
    const StaticBatch batch = chunkBatch();
    const uint64_t original = staticBatchContentHash(batch);
    uint32_t changed = 0u;

    SECTION("one height's lowest bit")
    {
        for (std::size_t sample = 0u; sample < 25u; ++sample)
        {
            StaticBatch edited = batch;
            float& height = std::get<StaticHeightField>(edited.shapes.shapes[0].shape).heights[sample];
            height = flipLowBit(height);
            REQUIRE(staticBatchContentHash(edited) != original);
            ++changed;
        }
        CHECK(changed == 25u);
    }
    SECTION("one bit of the box, the sphere and a placement")
    {
        StaticBatch box = batch;
        std::get<StaticBox>(box.shapes.shapes[1].shape).halfExtents.y = flipLowBit(2.f);
        CHECK(staticBatchContentHash(box) != original);
        StaticBatch sphere = batch;
        std::get<StaticSphere>(sphere.shapes.shapes[2].shape).radius = flipLowBit(0.5f);
        CHECK(staticBatchContentHash(sphere) != original);
        StaticBatch moved = batch;
        moved.shapes.shapes[2].localToWorld[3][1] = flipLowBit(1.f);
        CHECK(staticBatchContentHash(moved) != original);
    }
    SECTION("the key, the version and the bounds")
    {
        StaticBatch key = batch;
        key.key = gridBatchKey(-1, 5);
        CHECK(staticBatchContentHash(key) != original);
        StaticBatch version = batch;
        version.version = 1u;
        CHECK(staticBatchContentHash(version) != original);
        StaticBatch bounds = batch;
        bounds.boundsMax.y = flipLowBit(20.f);
        CHECK(staticBatchContentHash(bounds) != original);
    }
    SECTION("an unchanged copy keeps the hash")
    {
        const StaticBatch copy = batch;
        CHECK(staticBatchContentHash(copy) == original);
    }
}

TEST_CASE("StaticBatch.Order.CanonicalizeSortsByStableKeyThenByDescriptorHash", "[StaticGeometry]")
{
    StaticBatch reference = chunkBatch();
    reference.shapes.shapes.push_back(placed(StaticBox{ glm::vec3(0.5f) }, 0x78ull, glm::vec3(-20.f, 0.5f, 270.f)));
    reference.shapes.shapes.push_back(placed(StaticCapsule{ 0.25f, 1.f }, 0x01ull, glm::vec3(-50.f, 1.f, 260.f)));
    canonicalizeStaticShapes(reference.shapes);
    REQUIRE(isCanonicalStaticShapes(reference.shapes));
    REQUIRE(reference.shapes.shapes.size() == 5u);
    CHECK(reference.shapes.shapes[0].stableKey == 0x01ull);
    CHECK(reference.shapes.shapes[1].stableKey == 0x77ull);
    CHECK(reference.shapes.shapes[2].stableKey == 0x78ull);
    CHECK(reference.shapes.shapes[3].stableKey == 0x78ull);
    CHECK(staticDescriptorHash(reference.shapes.shapes[2]) < staticDescriptorHash(reference.shapes.shapes[3]));
    const uint64_t canonical = staticBatchContentHash(reference);

    std::mt19937 random(27u);
    for (int round = 0; round < 50; ++round)
    {
        StaticBatch shuffled = reference;
        std::shuffle(shuffled.shapes.shapes.begin(), shuffled.shapes.shapes.end(), random);
        canonicalizeStaticShapes(shuffled.shapes);
        REQUIRE(staticBatchContentHash(shuffled) == canonical);
    }

    StaticBatch reversed = reference;
    std::reverse(reversed.shapes.shapes.begin(), reversed.shapes.shapes.end());
    CHECK_FALSE(isCanonicalStaticShapes(reversed.shapes));
    CHECK(staticBatchContentHash(reversed) != canonical);
}

#endif

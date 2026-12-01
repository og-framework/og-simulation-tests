// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <utility>

#include "catch_amalgamated.hpp"
#include "OGSimulation/StaticWorldChecksum.h"

namespace
{
constexpr uint64_t kKeyBase = 0x0123456789ABCD00ull;

StaticShapeDescriptor placedShape(StaticShape shape, uint64_t key, glm::vec3 translation, uint32_t categories,
    uint32_t blockingCategories, float friction, float restitution)
{
    StaticShapeDescriptor descriptor;
    descriptor.shape = std::move(shape);
    descriptor.localToWorld = glm::mat4{ 1.f };
    descriptor.localToWorld[3][0] = translation.x;
    descriptor.localToWorld[3][1] = translation.y;
    descriptor.localToWorld[3][2] = translation.z;
    descriptor.categories = CollisionCategories{ categories };
    descriptor.blockingCategories = CollisionCategories{ blockingCategories };
    descriptor.friction = friction;
    descriptor.restitution = restitution;
    descriptor.stableKey = key;
    return descriptor;
}

StaticWorldDescription pinnedDescription()
{
    StaticWorldDescription description;
    description.shapes.push_back(placedShape(StaticBox{ glm::vec3(0.5f, 0.25f, 2.f) }, kKeyBase + 1,
        glm::vec3(1.f, 0.5f, -2.f), 0x10u, 0x3fu, 0.75f, 0.25f));
    description.shapes.push_back(placedShape(StaticSphere{ 0.625f }, kKeyBase + 2,
        glm::vec3(-3.f, 1.25f, 0.f), 0x10u, 0x3fu, 0.5f, 0.f));
    description.shapes.push_back(placedShape(StaticCapsule{ 0.375f, 1.f }, kKeyBase + 3,
        glm::vec3(0.f, 1.f, 4.f), 0x01u, 0x11u, 0.25f, 0.125f));
    description.shapes.push_back(placedShape(StaticConvexHull{ { glm::vec3(0.f, 0.f, 0.f), glm::vec3(1.f, 0.f, 0.f),
        glm::vec3(0.f, 1.f, 0.f), glm::vec3(0.f, 0.f, -1.f) } }, kKeyBase + 4,
        glm::vec3(2.5f, 0.f, 2.5f), 0x10u, 0x3fu, 0.75f, 0.25f));
    description.shapes.push_back(placedShape(StaticTriangleMesh{ { glm::vec3(0.f, 0.f, 0.f), glm::vec3(2.f, 0.f, 0.f),
        glm::vec3(0.f, 0.f, -2.f), glm::vec3(2.f, 0.f, -2.f) }, { 0, 2, 1, 2, 3, 1 } }, kKeyBase + 5,
        glm::vec3(-1.f, 0.f, -1.f), 0x10u, 0x3fu, 0.75f, 0.25f));
    description.shapes.push_back(placedShape(StaticHeightField{ 3, 0.5f,
        { 0.f, 0.125f, 0.25f, 0.375f, 0.5f, 0.625f, 0.75f, 0.875f, 1.f }, { 0, 0, 0, 0, 1, 0, 0, 0, 0 }, { 1, 2, 3, 4 } },
        kKeyBase + 6, glm::vec3(-8.f, -0.5f, -8.f), 0x10u, 0x3fu, 0.75f, 0.25f));
    return description;
}

uint64_t textHash(std::string_view text)
{
    staticWorldHash::Fnv1a64 hash;
    hash.text(text);
    return hash.state;
}

uint64_t bytesHash(std::string_view bytes)
{
    staticWorldHash::Fnv1a64 hash;
    for (const char character : bytes)
    {
        hash.byte(static_cast<uint8_t>(character));
    }
    return hash.state;
}
} // namespace

TEST_CASE("StaticWorldChecksum pins one description's checksum, every shape and a height field included", "[StaticGeometry]")
{
    const StaticWorldDescription description = pinnedDescription();
    REQUIRE(description.shapes.size() == kStaticShapeTypeCount);
    for (std::size_t i = 0; i < description.shapes.size(); ++i)
    {
        REQUIRE(description.shapes[i].shape.index() == i);
    }

    CHECK(staticWorldChecksum(description) == 0x3f12ba92f84e4a3bull);
    CHECK(staticDescriptorHash(description.shapes[kStaticShapeIndex<StaticHeightField>]) == 0xf08fbd60019def52ull);
    CHECK(staticWorldChecksum(StaticWorldDescription{}) == 0xa8c7f832281a39c5ull);
}

TEST_CASE("StaticWorldChecksum hashes key text as FNV-1a 64 over its bytes and then a zero byte", "[StaticGeometry]")
{
    CHECK(bytesHash("") == 0xcbf29ce484222325ull);
    CHECK(bytesHash("a") == 0xaf63dc4c8601ec8cull);
    CHECK(bytesHash("foobar") == 0x85944171f73967e8ull);

    CHECK(textHash("") == 0xaf63bd4c8601b7dfull);
    CHECK(textHash("a") == 0x089be207b544f1e4ull);
    CHECK(textHash("foobar") == 0x34531ca7168b8f38ull);
    CHECK(textHash("\xc3\xa5") == 0x5fdd8b1c1def6f0full);
    CHECK(textHash("PersistentLevel.Floor") == 0x01025039a78c06eaull);
    CHECK(textHash(std::string_view("a\0b", 3)) == bytesHash(std::string_view("a\0b\0", 4)));
}

#endif // WITH_LOW_LEVEL_TESTS

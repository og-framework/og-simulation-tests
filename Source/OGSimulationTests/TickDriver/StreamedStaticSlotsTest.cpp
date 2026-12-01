// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "glm/vec3.hpp"
#include "OGSimulation/QueryGeometry.h"
#include "OGSimulation/StaticGeometry.h"
#include "OGSimulation/StaticWorldChecksum.h"
#include "OGTickDriver/StreamedStaticSlots.h"

#include <cstdint>
#include <string>
#include <vector>

namespace
{
    struct FakeStreamedBackend
    {
        StreamedStaticCreateResult createStreamedBodies(uint32_t firstBody, uint32_t count, const StaticWorldDescription& batch)
        {
            const uint32_t needed = static_cast<uint32_t>(batch.shapes.size());
            calls.push_back("create:" + std::to_string(firstBody) + ":" + std::to_string(needed));
            return StreamedStaticCreateResult{ needed, needed > count ? 0u : needed };
        }

        void destroyStreamedBodies(uint32_t firstBody, uint32_t count)
        {
            calls.push_back("destroy:" + std::to_string(firstBody) + ":" + std::to_string(count));
        }

        bool holdsContactWith(uint32_t, uint32_t) const { return false; }

        std::vector<std::string> calls;
    };

    static_assert(StreamedStaticBackend<FakeStreamedBackend>);

    constexpr uint32_t kFirstBody = 100u;

    StaticWorldDescription boxes(uint32_t count, uint64_t firstKey)
    {
        StaticWorldDescription batch;
        for (uint32_t index = 0u; index < count; ++index)
        {
            StaticShapeDescriptor shape;
            shape.shape = StaticBox{ glm::vec3(1.f) };
            shape.categories = CollisionCategories{ 1u };
            shape.blockingCategories = CollisionCategories{ 3u };
            shape.stableKey = firstKey + index;
            batch.shapes.push_back(shape);
        }
        return batch;
    }

    StreamedStaticSlots configured()
    {
        StreamedStaticConfig config;
        config.slots = 4u;
        config.bodiesPerSlot = 3u;
        config.layerKeys = { StreamedStaticLayerKey{ CollisionCategories{ 1u }, CollisionCategories{ 3u } } };
        StreamedStaticSlots slots;
        slots.configure(config, kFirstBody);
        return slots;
    }

    struct Outcomes
    {
        void operator()(const StreamedStaticResult& result) { seen.push_back(result.outcome); }

        std::vector<StreamedStaticOutcome> seen;
    };
} // namespace

TEST_CASE("StreamedStaticSlots.Order.ARemoveThenAnAddToOneSlotInOneDrainApplyInQueueOrder", "[TickDriver]")
{
    StreamedStaticSlots slots = configured();
    StreamedStaticQueue queue;
    FakeStreamedBackend backend;
    const StaticWorldDescription leaving = boxes(1u, 10u);
    const StaticWorldDescription entering = boxes(2u, 20u);

    StreamedStaticSlots::queueChange(queue, StreamedStaticSlots::batchChange(0u, leaving, {}));
    Outcomes first;
    CHECK(slots.applyQueued(queue, backend, nullptr, first) == 1u);

    StreamedStaticSlots::queueChange(queue, StreamedStaticSlots::removeChange(0u));
    StreamedStaticSlots::queueChange(queue, StreamedStaticSlots::batchChange(0u, entering, {}));
    Outcomes second;
    CHECK(slots.applyQueued(queue, backend, nullptr, second) == 2u);

    CHECK(second.seen == std::vector<StreamedStaticOutcome>{ StreamedStaticOutcome::Removed, StreamedStaticOutcome::Added });
    CHECK(slots.loaded(0u));
    CHECK(slots.keyOf(0u) == staticWorldChecksum(entering));
    CHECK(slots.bodiesIn(0u) == 2u);
    CHECK(backend.calls == std::vector<std::string>{ "create:100:1", "destroy:100:1", "create:100:2" });
    CHECK(slots.counts().refused() == 0u);
}

TEST_CASE("StreamedStaticSlots.Mirror.AFollowerAppliesOnlyWhatTheStepAppliedAndAgreesAfterARefusedRemoval", "[TickDriver]")
{
    StreamedStaticSlots step = configured();
    StreamedStaticSlots mirror = configured();
    StreamedStaticQueue queue;
    StreamedStaticFollowQueue follow;
    FakeStreamedBackend stepBackend;
    FakeStreamedBackend mirrorBackend;
    const StaticWorldDescription loaded = boxes(1u, 10u);
    Outcomes ignored;

    StreamedStaticSlots::queueChange(queue, StreamedStaticSlots::batchChange(0u, loaded, {}));
    StreamedStaticSlots::queueChange(queue, StreamedStaticSlots::batchChange(1u, boxes(4u, 30u), {}));
    CHECK(step.applyQueued(queue, stepBackend, &follow, ignored) == 2u);
    CHECK(mirrorBackend.calls.empty());
    CHECK(mirror.followQueued(follow, mirrorBackend) == 2u);
    CHECK(mirror.loaded(0u));
    CHECK(mirror.keyOf(0u) == step.keyOf(0u));
    CHECK(mirrorBackend.calls == std::vector<std::string>{ "create:100:1" });

    SECTION("a removal the step refused for a held contact (its check compiled out) leaves the slot loaded in both")
    {
        REQUIRE(follow.tryPush(StreamedStaticFollow{ StreamedStaticSlots::removeChange(0u), StreamedStaticOutcome::RefusedHeldContact }));
        CHECK(mirror.followQueued(follow, mirrorBackend) == 1u);
        CHECK(mirror.loaded(0u));
        CHECK(mirror.bodiesIn(0u) == step.bodiesIn(0u));
        CHECK(mirror.counts().of(StreamedStaticOutcome::RefusedHeldContact) == 1u);
        CHECK(mirrorBackend.calls == std::vector<std::string>{ "create:100:1" });

        StreamedStaticSlots::queueChange(queue, StreamedStaticSlots::batchChange(0u, boxes(2u, 20u), {}));
        CHECK(step.applyQueued(queue, stepBackend, &follow, ignored) == 1u);
        CHECK(mirror.followQueued(follow, mirrorBackend) == 1u);
        CHECK(step.counts().of(StreamedStaticOutcome::RefusedSlotOccupied) == 1u);
        CHECK(mirror.counts().of(StreamedStaticOutcome::RefusedSlotOccupied) == 1u);
        CHECK(mirror.keyOf(0u) == step.keyOf(0u));
        CHECK(mirror.keyOf(0u) == staticWorldChecksum(loaded));
    }
    SECTION("a removal the step applied is followed")
    {
        StreamedStaticSlots::queueChange(queue, StreamedStaticSlots::removeChange(0u));
        CHECK(step.applyQueued(queue, stepBackend, &follow, ignored) == 1u);
        CHECK(mirror.followQueued(follow, mirrorBackend) == 1u);
        CHECK_FALSE(step.loaded(0u));
        CHECK_FALSE(mirror.loaded(0u));
        CHECK(mirrorBackend.calls == std::vector<std::string>{ "create:100:1", "destroy:100:1" });
        CHECK(mirror.counts().byOutcome == step.counts().byOutcome);
    }
}

#endif

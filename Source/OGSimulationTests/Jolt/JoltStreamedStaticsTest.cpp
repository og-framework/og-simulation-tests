// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"
#include "JoltWorldTestRig.h"
#include "../TickDriver/TickDriverFakes.h"

#include "OGSimulationJolt/JoltPhysicsBodyAdapter.h"
#include "OGSimulationJolt/JoltPhysicsBodyReaderAdapter.h"
#include "OGSimulationJolt/JoltSpatialQueryAdapter.h"
#include "OGSimulationJolt/JoltStaticWorldBuilder.h"
#include "OGSimulationJolt/JoltTickWorldHost.h"

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>

#include "glm/gtc/matrix_transform.hpp"
#include "OGSimulation/PhysicsDeclaration.h"
#include "OGSimulation/SimulationComposite.h"
#include "OGSimulation/StaticWorldChecksum.h"
#include "OGSimulation/StepHooks.h"
#include "OGTickDriver/StreamedStaticSlots.h"
#include "OGTickDriver/TickDriverStepHooks.h"
#include "OGTickDriver/TickDriverThreadContext.h"

#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace
{
    using tickDriverFakes::FakeEngine;
    using tickDriverFakes::LoggedLine;

    struct StreamStaticData
    {
    };

    struct StreamCapsulePart
    {
        PhysicsBodyState bodyState;
    };

    struct StreamCapsuleDeclaration
    {
        using StateType = StreamCapsulePart;
        static constexpr const char* name = "streamCapsule";

        static const PhysicalObjectDescriptor& descriptor()
        {
            static const PhysicalObjectDescriptor capsule = joltTestRig::capsuleTemplate(joltTestRig::bit(joltTestRig::kCharacter),
                joltTestRig::bit(joltTestRig::kWorld) | joltTestRig::bit(joltTestRig::kCharacter), 0).descriptor;
            return capsule;
        }

        static const StreamStaticData& staticDataOf(const StreamStaticData& staticData) { return staticData; }
        static std::vector<QueryVolumeDescriptor> queryVolumes(const StreamStaticData&) { return {}; }
        static glm::vec3 attachmentOffset(const StreamStaticData&) { return glm::vec3(0.f); }

        static PhysicsBodyState& bodyStateOf(StateType& state) { return state.bodyState; }
        static const PhysicsBodyState& bodyStateOf(const StateType& state) { return state.bodyState; }

        PhysicsRuntimeBindings bindings;
    };

    static_assert(PhysicsDeclaration<StreamCapsuleDeclaration, StreamStaticData>);

    using StreamComposite = SimulationComposite<StreamCapsuleDeclaration>;

    class StreamSim
    {
    public:
        const StreamComposite& getPhysicsComposite() const { return m_composite; }
        StreamComposite& editPhysicsComposite() { return m_composite; }

    private:
        StreamComposite m_composite;
    };

    using StreamLock = tickDriverFakes::WrapperOverLockUnlockOnly;
    using StreamHost = JoltTickWorldHost<StreamSim, StreamLock, FakeEngine>;

    constexpr uint32_t kSlotBodies = kMaxSimulatableSlots;
    constexpr uint32_t kStreamedSlots = 4u;
    constexpr uint32_t kBodiesPerSlot = 3u;
    constexpr uint32_t kSlotA = 0u;
    constexpr uint32_t kSlotB = 1u;
    constexpr uint32_t kSamples = 65u;
    constexpr float kSpeed = 12.f;
    constexpr float kStartX = -30.f;
    constexpr float kPathZ = 32.f;
    constexpr SimTick kLastTick = 760u;

    struct TickSource
    {
        uint32_t currentIntegratedTick() const { return tick; }

        uint32_t tick = 0u;
    };

    StaticShapeDescriptor element(StaticShape shape, const glm::vec3& origin, uint64_t stableKey,
        uint32_t categories = joltTestRig::bit(joltTestRig::kWorld))
    {
        StaticShapeDescriptor descriptor;
        descriptor.shape = std::move(shape);
        descriptor.localToWorld = glm::translate(glm::mat4(1.f), origin);
        descriptor.categories = CollisionCategories{ categories };
        descriptor.blockingCategories = CollisionCategories{ joltTestRig::kAllMappedCategories };
        descriptor.friction = 0.7f;
        descriptor.restitution = 0.3f;
        descriptor.stableKey = stableKey;
        return descriptor;
    }

    StaticHeightField chunkField(float relief)
    {
        StaticHeightField field;
        field.samplesPerSide = kSamples;
        field.spacing = 1.f;
        field.heights.resize(size_t(kSamples) * kSamples);
        for (uint32_t row = 0u; row < kSamples; ++row)
        {
            for (uint32_t column = 0u; column < kSamples; ++column)
            {
                const float bump = relief * float(column * (kSamples - 1u - column));
                field.heights[size_t(row) * kSamples + column] = bump + 0.0005f * float(row % 7u);
            }
        }
        return field;
    }

    StaticTriangleMesh boxMesh(const glm::vec3& minimum, const glm::vec3& maximum)
    {
        StaticTriangleMesh mesh;
        for (uint32_t corner = 0u; corner < 8u; ++corner)
        {
            mesh.vertices.push_back(glm::vec3((corner & 1u) != 0u ? maximum.x : minimum.x, (corner & 2u) != 0u ? maximum.y : minimum.y,
                (corner & 4u) != 0u ? maximum.z : minimum.z));
        }
        mesh.indices = { 0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5 };
        return mesh;
    }

    StaticWorldDescription chunkA()
    {
        StaticWorldDescription batch;
        batch.shapes.push_back(element(chunkField(0.0005f), glm::vec3(0.f, 0.f, -0.f), 101u));
        return batch;
    }

    StaticWorldDescription chunkB()
    {
        StaticWorldDescription batch;
        batch.shapes.push_back(element(chunkField(0.0008f), glm::vec3(64.f, 0.f, -0.f), 201u));
        return batch;
    }

    StaticWorldDescription chunkAWithProps()
    {
        StaticWorldDescription batch = chunkA();
        batch.shapes.push_back(element(boxMesh(glm::vec3(19.5f, -0.2f, 31.f), glm::vec3(20.5f, 0.5f, 33.f)), glm::vec3(0.f), 102u));
        batch.shapes.push_back(element(boxMesh(glm::vec3(39.f, -0.5f, 19.f), glm::vec3(41.f, 2.5f, 21.f)), glm::vec3(0.f), 103u));
        return batch;
    }

    StaticWorldDescription smallFields(uint32_t count, uint32_t categories = joltTestRig::bit(joltTestRig::kWorld))
    {
        StaticWorldDescription batch;
        for (uint32_t index = 0u; index < count; ++index)
        {
            StaticHeightField field;
            field.samplesPerSide = 9u;
            field.spacing = 1.f;
            field.heights.assign(81u, 0.f);
            batch.shapes.push_back(element(field, glm::vec3(200.f + 10.f * float(index), -40.f, 200.f), 900u + index, categories));
        }
        return batch;
    }

    StaticWorldDescription startStatics()
    {
        StaticWorldDescription description;
        StaticShapeDescriptor floor = element(StaticBox{ glm::vec3(25.f, 0.5f, 40.f) }, glm::vec3(-25.f, -0.5f, 32.f), 1u);
        StaticShapeDescriptor post = element(StaticBox{ glm::vec3(0.5f, 1.f, 0.5f) }, glm::vec3(-45.f, 1.f, -5.f), 2u);
        description.shapes = { floor, post };
        return description;
    }

    const std::vector<uint8_t> kStartPhysicsOnly{ 0u, 1u };

    JoltTickWorldHostConfig streamConfig(bool frameBounded, uint32_t slots = kStreamedSlots)
    {
        JoltTickWorldHostConfig config;
        config.isAuthority = false;
        config.runInline = !frameBounded;
        config.gravity = glm::vec3(0.f, -9.8f, -0.f);
        config.mappedCategories = joltTestRig::kAllMappedCategories;
        config.log = &joltTestRig::logJoltProblems;
        config.streamed.slots = slots;
        config.streamed.bodiesPerSlot = slots > 0u ? kBodiesPerSlot : 0u;
        if (slots > 0u)
        {
            config.streamed.layerKeys = { StreamedStaticLayerKey{ CollisionCategories{ joltTestRig::bit(joltTestRig::kWorld) },
                CollisionCategories{ joltTestRig::kAllMappedCategories } } };
        }
        return config;
    }

    struct StreamRig
    {
        explicit StreamRig(const JoltTickWorldHostConfig& config)
            : statics(joltTickWorldHost::splitStatics(startStatics(), kStartPhysicsOnly))
            , host(engine)
        {
            host.build(config, statics.queryable, statics.physicsOnly, bodyAdapter, readerAdapter, queryAdapter);
            host.bindIntegratedTickSource(source);
            auto worldLock = host.lockForStep();
            const StepScope step(host.threadContext());
            JoltWorld& world = host.stepWorld();
            world.applyBodySlotOccupancy(joltTestRig::bodySlotOccupancyOf({ 0u }));
            world.bodies().SetPosition(capsule(), JPH::RVec3(kStartX, 1.f, kPathZ), JPH::EActivation::Activate);
        }

        JPH::BodyID capsule() const { return host.stepWorld().slotBodyId(0u, 0u); }

        std::vector<std::string> linesStartingWith(const std::string& prefix) const
        {
            std::vector<std::string> result;
            for (const LoggedLine& line : engine.lines)
            {
                if (line.text.rfind(prefix, 0) == 0)
                    result.push_back(line.text);
            }
            return result;
        }

        JoltTickStatics statics;
        FakeEngine engine;
        TickSource source;
        StreamHost host;
        std::optional<JoltPhysicsBodyAdapter> bodyAdapter;
        std::optional<JoltPhysicsBodyReaderAdapter> readerAdapter;
        std::optional<JoltSpatialQueryAdapter> queryAdapter;
    };

    uint64_t bytesHash(const JoltStateSlot& slot)
    {
        uint64_t hash = 14695981039346656037ull;
        for (uint32_t index = 0u; index < slot.byteCount; ++index)
        {
            hash ^= slot.bytes[index];
            hash *= 1099511628211ull;
        }
        return hash;
    }

    struct Trace
    {
        std::vector<uint64_t> live;
        std::vector<uint64_t> bytes;
        std::vector<glm::vec3> positions;
        uint32_t replayedTicks = 0u;
    };

    void driveCapsule(JoltWorld& world, JPH::BodyID capsule, SimTick tick)
    {
        const JPH::Vec3 velocity = world.bodies().GetLinearVelocity(capsule);
        const float sideways = (tick / 40u) % 2u == 0u ? 0.6f : -0.6f;
        world.bodies().SetLinearVelocity(capsule, JPH::Vec3(kSpeed, velocity.GetY(), sideways));
    }

    void stepTick(StreamRig& rig, SimTick tick, Trace& trace)
    {
        auto worldLock = rig.host.lockForStep();
        const StepScope step(rig.host.threadContext());
        rig.host.applyStreamedStatics_Step();
        JoltWorld& world = rig.host.stepWorld();
        driveCapsule(world, rig.capsule(), tick);
        world.step(joltTestRig::kDt);
        world.saveTick(tick);
        rig.source.tick = tick;
        trace.live[tick] = world.liveStateHash();
        const JoltStateSlot* saved = world.ring().find(tick);
        trace.bytes[tick] = saved != nullptr ? bytesHash(*saved) : 0u;
        const JPH::RVec3 position = world.bodies().GetCenterOfMassPosition(rig.capsule());
        trace.positions[tick] = glm::vec3(position.GetX(), position.GetY(), position.GetZ());
    }

    enum class EventKind
    {
        Add,
        Remove,
        Restore
    };

    struct Event
    {
        SimTick afterTick = 0u;
        EventKind kind = EventKind::Add;
        uint32_t slot = 0u;
        StaticWorldDescription batch;
        SimTick restoreTo = 0u;
    };

    Event addAfter(SimTick tick, uint32_t slot, StaticWorldDescription batch) { return Event{ tick, EventKind::Add, slot, std::move(batch), 0u }; }
    Event removeAfter(SimTick tick, uint32_t slot) { return Event{ tick, EventKind::Remove, slot, {}, 0u }; }
    Event restoreAfter(SimTick tick, SimTick restoreTo) { return Event{ tick, EventKind::Restore, 0u, {}, restoreTo }; }

    void runEvents(StreamRig& rig, const std::vector<Event>& events, SimTick afterTick, Trace& trace)
    {
        for (const Event& event : events)
        {
            if (event.afterTick != afterTick)
                continue;
            if (event.kind == EventKind::Add)
            {
                rig.host.queueStreamedBatch(event.slot, event.batch);
            }
            else if (event.kind == EventKind::Remove)
            {
                rig.host.queueStreamedRemove(event.slot);
            }
            else
            {
                {
                    auto worldLock = rig.host.lockForStep();
                    const StepScope step(rig.host.threadContext());
                    REQUIRE(rig.host.stepWorld().restoreTick(event.restoreTo));
                }
                for (SimTick replay = event.restoreTo + 1u; replay <= afterTick; ++replay)
                {
                    stepTick(rig, replay, trace);
                    ++trace.replayedTicks;
                }
            }
        }
    }

    Trace runScenario(const std::vector<Event>& events, const JoltTickWorldHostConfig& config = streamConfig(false),
        StreamRig* existing = nullptr)
    {
        std::unique_ptr<StreamRig> owned;
        StreamRig& rig = existing != nullptr ? *existing : *(owned = std::make_unique<StreamRig>(config));
        Trace trace;
        trace.live.assign(kLastTick + 1u, 0u);
        trace.bytes.assign(kLastTick + 1u, 0u);
        trace.positions.assign(kLastTick + 1u, glm::vec3(0.f));
        runEvents(rig, events, 0u, trace);
        for (SimTick tick = 1u; tick <= kLastTick; ++tick)
        {
            stepTick(rig, tick, trace);
            runEvents(rig, events, tick, trace);
        }
        return trace;
    }

    constexpr uint64_t kControlLiveDigest = 0xe54ebe6d85527199ull;

    uint64_t digestOf(const std::vector<uint64_t>& hashes)
    {
        uint64_t digest = 14695981039346656037ull;
        for (const uint64_t hash : hashes)
        {
            digest ^= hash;
            digest *= 1099511628211ull;
        }
        return digest;
    }

    std::optional<SimTick> firstDifference(const std::vector<uint64_t>& control, const std::vector<uint64_t>& candidate)
    {
        for (SimTick tick = 1u; tick < control.size() && tick < candidate.size(); ++tick)
        {
            if (control[tick] != candidate[tick])
                return tick;
        }
        return control.size() == candidate.size() ? std::nullopt : std::optional<SimTick>(0u);
    }

    std::vector<Event> controlEvents(StaticWorldDescription first = chunkA())
    {
        std::vector<Event> events;
        events.push_back(addAfter(0u, kSlotA, std::move(first)));
        events.push_back(addAfter(0u, kSlotB, chunkB()));
        return events;
    }

    std::vector<Event> candidateA(StaticWorldDescription first = chunkA())
    {
        std::vector<Event> events;
        events.push_back(addAfter(20u, kSlotA, std::move(first)));
        events.push_back(addAfter(300u, kSlotB, chunkB()));
        events.push_back(removeAfter(600u, kSlotA));
        return events;
    }

    std::vector<Event> candidateB()
    {
        std::vector<Event> events;
        events.push_back(addAfter(5u, kSlotB, chunkB()));
        events.push_back(addAfter(60u, kSlotA, chunkA()));
        events.push_back(removeAfter(650u, kSlotA));
        return events;
    }

    std::vector<Event> candidateC()
    {
        std::vector<Event> events = candidateA();
        events.push_back(restoreAfter(30u, 15u));
        events.push_back(restoreAfter(310u, 290u));
        events.push_back(restoreAfter(612u, 595u));
        return events;
    }

    std::vector<Event> candidateUnderTheCapsule(SimTick insertAfter)
    {
        std::vector<Event> events;
        events.push_back(addAfter(20u, kSlotA, chunkA()));
        events.push_back(addAfter(insertAfter, kSlotB, chunkB()));
        return events;
    }

    std::vector<Event> swappedSlots()
    {
        std::vector<Event> events;
        events.push_back(addAfter(0u, kSlotB, chunkA()));
        events.push_back(addAfter(0u, kSlotA, chunkB()));
        return events;
    }

    bool hasBody(const JoltWorld& world, uint32_t index)
    {
        return world.physics().GetBodyLockInterfaceNoLock().TryGetBody(JPH::BodyID(index)) != nullptr;
    }

    struct NoopDriverDoors
    {
        void applyBodySlotOccupancyCommands_Step() { ++occupancyApplies; }
        void publishTickOffset_Step(int64_t) {}
        void pushStepCost_Step(const StepCostSample&) {}
        bool isStepRunningOnThisThread() const { return true; }
        bool isOwnerThread() const { return true; }

        uint32_t occupancyApplies = 0u;
    };
} // namespace

TEST_CASE("JoltStreamedStatics.Default.NoStreamedSlotsReserveNothingAndKeepTodaysBodyIds", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(false, 0u));
    auto worldLock = rig.host.lockForStep();
    const StepScope step(rig.host.threadContext());
    const JoltWorld& world = rig.host.stepWorld();

    CHECK(world.reservedStaticCount() == 0u);
    CHECK(world.physics().GetMaxBodies() == JoltWorldConfig{}.maxBodies);
    CHECK(world.physics().GetNumBodies() == kSlotBodies + 2u);
    CHECK(hasBody(world, kSlotBodies));
    CHECK(hasBody(world, kSlotBodies + 1u));
    CHECK(hasBody(world, kSlotBodies + 2u));
    CHECK_FALSE(hasBody(world, kSlotBodies + 3u));
    CHECK(world.layers().layerCount() == 3u);
    CHECK_FALSE(rig.host.getDiagnostics().streamedSlots().enabled());
    CHECK(rig.linesStartingWith("[SimHost.Stream]").empty());
}

TEST_CASE("JoltStreamedStatics.Reserve.StreamedIdsFollowTheStartStaticsAndAreTheSameInEveryOrder", "[JoltTickWorldHost]")
{
    StreamRig plain(streamConfig(false, 0u));
    StreamRig streamed(streamConfig(false));
    StreamRig reversed(streamConfig(false));
    const uint32_t firstStreamed = kSlotBodies + 3u;

    {
        const JoltWorld& plainWorld = plain.host.stepWorld();
        const JoltWorld& world = streamed.host.stepWorld();
        CHECK(world.reservedStaticFirst() == firstStreamed);
        CHECK(world.reservedStaticCount() == kStreamedSlots * kBodiesPerSlot);
        CHECK(world.physics().GetNumBodies() == plainWorld.physics().GetNumBodies());
        CHECK(hasBody(world, kSlotBodies + 1u));
        CHECK(hasBody(world, kSlotBodies + 2u));
        CHECK_FALSE(hasBody(world, firstStreamed));
        CHECK(streamed.host.getDiagnostics().streamedSlots().firstBodyOf(kSlotB) == firstStreamed + kBodiesPerSlot);
    }

    streamed.host.queueStreamedBatch(kSlotA, chunkAWithProps());
    streamed.host.queueStreamedBatch(kSlotB, chunkB());
    reversed.host.queueStreamedBatch(kSlotB, chunkB());
    reversed.host.queueStreamedBatch(kSlotA, chunkAWithProps());
    for (StreamRig* rig : { &streamed, &reversed })
    {
        auto worldLock = rig->host.lockForStep();
        const StepScope step(rig->host.threadContext());
        rig->host.applyStreamedStatics_Step();
    }

    REQUIRE(streamed.host.threadContext().stepsInline());
    REQUIRE(reversed.host.threadContext().stepsInline());
    for (const uint32_t index : { firstStreamed, firstStreamed + 1u, firstStreamed + kBodiesPerSlot })
    {
        INFO("body index " << index);
        CHECK(hasBody(streamed.host.stepWorld(), index));
        CHECK(hasBody(reversed.host.stepWorld(), index));
    }
    CHECK_FALSE(hasBody(streamed.host.stepWorld(), firstStreamed + 2u));
    CHECK(streamed.host.getDiagnostics().streamedSlots().bodiesIn(kSlotA) == 2u);
    CHECK(reversed.host.getDiagnostics().streamedSlots().bodiesIn(kSlotA) == 2u);
    CHECK(streamed.host.getDiagnostics().streamedSlots().bodiesIn(kSlotB) == 1u);
}

TEST_CASE("JoltStreamedStatics.RuleR.ChunksInsertedAndRemovedBeyondTheGuardKeepEveryTickHashOfTheControl", "[JoltTickWorldHost]")
{
    const Trace control = runScenario(controlEvents());
    REQUIRE(control.positions[kLastTick].x > 100.f);
    REQUIRE(control.positions[kLastTick].y > 0.5f);

    SECTION("(a) each chunk inserted far beyond the guard, chunk A evicted after the capsule left it")
    {
        const Trace candidate = runScenario(candidateA());
        CHECK(firstDifference(control.live, candidate.live) == std::nullopt);
        CHECK(firstDifference(control.bytes, candidate.bytes) == std::nullopt);
    }
    SECTION("(b) the other order, at other ticks")
    {
        const Trace candidate = runScenario(candidateB());
        CHECK(firstDifference(control.live, candidate.live) == std::nullopt);
        CHECK(firstDifference(control.bytes, candidate.bytes) == std::nullopt);
    }
}

TEST_CASE("JoltStreamedStatics.RuleR.ARestoreAndReplayAcrossAnInsertionAndARemovalKeepsTheControlHashes", "[JoltTickWorldHost]")
{
    const Trace control = runScenario(controlEvents());
    const Trace candidate = runScenario(candidateC());
    CHECK(candidate.replayedTicks == 15u + 20u + 17u);
    CHECK(firstDifference(control.live, candidate.live) == std::nullopt);
    CHECK(firstDifference(control.bytes, candidate.bytes) == std::nullopt);
}

TEST_CASE("JoltStreamedStatics.RuleR.ABatchOfAHeightFieldAndTwoMeshPropsStreamsInAndIsEvictedUnderRuleR", "[JoltTickWorldHost]")
{
    const Trace control = runScenario(controlEvents(chunkAWithProps()));
    StreamRig rig(streamConfig(false));
    const Trace candidate = runScenario(candidateA(chunkAWithProps()), streamConfig(false), &rig);
    CHECK(firstDifference(control.live, candidate.live) == std::nullopt);
    CHECK(firstDifference(control.bytes, candidate.bytes) == std::nullopt);

    const std::vector<std::string> lines = rig.linesStartingWith("[SimHost.Stream] slot=0 ");
    REQUIRE(lines.size() == 2u);
    CHECK(lines[0].find(" op=add tick=20 bodies=2") != std::string::npos);
    CHECK(lines[1].find(" op=remove tick=600 bodies=2") != std::string::npos);
    CHECK(rig.host.getDiagnostics().streamedSlots().counts().refused() == 0u);
}

TEST_CASE("JoltStreamedStatics.RuleR.AnInsertionInsideTheGuardOrAnotherBodyIdChangesTheHash", "[JoltTickWorldHost]")
{
    const Trace control = runScenario(controlEvents());
    CHECK(digestOf(control.live) == kControlLiveDigest);

    SECTION("chunk B inserted when the capsule already overlaps its bounds (G = 0)")
    {
        REQUIRE(control.positions[470u].x + 0.42f > 64.f);
        const Trace candidate = runScenario(candidateUnderTheCapsule(470u));
        CHECK(firstDifference(control.bytes, candidate.bytes) == std::optional<SimTick>(470u));
    }
    SECTION("chunk B inserted one tick later, with the capsule over it")
    {
        const Trace candidate = runScenario(candidateUnderTheCapsule(471u));
        CHECK(firstDifference(control.live, candidate.live) == std::optional<SimTick>(471u));
    }
    SECTION("chunks A and B in each other's slots, so their body ids differ")
    {
        const Trace candidate = runScenario(swappedSlots());
        const std::optional<SimTick> first = firstDifference(control.live, candidate.live);
        REQUIRE(first.has_value());
        CHECK(control.positions[*first].x > -1.f);
        CHECK(control.positions[*first].x < 1.f);
    }
}

TEST_CASE("JoltStreamedStatics.Refuse.ABatchNeedingOneBodyMoreThanItsSlotIsRefusedAndCounted", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(false));
    rig.host.queueStreamedBatch(2u, smallFields(kBodiesPerSlot + 1u));
    rig.host.queueStreamedBatch(3u, smallFields(kBodiesPerSlot));
    auto worldLock = rig.host.lockForStep();
    const StepScope step(rig.host.threadContext());
    const uint32_t before = rig.host.stepWorld().physics().GetNumBodies();
    rig.host.applyStreamedStatics_Step();

    const StreamedStaticSlots& slots = rig.host.getDiagnostics().streamedSlots();
    CHECK(slots.counts().of(StreamedStaticOutcome::RefusedTooManyBodies) == 1u);
    CHECK(slots.counts().of(StreamedStaticOutcome::Added) == 1u);
    CHECK_FALSE(slots.loaded(2u));
    CHECK(slots.loaded(3u));
    CHECK(rig.host.stepWorld().physics().GetNumBodies() == before + kBodiesPerSlot);
    CHECK_FALSE(hasBody(rig.host.stepWorld(), slots.firstBodyOf(2u)));
    const std::vector<std::string> lines = rig.linesStartingWith("[SimHost.Stream] slot=2 ");
    REQUIRE(lines.size() == 1u);
    CHECK(lines[0].find(" op=refused tick=0 bodies=4 reason=tooManyBodies") != std::string::npos);
}

TEST_CASE("JoltStreamedStatics.Refuse.ABatchWithAnUndeclaredLayerKeyIsRefused", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(false));
    rig.host.queueStreamedBatch(2u, smallFields(1u, joltTestRig::bit(joltTestRig::kCharacter)));
    auto worldLock = rig.host.lockForStep();
    const StepScope step(rig.host.threadContext());
    const uint32_t before = rig.host.stepWorld().physics().GetNumBodies();
    rig.host.applyStreamedStatics_Step();

    const StreamedStaticSlots& slots = rig.host.getDiagnostics().streamedSlots();
    CHECK(slots.counts().of(StreamedStaticOutcome::RefusedUndeclaredLayer) == 1u);
    CHECK(slots.counts().refused() == 1u);
    CHECK_FALSE(slots.loaded(2u));
    CHECK(rig.host.stepWorld().physics().GetNumBodies() == before);
    const std::vector<std::string> lines = rig.linesStartingWith("[SimHost.Stream] slot=2 ");
    REQUIRE(lines.size() == 1u);
    CHECK(lines[0].find(" op=refused tick=0 bodies=0 reason=undeclaredLayer") != std::string::npos);
}

TEST_CASE("JoltStreamedStatics.Refuse.APhysicsOnlyShapeIsRefused", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(false));
    rig.host.queueStreamedBatch(2u, smallFields(2u), std::vector<uint8_t>{ 0u, 1u });
    rig.host.queueStreamedBatch(3u, smallFields(2u), std::vector<uint8_t>{ 0u, 0u });
    auto worldLock = rig.host.lockForStep();
    const StepScope step(rig.host.threadContext());
    rig.host.applyStreamedStatics_Step();

    const StreamedStaticSlots& slots = rig.host.getDiagnostics().streamedSlots();
    CHECK(slots.counts().of(StreamedStaticOutcome::RefusedPhysicsOnly) == 1u);
    CHECK_FALSE(slots.loaded(2u));
    CHECK(slots.loaded(3u));
    const std::vector<std::string> lines = rig.linesStartingWith("[SimHost.Stream] slot=2 ");
    REQUIRE(lines.size() == 1u);
    CHECK(lines[0].find(" op=refused tick=0 bodies=0 reason=physicsOnly") != std::string::npos);
}

TEST_CASE("JoltStreamedStatics.Shadow.TheShadowWorldFollowsEachChangeTheStepApplied", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(true));
    REQUIRE(rig.host.hasShadowWorld());
    const JoltWorld& shadow = *rig.host.getDiagnostics().shadowWorld();
    const uint32_t first = rig.host.getDiagnostics().streamedSlots().firstBodyOf(kSlotA);
    CHECK(rig.host.getDiagnostics().shadowStreamedSlots().firstBodyOf(kSlotA) == first);

    rig.host.queueStreamedBatch(kSlotA, chunkAWithProps());
    rig.host.queueStreamedBatch(2u, smallFields(kBodiesPerSlot + 1u));
    CHECK_FALSE(hasBody(shadow, first));
    {
        auto worldLock = rig.host.lockForStep();
        const StepScope step(rig.host.threadContext());
        rig.host.applyStreamedStatics_Step();
        CHECK(hasBody(rig.host.stepWorld(), first));
        CHECK(hasBody(rig.host.stepWorld(), first + 1u));
    }
    CHECK_FALSE(hasBody(shadow, first));
    rig.host.restore_GameThread(1u);
    CHECK(hasBody(shadow, first));
    CHECK(hasBody(shadow, first + 1u));
    CHECK(rig.host.getDiagnostics().shadowStreamedSlots().counts().of(StreamedStaticOutcome::RefusedTooManyBodies) == 1u);

    rig.host.queueStreamedRemove(kSlotA);
    {
        auto worldLock = rig.host.lockForStep();
        const StepScope step(rig.host.threadContext());
        rig.host.applyStreamedStatics_Step();
        CHECK_FALSE(hasBody(rig.host.stepWorld(), first));
    }
    CHECK(hasBody(shadow, first));
    rig.host.restore_GameThread(2u);
    CHECK_FALSE(hasBody(shadow, first));
    CHECK(rig.host.getDiagnostics().shadowStreamedSlots().counts().byOutcome
        == rig.host.getDiagnostics().streamedSlots().counts().byOutcome);
    CHECK(rig.linesStartingWith("[SimHost.Stream] slot=").size() == 3u);
}

TEST_CASE("JoltStreamedStatics.Order.ARemoveThenAnAddToOneSlotInOneDrainApplyInQueueOrder", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(false));
    const StaticWorldDescription leaving = chunkA();
    const StaticWorldDescription entering = smallFields(2u);
    const auto drain = [&rig]()
    {
        auto worldLock = rig.host.lockForStep();
        const StepScope step(rig.host.threadContext());
        rig.host.applyStreamedStatics_Step();
    };
    rig.host.queueStreamedBatch(kSlotA, leaving);
    drain();
    rig.host.queueStreamedRemove(kSlotA);
    rig.host.queueStreamedBatch(kSlotA, entering);
    drain();

    const StreamedStaticSlots& slots = rig.host.getDiagnostics().streamedSlots();
    CHECK(slots.loaded(kSlotA));
    CHECK(slots.keyOf(kSlotA) == staticWorldChecksum(entering));
    CHECK(slots.bodiesIn(kSlotA) == 2u);
    CHECK(slots.counts().of(StreamedStaticOutcome::Removed) == 1u);
    CHECK(slots.counts().of(StreamedStaticOutcome::Added) == 2u);
    CHECK(slots.counts().refused() == 0u);
    const std::vector<std::string> lines = rig.linesStartingWith("[SimHost.Stream] slot=0 ");
    REQUIRE(lines.size() == 3u);
    CHECK(lines[1].find(" op=remove ") != std::string::npos);
    CHECK(lines[2].find(" op=add ") != std::string::npos);
}

#if defined(OG_STANDALONE_BUILD) && defined(NDEBUG) && !defined(OG_CHECKS_LIVE)
TEST_CASE("JoltStreamedStatics.Mirror.WithChecksOffAHeldContactRefusalLeavesTheShadowAgreeingWithTheStep", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(true));
    REQUIRE(rig.host.hasShadowWorld());
    const JoltWorld& shadow = *rig.host.getDiagnostics().shadowWorld();
    const StreamedStaticSlots& step = rig.host.getDiagnostics().streamedSlots();
    const StreamedStaticSlots& mirror = rig.host.getDiagnostics().shadowStreamedSlots();
    const uint32_t first = step.firstBodyOf(kSlotA);
    Trace trace;
    trace.live.assign(kLastTick + 1u, 0u);
    trace.bytes.assign(kLastTick + 1u, 0u);
    trace.positions.assign(kLastTick + 1u, glm::vec3(0.f));

    rig.host.queueStreamedBatch(kSlotA, chunkA());
    for (SimTick tick = 1u; tick <= 200u; ++tick)
        stepTick(rig, tick, trace);
    rig.host.restore_GameThread(1u);
    REQUIRE(trace.positions[200u].x > 5.f);
    REQUIRE(hasBody(shadow, first));

    rig.host.queueStreamedRemove(kSlotA);
    stepTick(rig, 201u, trace);
    rig.host.restore_GameThread(2u);
    CHECK(step.counts().of(StreamedStaticOutcome::RefusedHeldContact) == 1u);
    CHECK(step.loaded(kSlotA));
    CHECK(mirror.loaded(kSlotA));
    CHECK(hasBody(shadow, first));
    CHECK(mirror.keyOf(kSlotA) == step.keyOf(kSlotA));

    rig.host.queueStreamedBatch(kSlotA, smallFields(2u));
    stepTick(rig, 202u, trace);
    rig.host.restore_GameThread(3u);
    CHECK(step.counts().of(StreamedStaticOutcome::RefusedSlotOccupied) == 1u);
    CHECK(mirror.counts().byOutcome == step.counts().byOutcome);
    CHECK(mirror.keyOf(kSlotA) == step.keyOf(kSlotA));
    CHECK(mirror.bodiesIn(kSlotA) == step.bodiesIn(kSlotA));
    CHECK(hasBody(shadow, first));
}
#endif

TEST_CASE("JoltStreamedStatics.Hooks.BeforeTickAppliesTheQueuedChangesInsideTheStep", "[JoltTickWorldHost]")
{
    using Doors = StepDoors<NoopDriverDoors, tickDriverFakes::RecordingGame, tickDriverFakes::FakePresenter, StreamHost, FakeEngine>;
    static_assert(TickDriverStreamingWorldHost<StreamHost>);

    const bool authority = GENERATE(false, true);
    StreamRig rig(streamConfig(false));
    stepDriverTestSupport::Events events;
    tickDriverFakes::FakeManager gameManager;
    tickDriverFakes::FakeStorage gameStorage;
    tickDriverFakes::RecordingGame game(events, gameManager, gameStorage);
    tickDriverFakes::FakePresenter presenter(events);
    NoopDriverDoors driverDoors;
    TickDriverStepHooks<Doors> hooks(Doors{ driverDoors, game, presenter, rig.host, rig.engine });

    rig.host.queueStreamedBatch(kSlotB, chunkB());
    auto worldLock = rig.host.lockForStep();
    const StepScope step(rig.host.threadContext());
    const uint32_t first = rig.host.getDiagnostics().streamedSlots().firstBodyOf(kSlotB);
    CHECK_FALSE(hasBody(rig.host.stepWorld(), first));
    hooks.beforeTick(authority ? UpcomingTick{ true, SimTick{ 1u }, 1u } : UpcomingTick{ false, std::nullopt, 1u });
    CHECK(driverDoors.occupancyApplies == 1u);
    CHECK(hasBody(rig.host.stepWorld(), first));
    CHECK(rig.linesStartingWith("[SimHost.Stream] slot=1 ").size() == 1u);
}

TEST_CASE("JoltStreamedStatics.Lines.OneLinePerChangeWithTheBatchChecksumAsItsKey", "[JoltTickWorldHost]")
{
    StreamRig rig(streamConfig(false));
    const StaticWorldDescription batch = chunkB();
    char key[32];
    std::snprintf(key, sizeof(key), "0x%016llx", static_cast<unsigned long long>(staticWorldChecksum(batch)));

    rig.host.queueStreamedBatch(kSlotB, batch);
    rig.host.queueStreamedBatch(kSlotB, batch);
    rig.host.queueStreamedRemove(kSlotB);
    rig.host.queueStreamedRemove(kSlotB);
    rig.host.queueStreamedRemove(kStreamedSlots);
    {
        auto worldLock = rig.host.lockForStep();
        const StepScope step(rig.host.threadContext());
        rig.source.tick = 17u;
        rig.host.applyStreamedStatics_Step();
    }

    const std::vector<std::string> expected{
        "[SimHost.Stream] reserved slots=4 bodiesPerSlot=3 firstBody=11 layerKeys=1 maxBodies=1024",
        std::string("[SimHost.Stream] slot=1 key=") + key + " op=add tick=17 bodies=1",
        std::string("[SimHost.Stream] slot=1 key=") + key + " op=refused tick=17 bodies=0 reason=slotOccupied",
        std::string("[SimHost.Stream] slot=1 key=") + key + " op=remove tick=17 bodies=1",
        "[SimHost.Stream] slot=1 key=0x0000000000000000 op=refused tick=17 bodies=0 reason=slotEmpty",
        "[SimHost.Stream] slot=4 key=0x0000000000000000 op=refused tick=17 bodies=0 reason=slotOutOfRange",
    };
    CHECK(rig.linesStartingWith("[SimHost.Stream]") == expected);
}

TEST_CASE("JoltStreamedStatics.Survey", "[.][JoltStreamedStaticsSurvey]")
{
    const Trace control = runScenario(controlEvents());
    const Trace propsControl = runScenario(controlEvents(chunkAWithProps()));
    struct Row
    {
        const char* name;
        Trace trace;
        const Trace* against;
    };
    std::vector<Row> rows;
    rows.push_back(Row{ "control again", runScenario(controlEvents()), &control });
    rows.push_back(Row{ "(a)", runScenario(candidateA()), &control });
    rows.push_back(Row{ "(b)", runScenario(candidateB()), &control });
    rows.push_back(Row{ "(c)", runScenario(candidateC()), &control });
    rows.push_back(Row{ "props (a)", runScenario(candidateA(chunkAWithProps())), &propsControl });
    for (const SimTick insertAfter : { 469u, 470u, 471u, 472u, 474u, 476u, 480u, 490u })
    {
        static std::vector<std::string> names;
        names.push_back("G = 0, B after tick " + std::to_string(insertAfter));
        rows.push_back(Row{ names.back().c_str(), runScenario(candidateUnderTheCapsule(insertAfter)), &control });
    }
    rows.push_back(Row{ "A and B in swapped slots", runScenario(swappedSlots()), &control });
    for (const Row& row : rows)
    {
        const std::optional<SimTick> live = firstDifference(row.against->live, row.trace.live);
        const std::optional<SimTick> bytes = firstDifference(row.against->bytes, row.trace.bytes);
        std::printf("[StreamSurvey] %-28s liveFirstDiff=%d bytesFirstDiff=%d replayed=%u final=(%.6f %.6f %.6f)\n", row.name,
            live ? int(*live) : -1, bytes ? int(*bytes) : -1, row.trace.replayedTicks, row.trace.positions[kLastTick].x,
            row.trace.positions[kLastTick].y, row.trace.positions[kLastTick].z);
    }
    for (const SimTick tick : { 1u, 100u, 150u, 300u, 469u, 470u, 471u, 472u, 473u, 476u, 480u, 510u, 600u, 760u })
    {
        std::printf("[StreamSurvey] control tick %u position (%.4f %.4f %.4f) live 0x%016llx\n", tick, control.positions[tick].x,
            control.positions[tick].y, control.positions[tick].z, static_cast<unsigned long long>(control.live[tick]));
    }
    std::printf("[StreamSurvey] control live digest 0x%016llx\n", static_cast<unsigned long long>(digestOf(control.live)));
    SUCCEED();
}

TEST_CASE("JoltStreamedStatics.Death.RemovingTheChunkUnderTheCapsuleFiresTheHeldContactCheck", "[.][OGSimDeath]")
{
    StreamRig rig(streamConfig(false));
    Trace trace;
    trace.live.assign(kLastTick + 1u, 0u);
    trace.bytes.assign(kLastTick + 1u, 0u);
    trace.positions.assign(kLastTick + 1u, glm::vec3(0.f));
    rig.host.queueStreamedBatch(kSlotA, chunkA());
    for (SimTick tick = 1u; tick <= 200u; ++tick)
        stepTick(rig, tick, trace);
    REQUIRE(trace.positions[200u].x > 5.f);

    rig.host.queueStreamedRemove(kSlotA);
    stepTick(rig, 201u, trace);
    CHECK(rig.host.getDiagnostics().streamedSlots().counts().of(StreamedStaticOutcome::RefusedHeldContact) == 1u);
    {
        auto worldLock = rig.host.lockForStep();
        const StepScope step(rig.host.threadContext());
        CHECK(rig.host.stepWorld().restoreTick(190u));
    }
    FAIL("removing the chunk under the capsule did NOT fire StreamedStaticSlots' held-contact OG_CHECK (M-2)");
}

#endif

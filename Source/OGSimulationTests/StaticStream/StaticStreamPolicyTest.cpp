// SPDX-License-Identifier: MPL-2.0
#if WITH_LOW_LEVEL_TESTS

#include "catch_amalgamated.hpp"

#include "glm/geometric.hpp"
#include "glm/vec3.hpp"
#include "OGSimulation/HostLog.h"
#include "OGSimulation/StaticBatch.h"
#include "OGSimulation/StaticStreamPolicy.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace
{
    constexpr double kTickSeconds = 1.0 / 60.0;

    StaticStreamGuardInputs brawlerLikeInputs()
    {
        StaticStreamGuardInputs inputs;
        inputs.velocityWriters = { { 1.f, 0.f }, { 8.f, 0.f }, { 20.f, 0.f }, { 17.89f, 0.f }, { 0.f, 20.f } };
        inputs.tickSeconds = kTickSeconds;
        inputs.rollbackWindowTicks = 20u;
        inputs.clientLeadTicks = 3u;
        inputs.inputDelayTicks = 7u;
        inputs.marginTicks = 4u;
        inputs.bodyRadiusMetres = 0.96f;
        return inputs;
    }

    double expectedGuardMetres()
    {
        return std::sqrt(20.0 * 20.0 + 20.0 * 20.0) * kTickSeconds * 47.0 + static_cast<double>(0.96f);
    }

    StaticStreamBatch streamBatch(StaticBatchKey key, glm::vec3 boundsMin, glm::vec3 boundsMax, uint32_t slot)
    {
        StaticStreamBatch batch;
        batch.key = key;
        batch.boundsMin = boundsMin;
        batch.boundsMax = boundsMax;
        batch.slot = slot;
        return batch;
    }

    StaticStreamConfig smallConfig()
    {
        StaticStreamConfig config;
        config.guardMetres = 5.f;
        config.loadRadiusMetres = 60.f;
        config.evictRadiusMetres = 80.f;
        config.evictDelayTicks = 22u;
        config.teleportTargetRadiusMetres = 30.f;
        return config;
    }

    StaticStreamConfig brawlerLikeConfig()
    {
        return staticStreamConfig(staticStreamGuard(brawlerLikeInputs()), 90.5096664f, 64.f, 22u);
    }

    struct WalkFromSpawn
    {
        float lastCleanDistance = 0.f;
        float firstCollisionDistance = -1.f;
        std::vector<StaticStreamCollision> collisions;
        uint32_t counted = 0u;
    };

    WalkFromSpawn walkFromSpawnTarget(const StaticStreamConfig& config, glm::vec3 spawn, glm::vec3 velocity, uint32_t maxTicks)
    {
        const StaticBatchGrid grid{ 0.f, 0.f, 64.f, -50.f, 50.f };
        const GridSlotAssigner slots{ 8u, 0u };
        const std::vector<glm::vec3> targets{ spawn };
        std::vector<glm::vec3> bodies{ spawn };
        StaticStreamPolicy policy(config, 22u);
        WalkFromSpawn walk;
        for (uint32_t tick = 0u; tick < maxTicks; ++tick)
        {
            std::vector<glm::vec3> points = bodies;
            points.insert(points.end(), targets.begin(), targets.end());
            const StaticStreamPlan plan = policy.plan(tick, bodies, targets,
                gridBatchesNear(grid, slots, points, config.loadRadiusMetres));
            for (const StaticStreamBatch& removed : plan.remove)
            {
                policy.recordRemoved(removed);
            }
            for (const StaticStreamBatch& added : plan.add)
            {
                policy.recordAdded(added, tick);
            }
            const float distance = glm::length(bodies[0] - spawn);
            if (!plan.collisions.empty())
            {
                walk.firstCollisionDistance = distance;
                walk.collisions = plan.collisions;
                walk.counted = policy.counts().collisions;
                return walk;
            }
            walk.lastCleanDistance = distance;
            bodies[0] += velocity * (1.f / 60.f);
        }
        return walk;
    }

    bool contains(const std::vector<StaticStreamBatch>& batches, const StaticStreamBatch& batch)
    {
        return std::find(batches.begin(), batches.end(), batch) != batches.end();
    }

    struct Scenario
    {
        StaticStreamConfig config;
        uint32_t tick = 0u;
        std::vector<glm::vec3> bodies;
        std::vector<glm::vec3> targets;
        std::vector<StaticStreamBatch> candidates;
        std::vector<StaticStreamLoaded> loaded;
    };

    std::vector<StaticStreamBatch> candidatesFor(const std::vector<glm::vec3>& bodies, const std::vector<glm::vec3>& targets,
        const std::vector<StaticStreamBatch>& keyed, float radius)
    {
        const StaticBatchGrid grid{ 0.f, 0.f, 64.f, -50.f, 50.f };
        const GridSlotAssigner gridSlots{ 2u, 0u };
        std::vector<glm::vec3> points = bodies;
        points.insert(points.end(), targets.begin(), targets.end());
        std::vector<StaticStreamBatch> candidates = gridBatchesNear(grid, gridSlots, points, radius);
        candidates.insert(candidates.end(), keyed.begin(), keyed.end());
        return candidates;
    }

    Scenario movedScenario(uint32_t seed)
    {
        std::mt19937 random(seed);
        std::uniform_real_distribution<float> across(-220.f, 220.f);
        std::uniform_real_distribution<float> height(-4.f, 4.f);
        std::uniform_real_distribution<float> extent(4.f, 40.f);
        std::uniform_real_distribution<float> step(-150.f, 150.f);

        Scenario scenario;
        scenario.config = StaticStreamConfig{ 23.116f, 113.626f, 177.626f, 22u, 64.f };
        const KeyedSlotAssigner keyedSlots{ 3u, 4u };
        std::vector<StaticStreamBatch> keyed;
        for (uint64_t index = 0u; index < 8u; ++index)
        {
            const glm::vec3 low(across(random), -10.f, across(random));
            const StaticBatchKey key{ 0x1000u + index };
            keyed.push_back(streamBatch(key, low, low + glm::vec3(extent(random), 20.f, extent(random)), keyedSlots.slotOf(key)));
        }
        for (int index = 0; index < 8; ++index)
        {
            scenario.bodies.emplace_back(across(random), height(random), across(random));
        }
        for (int index = 0; index < 2; ++index)
        {
            scenario.targets.emplace_back(across(random), 0.f, across(random));
        }

        StaticStreamPolicy policy(scenario.config, 22u);
        for (uint32_t round = 0u; round < 6u; ++round)
        {
            const uint32_t tick = round * 30u;
            const StaticStreamPlan plan = policy.plan(tick, scenario.bodies, scenario.targets,
                candidatesFor(scenario.bodies, scenario.targets, keyed, scenario.config.loadRadiusMetres));
            for (const StaticStreamBatch& removed : plan.remove)
            {
                policy.recordRemoved(removed);
            }
            for (const StaticStreamBatch& added : plan.add)
            {
                policy.recordAdded(added, tick);
            }
            for (glm::vec3& body : scenario.bodies)
            {
                body.x += step(random);
                body.z += step(random);
            }
        }
        for (glm::vec3& body : scenario.bodies)
        {
            body.x += 260.f;
        }
        scenario.tick = 6u * 30u;
        scenario.candidates = candidatesFor(scenario.bodies, scenario.targets, keyed, scenario.config.loadRadiusMetres);
        scenario.loaded = policy.loaded();
        return scenario;
    }
}

TEST_CASE("StaticStreamPolicy.Guard.VMaxCombinesTheWritersAsAVectorAndGAddsTwiceTheRemoteHorizon", "[StaticGeometry]")
{
    const StaticStreamGuard guard = staticStreamGuard(brawlerLikeInputs());
    CHECK(guard.maxHorizontal == 20.f);
    CHECK(guard.maxVertical == 20.f);
    CHECK(guard.vMax == static_cast<float>(std::sqrt(800.0)));
    CHECK(guard.remoteHorizonTicks == 10u);
    CHECK(guard.guardTicks == 47u);
    CHECK(guard.guardMetres == static_cast<float>(expectedGuardMetres()));

    StaticStreamGuardInputs local = brawlerLikeInputs();
    local.inputDelayTicks = 0u;
    CHECK(staticStreamGuard(local).guardTicks == 33u);

    StaticStreamGuardInputs walkOnly = brawlerLikeInputs();
    walkOnly.velocityWriters = { { 1.f, 0.f } };
    CHECK(staticStreamGuard(walkOnly).vMax == 1.f);

    const StaticStreamConfig config = staticStreamConfig(guard, 90.5096664f, 64.f, 22u);
    HostLine line;
    formatStaticStreamGuardLine(line, guard, config);
    CHECK(line == std::string("[StaticStream.Guard] vMax=28.284 horizontal=20.000 vertical=20.000 tickSeconds=0.016667 window=20 "
        "lead=3 inputDelay=7 margin=4 remoteHorizon=10 guardTicks=47 bodyRadius=0.960 G=23.116 load=113.626 evict=177.626 "
        "target=64.000 evictDelayTicks=22"));
}

TEST_CASE("StaticStreamPolicy.Config.TheEvictDelayIsAtLeastTheRingDepthAndTheRadiiAreOrdered", "[StaticGeometry]")
{
    const StaticStreamGuard guard = staticStreamGuard(brawlerLikeInputs());
    const StaticStreamConfig config = staticStreamConfig(guard, 90.5096664f, 64.f, 22u);
    CHECK(config.evictDelayTicks == 22u);
    CHECK(config.loadRadiusMetres == guard.guardMetres + 90.5096664f);
    CHECK(config.evictRadiusMetres == config.loadRadiusMetres + 64.f);
    CHECK(config.teleportTargetRadiusMetres == 64.f);
    CHECK(checkStaticStreamConfig(config, 22u) == StaticStreamConfigError::None);

    StaticStreamGuard justBelowOneSpan = guard;
    justBelowOneSpan.guardMetres = 63.9f;
    CHECK(staticStreamConfig(justBelowOneSpan, 90.5096664f, 64.f, 22u).teleportTargetRadiusMetres == 64.f);
    StaticStreamGuard oneSpan = guard;
    oneSpan.guardMetres = 64.f;
    CHECK(staticStreamConfig(oneSpan, 90.5096664f, 64.f, 22u).teleportTargetRadiusMetres == 128.f);
    StaticStreamConfig targetAtGuard = config;
    targetAtGuard.teleportTargetRadiusMetres = config.guardMetres;
    CHECK(checkStaticStreamConfig(targetAtGuard, 22u) == StaticStreamConfigError::None);
    StaticStreamConfig targetInside = config;
    targetInside.teleportTargetRadiusMetres = config.guardMetres - 0.001f;
    CHECK(checkStaticStreamConfig(targetInside, 22u) == StaticStreamConfigError::TargetInsideGuard);

    StaticStreamConfig shortDelay = config;
    shortDelay.evictDelayTicks = 21u;
    CHECK(checkStaticStreamConfig(shortDelay, 22u) == StaticStreamConfigError::EvictDelayBelowRingDepth);
    StaticStreamConfig noGuard = config;
    noGuard.guardMetres = 0.f;
    CHECK(checkStaticStreamConfig(noGuard, 22u) == StaticStreamConfigError::NoGuard);
    StaticStreamConfig loadInside = config;
    loadInside.loadRadiusMetres = config.guardMetres;
    CHECK(checkStaticStreamConfig(loadInside, 22u) == StaticStreamConfigError::LoadInsideGuard);
    StaticStreamConfig evictInside = config;
    evictInside.evictRadiusMetres = config.loadRadiusMetres - 1.f;
    CHECK(checkStaticStreamConfig(evictInside, 22u) == StaticStreamConfigError::EvictInsideLoad);
}

TEST_CASE("StaticStreamPolicy.Insert.ABodyAtGMinusEpsilonBlocksAnInsertAndAtGPlusEpsilonAllowsIt", "[StaticGeometry]")
{
    const StaticStreamGuard guard = staticStreamGuard(brawlerLikeInputs());
    const StaticStreamConfig config = staticStreamConfig(guard, 90.5096664f, 64.f, 22u);
    const float g = static_cast<float>(expectedGuardMetres());
    const float epsilon = 0.001f;
    const StaticStreamBatch chunk = streamBatch(gridBatchKey(0, 0), glm::vec3(0.f, -20.f, 0.f), glm::vec3(64.f, 20.f, 64.f), 0u);
    const std::vector<StaticStreamBatch> candidates{ chunk };
    const std::vector<glm::vec3> noTargets;

    SECTION("along x: G - epsilon blocks, and the batch is late")
    {
        StaticStreamPolicy policy(config, 22u);
        const std::vector<glm::vec3> bodies{ glm::vec3(-(g - epsilon), 0.f, 32.f) };
        const StaticStreamPlan plan = policy.plan(100u, bodies, noTargets, candidates);
        CHECK(plan.add.empty());
        REQUIRE(plan.late.size() == 1u);
        CHECK(plan.late[0] == chunk);
        CHECK(policy.counts().late == 1u);
    }
    SECTION("along x: G + epsilon allows the insert")
    {
        StaticStreamPolicy policy(config, 22u);
        const std::vector<glm::vec3> bodies{ glm::vec3(-(g + epsilon), 0.f, 32.f) };
        const StaticStreamPlan plan = policy.plan(100u, bodies, noTargets, candidates);
        REQUIRE(plan.add.size() == 1u);
        CHECK(plan.add[0] == chunk);
        CHECK(plan.late.empty());
        CHECK(policy.counts().late == 0u);
    }
    SECTION("past a corner, in three axes")
    {
        const float axis = 1.f / std::sqrt(3.f);
        for (const float distance : { g - epsilon, g + epsilon })
        {
            const std::vector<glm::vec3> bodies{ glm::vec3(-distance * axis, 20.f + distance * axis, -distance * axis) };
            const StaticStreamPlan plan = staticStream::wanted(config, 100u, bodies, noTargets, candidates, {});
            CHECK(plan.add.size() == (distance > g ? 1u : 0u));
            CHECK(plan.late.size() == (distance > g ? 0u : 1u));
        }
    }
    SECTION("a teleport target inside the batch does not block it")
    {
        const std::vector<glm::vec3> targets{ glm::vec3(32.f, 0.f, 32.f) };
        const std::vector<glm::vec3> bodies{ glm::vec3(-(g + epsilon), 0.f, 32.f) };
        const StaticStreamPlan plan = staticStream::wanted(config, 100u, bodies, targets, candidates, {});
        CHECK(plan.add.size() == 1u);
    }
}

TEST_CASE("StaticStreamPolicy.Wanted.IsIdenticalForTheSamePositionsInAnyBodyOrder", "[StaticGeometry]")
{
    uint32_t adds = 0u;
    uint32_t removes = 0u;
    uint32_t lates = 0u;
    uint32_t collisions = 0u;
    uint32_t multiBodyCandidates = 0u;
    uint32_t compared = 0u;
    for (uint32_t seed = 1u; seed <= 20u; ++seed)
    {
        Scenario scenario = movedScenario(seed);
        const StaticStreamPlan reference = staticStream::wanted(scenario.config, scenario.tick, scenario.bodies, scenario.targets,
            scenario.candidates, scenario.loaded);
        adds += static_cast<uint32_t>(reference.add.size());
        removes += static_cast<uint32_t>(reference.remove.size());
        lates += static_cast<uint32_t>(reference.late.size());
        collisions += static_cast<uint32_t>(reference.collisions.size());
        for (const StaticStreamBatch& candidate : scenario.candidates)
        {
            uint32_t nearBodies = 0u;
            for (const glm::vec3& body : scenario.bodies)
            {
                const float load = scenario.config.loadRadiusMetres;
                nearBodies += staticStreamDistanceSquared(body, candidate) <= load * load ? 1u : 0u;
            }
            multiBodyCandidates += nearBodies >= 2u ? 1u : 0u;
        }

        std::mt19937 random(seed * 7919u);
        for (int round = 0; round < 100; ++round)
        {
            std::shuffle(scenario.bodies.begin(), scenario.bodies.end(), random);
            std::shuffle(scenario.targets.begin(), scenario.targets.end(), random);
            std::shuffle(scenario.candidates.begin(), scenario.candidates.end(), random);
            std::shuffle(scenario.loaded.begin(), scenario.loaded.end(), random);
            const StaticStreamPlan shuffled = staticStream::wanted(scenario.config, scenario.tick, scenario.bodies,
                scenario.targets, scenario.candidates, scenario.loaded);
            INFO("seed " << seed << " round " << round);
            REQUIRE(shuffled == reference);
            ++compared;
        }
    }
    CHECK(compared == 2000u);
    CHECK(adds > 0u);
    CHECK(removes > 0u);
    CHECK(lates > 0u);
    CHECK(collisions > 0u);
    CHECK(multiBodyCandidates > 0u);
}

TEST_CASE("StaticStreamPolicy.Collision.AKeyedSlotCollisionIsRefusedAndCounted", "[StaticGeometry]")
{
    const KeyedSlotAssigner slots{ 4u, 64u };
    const StaticBatchKey nearKey{ 1000u };
    StaticBatchKey farKey{ 1001u };
    while (slots.slotOf(farKey) != slots.slotOf(nearKey))
    {
        ++farKey.value;
    }
    const uint32_t slot = slots.slotOf(nearKey);
    REQUIRE(slot >= 64u);
    REQUIRE(slot < 68u);
    const StaticStreamBatch nearBatch = streamBatch(nearKey, glm::vec3(10.f, -5.f, 10.f), glm::vec3(20.f, 5.f, 20.f), slot);
    const StaticStreamBatch farBatch = streamBatch(farKey, glm::vec3(40.f, -5.f, 40.f), glm::vec3(50.f, 5.f, 50.f), slot);
    const std::vector<StaticStreamBatch> candidates{ farBatch, nearBatch };
    const std::vector<glm::vec3> noTargets;
    const std::vector<glm::vec3> atOrigin{ glm::vec3(0.f) };
    const std::vector<glm::vec3> awayFromFar{ glm::vec3(-25.f, 0.f, -25.f) };

    StaticStreamPolicy policy(smallConfig(), 22u);
    const StaticStreamPlan first = policy.plan(10u, atOrigin, noTargets, candidates);
    REQUIRE(first.add.size() == 1u);
    CHECK(first.add[0] == nearBatch);
    REQUIRE(first.collisions.size() == 1u);
    CHECK(first.collisions[0].refused == farBatch);
    CHECK(first.collisions[0].holder == nearKey);
    CHECK(policy.counts().collisions == 1u);

    const StaticStreamPlan again = policy.plan(11u, atOrigin, noTargets, candidates);
    CHECK(again == first);
    CHECK(policy.counts().collisions == 1u);

    policy.recordAdded(nearBatch, 11u);
    const StaticStreamPlan held = policy.plan(12u, atOrigin, noTargets, candidates);
    CHECK(held.add.empty());
    REQUIRE(held.collisions.size() == 1u);
    CHECK(held.collisions[0].refused == farBatch);
    CHECK(held.collisions[0].holder == nearKey);
    CHECK(policy.counts().collisions == 1u);

    const StaticStreamPlan apart = policy.plan(13u, awayFromFar, noTargets, candidates);
    CHECK(apart.collisions.empty());
    CHECK(apart.remove.empty());
    CHECK(policy.counts().collisions == 1u);

    const StaticStreamPlan back = policy.plan(14u, atOrigin, noTargets, candidates);
    CHECK(back.collisions.size() == 1u);
    CHECK(policy.counts().collisions == 2u);
}

TEST_CASE("StaticStreamPolicy.Collision.TwoGridCellsKApartShareASlotAndTheFartherIsRefused", "[StaticGeometry]")
{
    const StaticBatchGrid grid{ 0.f, 0.f, 64.f, -50.f, 50.f };
    const GridSlotAssigner slots{ 2u, 0u };
    const StaticStreamBatch cell0 = grid.batch(0, 0, slots);
    const StaticStreamBatch cell2 = grid.batch(2, 0, slots);
    REQUIRE(cell0.slot == cell2.slot);
    const std::vector<glm::vec3> bodies{ glm::vec3(-30.f, 0.f, 32.f), glm::vec3(200.f, 0.f, 32.f) };
    const std::vector<StaticStreamBatch> candidates{ cell0, cell2 };
    const StaticStreamPlan plan = staticStream::wanted(smallConfig(), 50u, bodies, {}, candidates, {});
    REQUIRE(plan.add.size() == 1u);
    CHECK(plan.add[0] == cell2);
    REQUIRE(plan.collisions.size() == 1u);
    CHECK(plan.collisions[0].refused == cell0);
    CHECK(plan.collisions[0].holder == cell2.key);
}

TEST_CASE("StaticStreamPolicy.Slots.GridSlotsAreTheMathematicalModAndKeyedSlotsArePinned", "[StaticGeometry]")
{
    const GridSlotAssigner grid{ 8u, 0u };
    CHECK(grid.slotCount() == 64u);
    CHECK(grid.slotOf(0, 0) == 0u);
    CHECK(grid.slotOf(-1, 0) == 7u);
    CHECK(grid.slotOf(0, -1) == 56u);
    CHECK(grid.slotOf(-9, -1) == 63u);
    CHECK(grid.slotOf(8, 8) == 0u);
    CHECK(grid.slotOf(13, -3) == 5u + 8u * 5u);
    CHECK(grid.slotOf(gridBatchKey(-1, 0)) == 7u);
    const GridSlotAssigner offset{ 2u, 10u };
    CHECK(offset.slotOf(-1, -1) == 13u);

    const KeyedSlotAssigner keyed{ 16u, 64u };
    CHECK(keyed.slotCount() == 16u);
    CHECK(keyed.slotOf(StaticBatchKey{ 0u }) == 64u);
    CHECK(keyed.slotOf(StaticBatchKey{ 1u }) == 64u + static_cast<uint32_t>(0x5692161d100b05e5ull % 16u));
    CHECK(keyed.slotOf(gridBatchKey(1, 2)) == 64u + static_cast<uint32_t>(0xf2c6924e7dfed23eull % 16u));
}

TEST_CASE("StaticStreamPolicy.Evict.ABatchLeavesOnlyBeyondTheEvictRadiusAndAfterTheEvictDelay", "[StaticGeometry]")
{
    const StaticStreamBatch chunk = streamBatch(gridBatchKey(0, 0), glm::vec3(0.f, -20.f, 0.f), glm::vec3(64.f, 20.f, 64.f), 0u);
    const std::vector<StaticStreamBatch> none;
    const std::vector<glm::vec3> noTargets;
    const std::vector<glm::vec3> onTheEdge{ glm::vec3(-3.f, 0.f, 32.f) };
    const std::vector<glm::vec3> farAway{ glm::vec3(-200.f, 0.f, 32.f) };
    const std::vector<glm::vec3> insideEvict{ glm::vec3(-70.f, 0.f, 32.f) };

    StaticStreamPolicy policy(smallConfig(), 22u);
    policy.recordAdded(chunk, 50u);
    CHECK(policy.plan(100u, onTheEdge, noTargets, none).remove.empty());
    REQUIRE(policy.loaded().size() == 1u);
    CHECK(policy.loaded()[0].lastNearTick == 100u);
    CHECK(policy.plan(101u, farAway, noTargets, none).remove.empty());
    CHECK(policy.plan(121u, farAway, noTargets, none).remove.empty());
    CHECK(policy.plan(300u, insideEvict, noTargets, none).remove.empty());
    const StaticStreamPlan leaving = policy.plan(122u + 300u, farAway, noTargets, none);
    REQUIRE(leaving.remove.size() == 1u);
    CHECK(leaving.remove[0] == chunk);
    policy.recordRemoved(chunk);
    CHECK(policy.loaded().empty());
    CHECK(policy.counts().removed == 1u);

    StaticStreamPolicy delayed(smallConfig(), 22u);
    delayed.recordAdded(chunk, 50u);
    CHECK(delayed.plan(100u, onTheEdge, noTargets, none).remove.empty());
    CHECK(delayed.plan(121u, farAway, noTargets, none).remove.empty());
    CHECK(delayed.plan(122u, farAway, noTargets, none).remove.size() == 1u);
}

TEST_CASE("StaticStreamPolicy.Teleport.ATeleportTargetsBatchIsWantedWithoutABodyAndNeverEvicted", "[StaticGeometry]")
{
    const StaticStreamBatch spawnChunk = streamBatch(gridBatchKey(0, 0), glm::vec3(0.f, -20.f, 0.f), glm::vec3(64.f, 20.f, 64.f), 0u);
    const std::vector<StaticStreamBatch> candidates{ spawnChunk };
    const std::vector<glm::vec3> targets{ glm::vec3(32.f, 0.f, 32.f) };
    const std::vector<glm::vec3> noBodies;
    const std::vector<glm::vec3> farAway{ glm::vec3(5000.f, 0.f, 5000.f) };

    StaticStreamPolicy policy(smallConfig(), 22u);
    const StaticStreamPlan start = policy.plan(0u, noBodies, targets, candidates);
    REQUIRE(start.add.size() == 1u);
    CHECK(start.add[0] == spawnChunk);
    policy.recordAdded(spawnChunk, 0u);
    CHECK(policy.plan(100000u, farAway, targets, {}).remove.empty());
    CHECK(policy.plan(100000u, farAway, {}, {}).remove.size() == 1u);
}

TEST_CASE("StaticStreamPolicy.Teleport.ATargetWantsAndHoldsOnlyTheBatchesWithinItsOwnRadius", "[StaticGeometry]")
{
    const std::vector<glm::vec3> targets{ glm::vec3(32.f, 0.f, 32.f) };
    const std::vector<glm::vec3> noBodies;

    SECTION("a batch 40 m from a 30 m target is neither wanted by it nor held by it once its body has left")
    {
        const StaticStreamBatch spawnChunk = streamBatch(gridBatchKey(0, 0), glm::vec3(0.f, -20.f, 0.f), glm::vec3(64.f, 20.f, 64.f), 0u);
        const StaticStreamBatch beyond = streamBatch(gridBatchKey(1, 0), glm::vec3(72.f, -20.f, 0.f), glm::vec3(136.f, 20.f, 64.f), 1u);
        const std::vector<StaticStreamBatch> candidates{ spawnChunk, beyond };
        StaticStreamPolicy policy(smallConfig(), 22u);
        const StaticStreamPlan start = policy.plan(0u, noBodies, targets, candidates);
        REQUIRE(start.add.size() == 1u);
        CHECK(start.add[0] == spawnChunk);
        policy.recordAdded(spawnChunk, 0u);
        const std::vector<glm::vec3> atTheSpawn{ glm::vec3(32.f, 0.f, 32.f) };
        const StaticStreamPlan walkIn = policy.plan(1u, atTheSpawn, targets, candidates);
        REQUIRE(walkIn.add.size() == 1u);
        CHECK(walkIn.add[0] == beyond);
        policy.recordAdded(beyond, 1u);
        const std::vector<glm::vec3> gone{ glm::vec3(5000.f, 0.f, 5000.f) };
        const StaticStreamPlan leaving = policy.plan(200u, gone, targets, {});
        REQUIRE(leaving.remove.size() == 1u);
        CHECK(leaving.remove[0] == beyond);
    }
    SECTION("the example config: a spawn target at a cell centre holds 9 grid slots once its body has gone")
    {
        const StaticStreamConfig config = brawlerLikeConfig();
        const StaticBatchGrid grid{ 0.f, 0.f, 64.f, -50.f, 50.f };
        const GridSlotAssigner slots{ 8u, 0u };
        StaticStreamPolicy policy(config, 22u);
        std::vector<glm::vec3> bodies{ targets[0] };
        for (uint32_t tick = 0u; tick < 200u; ++tick)
        {
            std::vector<glm::vec3> points = bodies;
            points.insert(points.end(), targets.begin(), targets.end());
            const StaticStreamPlan plan = policy.plan(tick, bodies, targets,
                gridBatchesNear(grid, slots, points, config.loadRadiusMetres));
            for (const StaticStreamBatch& removed : plan.remove)
            {
                policy.recordRemoved(removed);
            }
            for (const StaticStreamBatch& added : plan.add)
            {
                policy.recordAdded(added, tick);
            }
            if (tick == 10u)
            {
                bodies[0] = glm::vec3(5000.f, 0.f, 5000.f);
            }
        }
        uint32_t heldNearTheSpawn = 0u;
        for (const StaticStreamLoaded& entry : policy.loaded())
        {
            heldNearTheSpawn += staticStreamDistanceSquared(targets[0], entry.batch) <= 1000.f * 1000.f ? 1u : 0u;
        }
        CHECK(heldNearTheSpawn == 9u);
    }
}

TEST_CASE("StaticStreamPolicy.Collision.ABodyWalkingFromItsSpawnTargetFirstCollidesWhereItsLoadRadiusMeetsTheTargetsRing", "[StaticGeometry]")
{
    const StaticStreamConfig config = brawlerLikeConfig();
    CHECK(config.teleportTargetRadiusMetres == 64.f);
    const glm::vec3 spawn(32.f, 0.f, 32.f);
    const float step = 8.f / 60.f;
    const float expected = 7.f * 64.f - config.loadRadiusMetres - spawn.x;
    const WalkFromSpawn walk = walkFromSpawnTarget(config, spawn, glm::vec3(8.f, 0.f, 0.f), 60u * 60u);
    INFO("expected " << expected << " last clean " << walk.lastCleanDistance << " first collision " << walk.firstCollisionDistance);
    CHECK(expected > 302.3f);
    CHECK(expected < 302.4f);
    CHECK(walk.lastCleanDistance < expected);
    REQUIRE(walk.firstCollisionDistance >= expected);
    CHECK(walk.firstCollisionDistance < expected + step);
    REQUIRE(walk.collisions.size() == 1u);
    CHECK(walk.collisions[0].refused.key == gridBatchKey(7, 0));
    CHECK(walk.collisions[0].refused.slot == 7u);
    CHECK(walk.collisions[0].holder == gridBatchKey(-1, 0));
    CHECK(walk.counted == 1u);
}

TEST_CASE("StaticStreamPolicy.Toroidal.TheRemovalThatFreesASlotAndTheAddThatReusesItComeInOnePlan", "[StaticGeometry]")
{
    const StaticBatchGrid grid{ 0.f, 0.f, 64.f, -50.f, 50.f };
    const GridSlotAssigner slots{ 2u, 0u };
    const StaticStreamBatch cell0 = grid.batch(0, 0, slots);
    const StaticStreamBatch cell2 = grid.batch(2, 0, slots);
    const std::vector<StaticStreamLoaded> loaded{ StaticStreamLoaded{ cell0, 0u } };
    const std::vector<glm::vec3> bodies{ glm::vec3(200.f, 0.f, 32.f) };
    const std::vector<StaticStreamBatch> candidates{ cell2 };
    const StaticStreamPlan plan = staticStream::wanted(smallConfig(), 100u, bodies, {}, candidates, loaded);
    REQUIRE(plan.remove.size() == 1u);
    CHECK(plan.remove[0] == cell0);
    REQUIRE(plan.add.size() == 1u);
    CHECK(plan.add[0] == cell2);
    CHECK(plan.collisions.empty());

    const StaticStreamPlan early = staticStream::wanted(smallConfig(), 21u, bodies, {}, candidates, loaded);
    CHECK(early.remove.empty());
    CHECK(early.add.empty());
    CHECK(early.collisions.empty());
}

TEST_CASE("StaticStreamPolicy.Grid.BatchesNearAPointAreTheCellsWithinTheRadiusOnce", "[StaticGeometry]")
{
    const StaticBatchGrid grid{ -32.f, 0.f, 64.f, -50.f, 50.f };
    const GridSlotAssigner slots{ 8u, 0u };
    const std::vector<glm::vec3> points{ glm::vec3(0.f, 0.f, 10.f), glm::vec3(1.f, 0.f, 10.f) };
    const std::vector<StaticStreamBatch> found = gridBatchesNear(grid, slots, points, 20.f);
    REQUIRE(found.size() == 2u);
    CHECK(found[0] == grid.batch(0, 0, slots));
    CHECK(found[1] == grid.batch(0, -1, slots));
    CHECK(found[0].boundsMin == glm::vec3(-32.f, -50.f, 0.f));
    CHECK(found[0].boundsMax == glm::vec3(32.f, 50.f, 64.f));
    CHECK(found[1].slot == 56u);
}

#endif

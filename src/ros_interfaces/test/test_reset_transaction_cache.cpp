#include "ros_interfaces/reset_transaction_cache.hpp"

#include <gtest/gtest.h>

namespace {

using Cache = ros_interfaces::ResetTransactionCache;
using Request = Cache::Request;
using Response = Cache::Response;

Request makeRequest(
  const std::uint64_t requester, const std::uint64_t tx_id, const std::uint64_t target_epoch)
{
  Request req;
  req.requester_instance_id = requester;
  req.transaction_id = tx_id;
  req.target_epoch = target_epoch;
  req.reason = "unit_test";
  return req;
}

}  // namespace

TEST(ResetTransactionCache, RejectsZeroIdentifiersAndStaleTargetEpoch)
{
  Cache cache(4);
  Response resp;

  EXPECT_EQ(cache.begin(makeRequest(0, 1, 1), 0, &resp), Cache::BeginResult::Responded);
  EXPECT_EQ(resp.outcome, Response::REJECTED);

  EXPECT_EQ(cache.begin(makeRequest(10, 0, 1), 0, &resp), Cache::BeginResult::Responded);
  EXPECT_EQ(resp.outcome, Response::REJECTED);

  EXPECT_EQ(cache.begin(makeRequest(10, 1, 0), 0, &resp), Cache::BeginResult::Responded);
  EXPECT_EQ(resp.outcome, Response::REJECTED);

  EXPECT_EQ(cache.begin(makeRequest(10, 1, 2), 2, &resp), Cache::BeginResult::Responded);
  EXPECT_EQ(resp.outcome, Response::REJECTED);
  EXPECT_EQ(resp.current_epoch, 2U);
}

TEST(ResetTransactionCache, IdempotentReplayAndGenerationIncrement)
{
  Cache cache(4);
  const Request req = makeRequest(42, 7, 1);
  Response resp;

  EXPECT_EQ(cache.begin(req, 0, &resp), Cache::BeginResult::Execute);
  EXPECT_EQ(resp.outcome, Response::IN_PROGRESS);
  EXPECT_NE(cache.frontendInstanceId(), 0U);

  // Duplicate poll while active returns IN_PROGRESS.
  Response poll_resp;
  EXPECT_EQ(cache.begin(req, 0, &poll_resp), Cache::BeginResult::Responded);
  EXPECT_EQ(poll_resp.outcome, Response::IN_PROGRESS);

  // Concurrent distinct transaction is rejected while active.
  Response concurrent_resp;
  EXPECT_EQ(cache.begin(makeRequest(42, 8, 1), 0, &concurrent_resp), Cache::BeginResult::Responded);
  EXPECT_EQ(concurrent_resp.outcome, Response::REJECTED);

  // Finish transaction.
  Response result;
  result.outcome = Response::COMPLETED;
  result.current_epoch = 1;
  result.boundary_stamp.sec = 123;
  result.boundary_stamp.nanosec = 456000000;
  result.message = "clean reset ok";
  Response finished;
  cache.finish(req, result, &finished);
  EXPECT_EQ(finished.outcome, Response::COMPLETED);
  EXPECT_EQ(finished.current_epoch, 1U);
  EXPECT_EQ(finished.reset_generation, 1U);
  EXPECT_EQ(finished.boundary_stamp.sec, 123);

  // Idempotent replay returns cached COMPLETED result even after epoch has moved on.
  Response replay;
  EXPECT_EQ(cache.begin(req, 5, &replay), Cache::BeginResult::Responded);
  EXPECT_EQ(replay.outcome, Response::COMPLETED);
  EXPECT_EQ(replay.current_epoch, 1U);
  EXPECT_EQ(replay.reset_generation, 1U);
  EXPECT_EQ(replay.boundary_stamp.sec, 123);

  // Reusing the same idempotency key with a different target epoch is rejected.
  Response mismatch;
  EXPECT_EQ(cache.begin(makeRequest(42, 7, 2), 1, &mismatch), Cache::BeginResult::Responded);
  EXPECT_EQ(mismatch.outcome, Response::REJECTED);
}

TEST(ResetTransactionCache, BoundedCapacityEvictsOldestCompleted)
{
  Cache cache(2);
  for (std::uint64_t i = 1; i <= 3; ++i) {
    const Request req = makeRequest(99, i, i);
    Response resp;
    ASSERT_EQ(cache.begin(req, i - 1, &resp), Cache::BeginResult::Execute);
    Response res;
    res.outcome = Response::COMPLETED;
    res.current_epoch = i;
    res.message = "done";
    cache.finish(req, res, &resp);
    EXPECT_EQ(resp.reset_generation, i);
  }

  // Transaction 3 is still cached and replays cleanly.
  Response replay3;
  EXPECT_EQ(cache.begin(makeRequest(99, 3, 3), 3, &replay3), Cache::BeginResult::Responded);
  EXPECT_EQ(replay3.outcome, Response::COMPLETED);
  EXPECT_EQ(replay3.reset_generation, 3U);

  // Transaction 1 was evicted and is now rejected as stale against current_epoch=3.
  Response stale1;
  EXPECT_EQ(cache.begin(makeRequest(99, 1, 1), 3, &stale1), Cache::BeginResult::Responded);
  EXPECT_EQ(stale1.outcome, Response::REJECTED);
}

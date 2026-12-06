/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_REGULATOR_H
#define _PIE_REGULATOR_H

#include <stdint.h>

/*
 * callPlatformFunction(kPieRegulatorGetVoltage, false, node, &microvolts,
 * NULL, NULL) on the RK817 service, in thread context. node is the
 * regulator's device-tree node, retained. microvolts is a uint32_t.
 */
#define kPieRegulatorGetVoltage "PieRegulatorGetVoltage"

/*
 * callPlatformFunction(kPieRegulatorVote, false, node, &request, client,
 * &result) on the RK817 service, in thread context. node is the
 * regulator's device-tree node and client the caller's IOService, both
 * retained. Set request.version and request.size first.
 */
#define kPieRegulatorVote "PieRegulatorVote"
#define kPieRegulatorVoteVersion 1U

enum {
    kPieRegulatorVoteObserve = 0,
    kPieRegulatorVoteCreate = 1,
    kPieRegulatorVoteUpdate = 2,
    kPieRegulatorVoteRelease = 3,
    kPieRegulatorVoteQuiesced = 1U << 0,
    kPieRegulatorVoteFixedBaseline = 1U << 0,
    kPieRegulatorVoteReadback = 1U << 1,
    kPieRegulatorVoteOrphaned = 1U << 2,
    kPieRegulatorVoteFaulted = 1U << 3,
};

struct PieRegulatorVoteRequest {
    uint32_t version, size, operation, flags;
    uint32_t minimum_microvolt, maximum_microvolt;
    uint64_t token, generation;
    uint64_t reserved[2];
};

struct PieRegulatorVoteResult {
    uint32_t version, size, flags, active_votes;
    uint32_t baseline_microvolt, current_microvolt;
    uint32_t minimum_microvolt, maximum_microvolt;
    uint32_t orphaned_votes, settle_microseconds;
    uint64_t token, generation, observed_ns, baseline_observed_ns;
};

#endif

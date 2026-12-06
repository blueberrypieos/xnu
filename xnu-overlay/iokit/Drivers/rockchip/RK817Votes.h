/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_RK817_VOTES_H
#define _PIE_RK817_VOTES_H

#include <stdint.h>
#include "PieRegulator.h"

#define RK817_VOTES_MAX 16U

struct RK817VoteEntry {
    uint64_t token, generation;
    uint32_t minimum, maximum;
    bool orphaned;
};

struct RK817VoteTable {
    struct RK817VoteEntry entries[RK817_VOTES_MAX];
    uint64_t serial;
    uint32_t baseline;
    bool faulted;
};

static inline bool
RK817VoteRequestValid(const struct PieRegulatorVoteRequest *request)
{
    if (request->version != kPieRegulatorVoteVersion || request->size != sizeof(*request) ||
        request->reserved[0] != 0 || request->reserved[1] != 0) return false;
    switch (request->operation) {
    case kPieRegulatorVoteObserve:
        return request->flags == 0 && request->minimum_microvolt == 0 && request->maximum_microvolt == 0 &&
            ((request->token == 0 && request->generation == 0) ||
            (request->token != 0 && request->generation != 0));
    case kPieRegulatorVoteCreate:
        return request->flags == 0 && request->minimum_microvolt != 0 &&
            request->maximum_microvolt >= request->minimum_microvolt &&
            request->token == 0 && request->generation == 0;
    case kPieRegulatorVoteUpdate:
        return request->flags == 0 && request->minimum_microvolt != 0 &&
            request->maximum_microvolt >= request->minimum_microvolt &&
            request->token != 0 && request->generation != 0;
    case kPieRegulatorVoteRelease:
        return request->flags == kPieRegulatorVoteQuiesced && request->minimum_microvolt == 0 &&
            request->maximum_microvolt == 0 && request->token != 0 && request->generation != 0;
    default:
        return false;
    }
}

static inline bool
RK817VoteObserve(struct RK817VoteTable *table, uint32_t observed, uint32_t minimum, uint32_t maximum)
{
    if (table->faulted) return false;
    if (observed == 0 || minimum == 0 || maximum < minimum || observed < minimum || observed > maximum)
        table->faulted = true;
    else if (table->baseline == 0) table->baseline = observed;
    else if (table->baseline != observed) table->faulted = true;
    return !table->faulted;
}

static inline bool
RK817VoteInterval(const struct RK817VoteTable *table, unsigned replace,
    uint32_t minimum, uint32_t maximum, uint32_t *low, uint32_t *high)
{
    if (table->baseline == 0 || minimum == 0 || maximum < minimum)
        return false;
    uint32_t a = table->baseline, b = table->baseline;
    for (unsigned i = 0; i < RK817_VOTES_MAX; ++i) {
        if (i == replace || table->entries[i].token == 0) continue;
        if (table->entries[i].minimum > a) a = table->entries[i].minimum;
        if (table->entries[i].maximum < b) b = table->entries[i].maximum;
    }
    if (minimum > a) a = minimum;
    if (maximum < b) b = maximum;
    *low = a;
    *high = b;
    return a <= b;
}

static inline bool
RK817VoteNext(struct RK817VoteTable *table, uint64_t *serial)
{
    if (table->serial == UINT64_MAX) return false;
    *serial = ++table->serial;
    return true;
}

enum RK817VoteStatus {
    RK817VoteOK, RK817VoteBadArgument, RK817VoteNotFound,
    RK817VoteConflict, RK817VoteNoSpace, RK817VoteStale,
};

static inline enum RK817VoteStatus
RK817VoteChange(struct RK817VoteTable *table, unsigned *slot,
    const struct PieRegulatorVoteRequest *request)
{
    if (!RK817VoteRequestValid(request)) return RK817VoteBadArgument;
    unsigned index = RK817_VOTES_MAX;
    if (request->operation == kPieRegulatorVoteCreate) {
        if (request->token != 0 || request->generation != 0 || request->flags != 0)
            return RK817VoteBadArgument;
        for (unsigned i = 0; i < RK817_VOTES_MAX; ++i)
            if (table->entries[i].token == 0) { index = i; break; }
        if (index == RK817_VOTES_MAX) return RK817VoteNoSpace;
    } else if (request->operation == kPieRegulatorVoteUpdate ||
        request->operation == kPieRegulatorVoteRelease) {
        for (unsigned i = 0; i < RK817_VOTES_MAX; ++i)
            if (table->entries[i].token == request->token && request->token != 0) { index = i; break; }
        if (index == RK817_VOTES_MAX) return RK817VoteNotFound;
        if (request->generation != table->entries[index].generation) return RK817VoteStale;
        if (request->operation == kPieRegulatorVoteRelease) {
            if (request->flags != kPieRegulatorVoteQuiesced ||
                request->minimum_microvolt != 0 || request->maximum_microvolt != 0)
                return RK817VoteBadArgument;
        } else if (request->flags != 0 || table->entries[index].orphaned) {
            return RK817VoteBadArgument;
        }
    } else return RK817VoteBadArgument;
    if (request->operation != kPieRegulatorVoteRelease) {
        uint32_t low = 0, high = 0;
        if (!RK817VoteInterval(table, index, request->minimum_microvolt,
            request->maximum_microvolt, &low, &high)) return RK817VoteConflict;
    }
    if (request->operation == kPieRegulatorVoteRelease) {
        table->entries[index] = RK817VoteEntry{};
        *slot = index;
        return RK817VoteOK;
    }
    uint64_t serial;
    if (!RK817VoteNext(table, &serial)) return RK817VoteNoSpace;
    if (request->operation == kPieRegulatorVoteCreate) table->entries[index].token = serial;
    table->entries[index].generation = serial;
    table->entries[index].minimum = request->minimum_microvolt;
    table->entries[index].maximum = request->maximum_microvolt;
    *slot = index;
    return RK817VoteOK;
}

#endif

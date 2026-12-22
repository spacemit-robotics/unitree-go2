// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "follow_association.hpp"
#include <cassert>

using go2::follow::Person;
using go2::follow::depth_match;

int main() {
    // Two people cross. One wide detection at depth exposure time splits into two
    // disjoint RGB boxes. Both have IoU 0.5 with the same historical detection.
    const Person left{{0, 0, 50, 100}, .9F, {}, {}};
    const Person right{{50, 0, 50, 100}, .8F, {}, {}};
    const Person third{{180, 0, 40, 100}, .9F, {}, {}};
    const std::vector<Person> merged{{{0, 0, 100, 100}, .9F, {}, {}}, third};
    const std::vector<Person> split{left, right, third};
    for (const auto& frame : {split, std::vector<Person>{right, left, third}}) {
        assert(!depth_match(frame[0], frame, merged));
        assert(!depth_match(frame[1], frame, merged));
        assert(!depth_match(merged[0], merged, frame));
        assert(depth_match(frame[2], frame, merged) == &merged[1]);
        const auto* match = depth_match(frame[0], frame, split);
        assert(match && match->box == frame[0].box);
    }
}

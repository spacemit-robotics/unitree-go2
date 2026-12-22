// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_EIS_WARP_HPP
#define FOLLOW_EIS_WARP_HPP

#include <array>
#include <memory>

namespace go2::preview {

using WarpGrid = std::array<std::array<float, 2>, 41 * 26>;

class Warp {
public:
    Warp();
    ~Warp();
    void render(int input_fd, int output_fd, int stride, int crop, const WarpGrid& grid);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace go2::preview
#endif  // FOLLOW_EIS_WARP_HPP

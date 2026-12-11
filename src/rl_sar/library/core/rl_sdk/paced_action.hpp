/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef PACED_ACTION_HPP
#define PACED_ACTION_HPP

#include <cmath>
#include <stdexcept>
#include <vector>

// Joint-target smoothing of robot_lab's paced Go2 policies (PacedJointPositionAction).
// While any command component exceeds the threshold, the applied action moves only alpha of the way from the
// previous applied action to the policy request; at stop the request is applied directly. The result is also the
// "actions" observation of the next step, exactly as in training.
inline std::vector<float> PacedAction(const std::vector<float> &previous, const std::vector<float> &requested,
                                      const std::vector<float> &command, float alpha, float threshold)
{
    if (previous.size() != requested.size())
    {
        throw std::invalid_argument("PacedAction: previous and requested actions differ in size");
    }
    bool moving = false;
    for (float c : command)
    {
        moving = moving || std::fabs(c) > threshold;
    }
    if (!moving)
    {
        return requested;
    }
    std::vector<float> applied(requested.size());
    for (size_t i = 0; i < requested.size(); ++i)
    {
        applied[i] = previous[i] + alpha * (requested[i] - previous[i]);  // torch.lerp for alpha < 0.5
    }
    return applied;
}

#endif // PACED_ACTION_HPP

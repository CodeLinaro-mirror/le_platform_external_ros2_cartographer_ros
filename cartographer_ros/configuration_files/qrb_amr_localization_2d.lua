-- Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
-- SPDX-License-Identifier: BSD-3-Clause-Clear

include "qrb_amr_mapping_2d.lua"

TRAJECTORY_BUILDER.pure_localization_trimmer = {
    max_submaps_to_keep = 3,
}
POSE_GRAPH.optimize_every_n_nodes = 60

return options
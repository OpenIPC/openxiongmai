/* SPDX-License-Identifier: MIT */
/* Tunings captured with a DVP sensor beside the MIPI one (board.c's
 * dvp_pair), which tools/xmv200-tunings puts in their family's file apart
 * from the registry's sensors: a layout takes one only for the MIPI sensor
 * beside a sensor marked dvp. */
#include "sns_tuning.h"

extern const struct xmv200_sns_tuning xmv200_tuning_sc2336_x2wq2;

const struct xmv200_sns xmv200_dvp_pairs[] = {
    /* the X2-WQ2's wide lens, beside its zoom lens on DVP */
    {0xcb3a, "SC2336", &xmv200_tuning_sc2336_x2wq2},
};
const int xmv200_n_dvp_pairs = sizeof(xmv200_dvp_pairs) / sizeof(xmv200_dvp_pairs[0]);

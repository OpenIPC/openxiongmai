/* SPDX-License-Identifier: MIT */
/* Tunings for a MIPI sensor beside a DVP one (board.c's dvp_pair),
 * captured that way or derived from such a capture, which
 * tools/xmv200-tunings puts in their family's file apart from the
 * registry's sensors: a layout takes one only for the MIPI sensor beside a
 * sensor marked dvp. */
#include "sns_tuning.h"

extern const struct xmv200_sns_tuning xmv200_tuning_sc2336_x2wq2;
extern const struct xmv200_sns_tuning xmv200_tuning_sc2336p_dvp_pair;
extern const struct xmv200_sns_tuning xmv200_tuning_mis2009_x6weq2;
extern const struct xmv200_sns_tuning xmv200_tuning_sc2331;

const struct xmv200_sns xmv200_dvp_pairs[] = {
    /* the X2-WQ2's wide lens, beside its zoom lens on DVP */
    {0xcb3a, "SC2336", &xmv200_tuning_sc2336_x2wq2},
    /* an SC2336P on one MIPI lane beside a DVP one (the IPG-X6C-WEQ's):
     * derived, tools/xmv200-capture/derive_pair.py */
    {0x9b3a, "SC2336P", &xmv200_tuning_sc2336p_dvp_pair},
    /* the IPG-X6-WEQ2's MIPI lens (OpenIPC/majestic#496) */
    {0x2008, "MIS2009", &xmv200_tuning_mis2009_x6weq2},
    /* an SC2331 on one MIPI lane beside a DVP one (OpenIPC/openxiongmai#177):
     * the sensor's own tuning, which was captured that way. The X6C-WEQ's
     * firmware runs its second SC2331 on DVP */
    {0xcb5c, "SC2331", &xmv200_tuning_sc2331},
};
const int xmv200_n_dvp_pairs = sizeof(xmv200_dvp_pairs) / sizeof(xmv200_dvp_pairs[0]);

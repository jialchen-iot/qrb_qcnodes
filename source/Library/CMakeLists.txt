# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# One add_subdirectory() per sensor or platform interface wrapper. Keeping each
# wrapper behind its own target is what lets the nodes be unit tested against
# mocks instead of real hardware.

add_subdirectory(LidarIface)

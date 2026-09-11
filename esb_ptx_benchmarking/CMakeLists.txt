#
# Copyright (c) 2018 Nordic Semiconductor
#
# SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
#
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(esb_ptx)

FILE(GLOB app_sources src/*.c)
# NORDIC SDK APP START
target_sources(app PRIVATE ${app_sources})
# NORDIC SDK APP END

# Wire format shared by the PTX and PRX benchmark firmware and by the host
# bridge in bench_host/.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../shared)

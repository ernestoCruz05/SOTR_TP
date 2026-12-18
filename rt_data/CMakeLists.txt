cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(rt_data)

target_sources(app PRIVATE src/main.c src/sampling.c src/tx.c src/filter.c src/io.c src/uart.c src/load.c src/stats.c src/events.c)

# SPDX-License-Identifier: GPL-3.0-only
# Supplemental capture SRAM assertions. Keep the standard ESP-IDF linker script.
Import("env")
env.AppendUnique(LINKFLAGS=["-Wl,-T,extras/sram_guard.ld"])

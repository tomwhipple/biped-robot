# Pure: no IDF dependency, libm only (host/ compiles it as-is). Nothing in main/ requires this component, so
# the image links none of it until the control loop calls walkref::tick (docs/design-v6/2026-12-24-walk-ref-firmware.md).
idf_component_register(SRCS "walkref.cpp" INCLUDE_DIRS "include")
# One IEEE operation per float statement, as the host build that the golden traces check (firmware/host:
# -ffp-contract=off): GCC's default -ffp-contract=fast fuses a*b+c into madd.s / msub.s on the ESP32 (51 of
# them in walkref.o) and rounds differently from the host-verified port.
target_compile_options(${COMPONENT_LIB} PRIVATE -ffp-contract=off)

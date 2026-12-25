# Pure: no IDF dependency, libm only (host/ compiles it as-is). Nothing in main/ requires this component, so
# the image links none of it until the control loop calls walkref::tick (docs/design-v6/2026-12-24-walk-ref-firmware.md).
idf_component_register(SRCS "walkref.cpp" INCLUDE_DIRS "include")

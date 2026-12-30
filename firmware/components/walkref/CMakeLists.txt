# Pure: no IDF dependency, libm only (host/ compiles it as-is). main/ calls it only in a build whose policy
# was trained around the reference (walkref/deployed.h kFitted); every other image links none of it. deployed.h
# reads obs/, which its one user, main/, requires: requiring it here as well would move obs on the link line
# and so change every other image by a few relaxed calls.
idf_component_register(SRCS "walkref.cpp" "player.cpp" INCLUDE_DIRS "include")
# One IEEE operation per float statement, as the host build that the golden traces check (firmware/host:
# -ffp-contract=off): GCC's default -ffp-contract=fast fuses a*b+c into madd.s / msub.s on the ESP32 (51 of
# them in walkref.o) and rounds differently from the host-verified port.
target_compile_options(${COMPONENT_LIB} PRIVATE -ffp-contract=off)

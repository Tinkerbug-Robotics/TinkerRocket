# Header-only no-op stand-in for the private TR_FlightStabilization submodule.
# See TR_FlightStabilization.h in this directory for rationale.
#
# This component exposes the same include path (`#include <TR_FlightStabilization.h>`)
# as the real TR_FlightStabilization submodule, so consumer code compiles unchanged.
# The flight_computer project's CMakeLists.txt picks one or the other via
# EXCLUDE_COMPONENTS at configure time.
idf_component_register(INCLUDE_DIRS ".")

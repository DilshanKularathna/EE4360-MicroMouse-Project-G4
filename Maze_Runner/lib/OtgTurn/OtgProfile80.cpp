// The duty-80 profile (OtgTurnConfig80.h), whatever OTG_PROFILE the build uses.
// Must be compiled on its own: the profile is picked before OtgTurnConfig.h is included.
#undef OTG_PROFILE
#define OTG_PROFILE 80
#include "OtgParamsFill.h"

OtgParams otgParams80() { return otgParamsFromConfig(); }

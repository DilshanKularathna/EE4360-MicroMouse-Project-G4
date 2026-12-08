// The duty-70 profile (OtgTurnConfig70.h), whatever OTG_PROFILE the build uses.
// Must be compiled on its own: the profile is picked before OtgTurnConfig.h is included.
#undef OTG_PROFILE
#define OTG_PROFILE 70
#include "OtgParamsFill.h"

OtgParams otgParams70() { return otgParamsFromConfig(); }

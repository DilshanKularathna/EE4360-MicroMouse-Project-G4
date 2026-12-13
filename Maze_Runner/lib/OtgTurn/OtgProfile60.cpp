// The duty-60 profile (OtgTurnConfig60.h), whatever OTG_PROFILE the build uses.
// Must be compiled on its own: the profile is picked before OtgTurnConfig.h is included.
#undef OTG_PROFILE
#define OTG_PROFILE 60
#include "OtgParamsFill.h"

OtgParams otgParams60() { return otgParamsFromConfig(); }

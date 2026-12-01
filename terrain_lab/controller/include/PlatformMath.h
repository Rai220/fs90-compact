#pragma once
#ifdef TERRAIN_BROWSER_MATH
// The browser provides these elementary functions. The state machine, estimator and IK are compiled C++.
extern "C" { float sinf(float); float cosf(float); float tanf(float); float atan2f(float,float);
float acosf(float); float hypotf(float,float); float fmodf(float,float); }
inline float floorf(float x){return __builtin_floorf(x);}
inline float sqrtf(float x){return __builtin_sqrtf(x);}
inline float fabsf(float x){return __builtin_fabsf(x);}
inline float fmaxf(float a,float b){return a>b?a:b;}
#else
#include <cmath>
#endif

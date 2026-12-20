#pragma once

namespace rog_map {

// Live cloud endpoints and foreground lookups must quantize the same float product.
// The caller must ensure the resulting global index is representable as an int.
inline int posAxisToGlobalIndexF(float pos, float res_inv) noexcept
{
#ifdef ORIGIN_AT_CENTER
  return static_cast<int>(res_inv * pos + ((pos > 0.0f) ? 0.5f : (pos < 0.0f ? -0.5f : 0.0f)));
#else
  const float s = pos * res_inv;
  const int i = static_cast<int>(s);
  return (s < static_cast<float>(i)) ? (i - 1) : i;
#endif
}

}  // namespace rog_map

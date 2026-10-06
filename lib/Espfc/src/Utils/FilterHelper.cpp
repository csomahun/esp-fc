#include "FilterHelper.h"
#include "MemoryHelper.h"

namespace Espfc {

namespace Utils {

float FAST_CODE_ATTR applyFilter(Filter& filter, float sample)
{
  return filter.update(sample);
}

VectorFloat FAST_CODE_ATTR applyFilterTimed(Filter filters[3], const VectorFloat& samples, float dt)
{
  return VectorFloat(filters[0].updateTimed(samples.x,dt), filters[1].updateTimed(samples.y,dt), filters[2].updateTimed(samples.z,dt));
}

VectorFloat FAST_CODE_ATTR applyFilter(Filter filters[3], const VectorFloat& samples)
{
  VectorFloat result;
  result.x = filters[0].update(samples.x);
  result.y = filters[1].update(samples.y);
  result.z = filters[2].update(samples.z);
  return result;
}

}

}

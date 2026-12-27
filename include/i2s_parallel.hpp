#pragma once

#if SOC_GDMA_SUPPORTED
#include <i2s_parallel_GDMA.hpp>
#else
#include <i2s_parallel_NoGDMA.hpp>
#endif // SOC_GDMA_SUPPORTED

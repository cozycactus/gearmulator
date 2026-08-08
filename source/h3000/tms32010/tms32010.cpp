#include "tms32010.h"

// Wrapper is header-only; this TU keeps the library non-header-only for CMake
// and ensures tms32010_core.cpp symbols stay linked via the static lib.
namespace h3000
{
	namespace
	{
		[[maybe_unused]] const bool g_tms32010Tu = true;
	}
}

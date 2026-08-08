// ReSharper disable once CppUnusedIncludeDirective
#include "client/plugin.h"

#include "h3Lib/device.h"

synthLib::Device* createBridgeDevice(const synthLib::DeviceCreateParams& _params)
{
	auto* device = new h3Lib::Device(_params);
	if (!device->bootFromSearchPath(108))
	{
		delete device;
		return nullptr;
	}
	return device;
}

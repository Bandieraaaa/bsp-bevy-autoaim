// Standard XRobot 1.0.1 BSP entry connecting to bevy_robomaster_simulator.
// Manage modules with `xrobot module add/remove`, `xrobot setup`, and `xrobot gen`.

#include <cstdio>
#include <cstdlib>

#include "BevySimBridge.hpp"
#include "libxr.hpp"
#include "ramfs.hpp"
#include "xrobot_main.hpp"

int main(int, char**)
{
  LibXR::PlatformInit();

  LibXR::Assert::RegisterFatalErrorCallback(LibXR::Assert::FatalCallback::Create(
      [](bool, void*, const char*, uint32_t)
      {
        std::fflush(stdout);
        std::_Exit(EXIT_FAILURE);
      },
      static_cast<void*>(nullptr)));

  static LibXR::RamFS ramfs;
  static BevyBridge::BevySimBridge bevy_sim;

  XR_REGISTER(ramfs, LibXR::RamFS);
  XR_REGISTER(bevy_sim, BevyBridge::BevySimBridge);
  XROBOT_MAIN();
}

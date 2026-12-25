// Standard XRobot 1.0.1 BSP entry connecting to bevy_robomaster_simulator via Bandieraaaa/BevyBridge.
// Manage modules with `xrobot module add/remove`, `xrobot setup`, and `xrobot gen`.

#include <cstdio>
#include <cstdlib>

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

  XR_REGISTER(ramfs, LibXR::RamFS);
  XROBOT_MAIN();
}

// Minimal Linux LibXR bridge shell connecting to bevy_robomaster_simulator via talos-ipc.

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "libxr.hpp"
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

  XRobotMain();
}

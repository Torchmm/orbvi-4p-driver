#pragma once
#include <windows.h>
#include <filesystem>
namespace orbvi::app {
struct WindowOptions {
  bool demo = false;
  std::filesystem::path smoke_directory;
  std::filesystem::path screenshot;
};
int run_window(HINSTANCE, int show_command, const WindowOptions&);
}

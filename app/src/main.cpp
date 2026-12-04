#include "window.hpp"
#include <shellapi.h>
#include <exception>

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int show_command) {
  SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
  int count = 0;
  LPWSTR* args = CommandLineToArgvW(GetCommandLineW(), &count);
  orbvi::app::WindowOptions options;
  bool hidden = false;
  for (int i = 1; args && i < count; ++i) {
    const std::wstring arg(args[i]);
    if (arg == L"--demo") options.demo = true;
    else if ((arg == L"--smoke" || arg == L"--screenshot") && i + 1 < count) {
      if (arg == L"--smoke") { options.smoke_directory = args[++i]; options.demo = true; hidden = true; }
      else options.screenshot = args[++i];
    } else if (arg == L"--hidden") hidden = true;
    else {
      LocalFree(args);
      MessageBoxW(nullptr, L"用法：OrbviControl.exe [--demo] [--smoke 目录] [--screenshot 窗口.png] [--hidden]", L"ORBVI · 命令行参数", MB_OK | MB_ICONINFORMATION);
      return 2;
    }
  }
  if (args) LocalFree(args);
  if (hidden) show_command = SW_HIDE;
  try { return orbvi::app::run_window(instance, show_command, options); }
  catch (const std::exception&) {
    if (show_command != SW_HIDE) MessageBoxW(nullptr, L"程序初始化失败，请检查输出目录权限与 Windows 媒体组件。", L"ORBVI", MB_ICONERROR);
    return 3;
  }
}

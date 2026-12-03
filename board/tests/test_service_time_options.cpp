// Compiled with the actual production parser and help by the native runner.
#include <cassert>
#include <sstream>
#include <initializer_list>
Options parse(std::initializer_list<const char*> arguments) {
  std::vector<std::string> storage;
  for (const auto argument : arguments) storage.emplace_back(argument);
  std::vector<char*> argv;
  for (auto& argument : storage) argv.push_back(argument.data());
  return parse_options(static_cast<int>(argv.size()), argv.data());
}
int main() {
  const auto defaults = parse({"service", "--producer", "/unused/producer"});
  assert(defaults.producer_trigger_frequency_hz == 10);
  assert(parse({"service", "--producer", "/unused/producer", "--producer-trigger-frequency-hz", "20"}).producer_trigger_frequency_hz == 20);
  assert(defaults.producer_time_authority == "external-pps-uart");
  assert(defaults.producer_time_capture_uncertainty_ns == 1000000);
  const auto custom = parse({"service", "--producer", "/unused/producer", "--producer-time-pps-assert", "/tmp/pps/assert", "--producer-time-refid", ".EXT.", "--producer-image-transport", "nv12-bulk"});
  assert(custom.producer_time_pps_assert == "/tmp/pps/assert");
  assert(custom.producer_time_refid == ".EXT.");
  assert(custom.producer_image_transport == "nv12-bulk");
  bool rejected = false;
  try { parse({"service", "--producer", "/unused/producer", "--producer-time-authority", "trusted-gnss"}); }
  catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);
  const auto trusted = parse({"service", "--producer", "/unused/producer", "--producer-time-authority", "trusted-gnss", "--producer-time-capture-uncertainty-ns", "4000"});
  assert(trusted.producer_time_capture_uncertainty_ns == 4000);
  std::ostringstream help; usage(help, "service");
  assert(help.str().find("--producer-time-pps-assert") != std::string::npos);
  assert(help.str().find("--producer-time-refid") != std::string::npos);
  std::cout << "PASS: service time defaults, explicit trust, custom paths and discoverable help\n";
}

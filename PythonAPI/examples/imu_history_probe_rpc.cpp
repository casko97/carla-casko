// Narrow diagnostic RPC client; does not restore sensor RNG or queued data.
#include <carla/rpc/Response.h>
#include <carla/rpc/Metadata.h>
#include <rpc/client.h>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>
int main(int argc, char **argv) {
  if (argc != 10) {
    std::cerr << "usage: imu_history_probe_rpc PORT SENSOR_ID OLD_X OLD_Y OLD_Z LAST_X LAST_Y LAST_Z DT\n";
    return 2;
  }
  try {
    auto port = std::stoul(argv[1]);
    auto id = std::stoul(argv[2]);
    if (!port || port > 65535 || !id || id > UINT32_MAX) return 2;
    std::vector<float> values;
    for (int i = 3; i < 10; ++i) {
      const float value = std::stof(argv[i]);
      if (!std::isfinite(value)) return 2;
      values.push_back(value);
    }
    rpc::client client("127.0.0.1", static_cast<uint16_t>(port));
    client.set_timeout(30000);
    auto result = client.call("seed_imu_location_history_probe", carla::rpc::Metadata::MakeSync(),
                              static_cast<uint32_t>(id), values).as<carla::rpc::Response<bool>>();
    if (result.HasError()) { std::cerr << result.GetError().What() << '\n'; return 3; }
    return result.Get() ? 0 : 1;
  } catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 3; }
}

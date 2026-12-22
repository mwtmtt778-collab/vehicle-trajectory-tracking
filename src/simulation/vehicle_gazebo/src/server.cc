#include <gz/sim/Server.hh>
using namespace ignition::gazebo;
int main(){
  ServerConfig config;
  config.SetSdfFile("eight.sdf");
  Server server(config);
  server.SetUpdatePeriod(std::chrono::nanoseconds(0));

  return server.Run(true,70000,false) ? 0 : 1;
}

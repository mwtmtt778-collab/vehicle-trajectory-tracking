#include <gz/sim/Server.hh>
using namespace ignition::gazebo;
int main(){
  ServerConfig config;
  config.SetSdfFile("eight.sdf");
  Server server(config);
  server.SetUpdatePeriod(std::chrono::nanoseconds(0));

  // The step driver exits on stdin EOF. Manual sessions have no lap time limit.
  return server.Run(true,0,false) ? 0 : 1;
}

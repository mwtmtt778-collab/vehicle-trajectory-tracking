#include <gz/sim/Server.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <algorithm>
#include <iostream>
#include <iomanip>
using namespace ignition::gazebo;
struct Driver : System, ISystemPreUpdate {
  Joint wheel[2], steer[2];
  Entity car = kNullEntity;
  double rate[2]{}, target[2]{};
  int count = 0;
  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (!car) {
      car = ecm.EntityByComponents(components::Model(), components::Name("fr07"));
      if(!car) throw std::runtime_error("Missing fr07 model");
      for(int i=0;i<2;i++){
        std::string side = i ? "right":"left";
        wheel[i] = Joint(Model(car).JointByName(ecm,"rear_"+side));
        steer[i] = Joint(Model(car).JointByName(ecm,"steer_"+side));
        steer[i].EnablePositionCheck(ecm);
      }
    }
    double angle[2]{};
    for(int i=0;i<2;i++){
      auto p = steer[i].Position(ecm);
      if(p && !p->empty()) angle[i]=p->at(0);
    }
    if(count++ % 10 == 0){
      auto p = ecm.Component<components::Pose>(car)->Data();
      std::cout << std::setprecision(14) << "STATE " << p.Pos().X() << " " << p.Pos().Y()
                << " " << p.Pos().Z() << " " << p.Rot().Yaw() << " " << angle[0]
                << " " << angle[1] << std::endl;
      if(!(std::cin >> rate[0] >> rate[1] >> target[0] >> target[1])) std::exit(0);
    }
    for(int i=0;i<2;i++){
      wheel[i].SetVelocity(ecm,{rate[i]});
      steer[i].SetVelocity(ecm,{std::clamp((target[i]-angle[i])/.08,-2.,2.)});
    }
  }
};
#include <ignition/plugin/Register.hh>
IGNITION_ADD_PLUGIN(Driver, ignition::gazebo::System, ignition::gazebo::ISystemPreUpdate)

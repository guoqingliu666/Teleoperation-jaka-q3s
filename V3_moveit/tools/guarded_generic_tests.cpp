// 使用真实 GenericSystem 内存接口和生产 GuardedGenericSystem；不创建 ROS 节点或调用 SDK。
#include "../src/v3_moveit/cpp/guarded_generic_system.cpp"
#include <iostream>

namespace {
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
void require(bool condition,const char* message) {
  if(!condition)throw std::runtime_error(message);
}

void run_case(const std::string& audit,bool strict,int before_rejection,int after_rejection) {
  v3_moveit::GuardedGenericSystem system;
  hardware_interface::HardwareComponentInterfaceParams params;
  auto& info=params.hardware_info;
  info.name="guarded_memory_test";info.type="system";
  info.hardware_parameters={{"allow_hardware","false"},{"strict",strict?"true":"false"},
                            {"audit_path",audit},{"calculate_dynamics","true"}};
  for(int i=0;i<6;++i){
    hardware_interface::ComponentInfo joint;
    joint.name="joint_"+std::to_string(i+1);joint.type="joint";
    hardware_interface::InterfaceInfo position;position.name="position";position.initial_value="0";
    hardware_interface::InterfaceInfo velocity;velocity.name="velocity";velocity.initial_value="0";
    joint.command_interfaces={position};joint.state_interfaces={position,velocity};
    info.joints.push_back(joint);
    info.hardware_parameters["lower_"+std::to_string(i)]="-6.28";
    info.hardware_parameters["upper_"+std::to_string(i)]="6.28";
  }
  require(system.on_init(params)==Callback::SUCCESS,"init failed");
  system.on_export_state_interfaces();system.on_export_command_interfaces();
  require(system.on_configure(rclcpp_lifecycle::State())==Callback::SUCCESS,"configure failed");
  for(int i=1;i<=6;++i)system.set_command("joint_"+std::to_string(i)+"/position",0.);
  auto write=[&](int tick){return system.write(rclcpp::Time(tick*8000000LL),rclcpp::Duration(0,8000000));};
  // 超过旧版 30000 次上限后依旧接受合法静止指令；不必真实等待四分钟。
  for(int tick=0;tick<before_rejection;++tick)require(write(tick)==Result::OK,"legal write rejected after audit wrap");
  system.set_command("joint_1/position",.2);
  require(write(before_rejection)==(strict?Result::ERROR:Result::OK),"guard failed to reject a large jump");
  system.set_command("joint_1/position",0.);
  for(int tick=1;tick<=after_rejection;++tick)
    require(write(before_rejection+tick)==(strict?Result::ERROR:Result::OK),"fault latch changed after audit wrap");
}
}

int main(int argc,char** argv) {
  try {
    require(argc==2,"usage: guarded_generic_tests OUTPUT_DIRECTORY");
    const std::filesystem::path out=argv[1];std::filesystem::create_directories(out);
    run_case((out/"strict.jsonl").string(),true,30020,30020);
    run_case((out/"audit_only.jsonl").string(),false,5,30020);
    std::cout<<"PASS: production fake Guard accepts > 30000 simulated 8 ms ticks, rejects unsafe target, retains strict fault after ring wrap; no wall-clock endurance test or SDK calls\n";
    return 0;
  }catch(const std::exception& error){std::cerr<<"FAIL: "<<error.what()<<'\n';return 1;}
}

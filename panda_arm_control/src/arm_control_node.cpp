#include <rclcpp/rclcpp.hpp>
#if __has_include(<moveit/move_group_interface/move_group_interface.hpp>)
#include <moveit/move_group_interface/move_group_interface.hpp>
#else
#include <moveit/move_group_interface/move_group_interface.h>
#endif
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <panda_arm_control/srv/move_to_pose.hpp>
#include <panda_arm_control/srv/move_to_joints.hpp>
#include <panda_arm_control/srv/move_cartesian.hpp>
#include <panda_arm_control/srv/set_gripper.hpp>
#include <panda_arm_control/srv/get_current_pose.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <vector>
using MGI = moveit::planning_interface::MoveGroupInterface;
using namespace panda_arm_control::srv;

// One service callback at a time; the other executor threads receive MoveIt responses.
class ArmControl {
  rclcpp::Node::SharedPtr node_;
  MGI arm_, hand_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Service<MoveToPose>::SharedPtr pose_;
  rclcpp::Service<MoveToJoints>::SharedPtr joints_;
  rclcpp::Service<MoveCartesian>::SharedPtr cart_;
  rclcpp::Service<SetGripper>::SharedPtr grip_;
  rclcpp::Service<GetCurrentPose>::SharedPtr current_;
  template<class Error> static bool ok(const Error & result) { return static_cast<bool>(result); }
  static void speed(MGI &g, double s) {
    if (!std::isfinite(s) || s <= 0 || s > 1) throw std::runtime_error("velocity_scale must be in (0,1]");
    g.setMaxVelocityScalingFactor(s); g.setMaxAccelerationScalingFactor(s);
    g.setStartStateToCurrentState();
  }
  template<class Response, class F> void run(Response &r, F f) {
    try { r.success=f(); r.message=r.success ? "OK" : "MoveIt plan/execution failed"; }
    catch(const std::exception &e) { r.success=false; r.message=e.what(); }
    RCLCPP_INFO(node_->get_logger(), "%s", r.message.c_str());
  }
  // Jazzy builds may expose the newer overload or the older jump-threshold overload.
  template<class G> static auto cart_path(G &g, const std::vector<geometry_msgs::msg::Pose> &p,
      double step, moveit_msgs::msg::RobotTrajectory &t, int)
      -> decltype(g.computeCartesianPath(p,step,t,true)) {
    return g.computeCartesianPath(p,step,t,true);
  }
  template<class G> static auto cart_path(G &g, const std::vector<geometry_msgs::msg::Pose> &p,
      double step, moveit_msgs::msg::RobotTrajectory &t, long)
      -> decltype(g.computeCartesianPath(p,step,0.0,t,true)) {
    return g.computeCartesianPath(p,step,0.0,t,true);
  }
  static bool move(MGI &g) { MGI::Plan p; return ok(g.plan(p)) && ok(g.execute(p)); }
public:
  explicit ArmControl(rclcpp::Node::SharedPtr n): node_(n), arm_(n,"fer_arm"), hand_(n,"fer_hand") {
    arm_.setPoseReferenceFrame("base"); arm_.setEndEffectorLink("fer_hand_tcp");
    arm_.setPlanningTime(8.0); arm_.setNumPlanningAttempts(4);
    arm_.setGoalPositionTolerance(0.00005); arm_.setGoalOrientationTolerance(0.001);
    hand_.setGoalJointTolerance(0.0002);
    group_=n->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    pose_=n->create_service<MoveToPose>("/panda/move_to_pose", [this](const std::shared_ptr<MoveToPose::Request> q, std::shared_ptr<MoveToPose::Response> r){
      run(*r,[&]{ speed(arm_,q->velocity_scale); arm_.clearPoseTargets();
        if(!arm_.setPoseTarget(q->target)) return false;
        bool result=move(arm_); arm_.clearPoseTargets(); return result; });
    },rmw_qos_profile_services_default,group_);
    joints_=n->create_service<MoveToJoints>("/panda/move_to_joints", [this](const std::shared_ptr<MoveToJoints::Request> q, std::shared_ptr<MoveToJoints::Response> r){
      run(*r,[&]{ speed(arm_,q->velocity_scale); arm_.clearPoseTargets();
        if(q->positions.size()!=7 || !arm_.setJointValueTarget(q->positions)) return false; return move(arm_); });
    },rmw_qos_profile_services_default,group_);
    grip_=n->create_service<SetGripper>("/panda/set_gripper", [this](const std::shared_ptr<SetGripper::Request> q, std::shared_ptr<SetGripper::Response> r){
      run(*r,[&]{ if(!std::isfinite(q->width)||q->width<0||q->width>0.08) throw std::runtime_error("width must be 0..0.08 m");
        speed(hand_,0.15); if(!hand_.setJointValueTarget(std::vector<double>{q->width/2})) return false; return move(hand_); });
    },rmw_qos_profile_services_default,group_);
    current_=n->create_service<GetCurrentPose>("/panda/get_current_pose", [this](const std::shared_ptr<GetCurrentPose::Request>, std::shared_ptr<GetCurrentPose::Response> r){
      run(*r,[&]{ if(!arm_.getCurrentState(3.0)) throw std::runtime_error("No current joint state"); r->pose=arm_.getCurrentPose(); return true; });
    },rmw_qos_profile_services_default,group_);
    cart_=n->create_service<MoveCartesian>("/panda/move_cartesian", [this](const std::shared_ptr<MoveCartesian::Request> q, std::shared_ptr<MoveCartesian::Response> r){
      run(*r,[&]{
        auto d=q->displacement; double length=std::sqrt(d.x*d.x+d.y*d.y+d.z*d.z);
        if(!std::isfinite(length)||length<=0||length>0.3||!std::isfinite(q->speed)||q->speed<=0||q->speed>0.1||!std::isfinite(q->step)||q->step<=0||q->step>0.01) throw std::runtime_error("Invalid Cartesian length/speed/step");
        if(!arm_.getCurrentState(3.0)) throw std::runtime_error("No current joint state");
        speed(arm_,0.1); arm_.clearPoseTargets();
        auto p=arm_.getCurrentPose().pose; p.position.x+=d.x; p.position.y+=d.y; p.position.z+=d.z;
        moveit_msgs::msg::RobotTrajectory traj;
        // Self-collision checking stays enabled. Simulator-only fixtures are not in MoveIt's scene.
        r->fraction=cart_path(arm_,std::vector<geometry_msgs::msg::Pose>{p},q->step,traj,0);
        auto &points=traj.joint_trajectory.points;
        if(r->fraction<0.999999||points.size()<2) throw std::runtime_error("Incomplete Cartesian path; nothing executed");
        // Reject discontinuous IK solutions before execution.
        for(size_t i=1;i<points.size();++i) for(size_t j=0;j<points[i].positions.size();++j)
          if(std::abs(points[i].positions[j]-points[i-1].positions[j])>0.15) throw std::runtime_error("Cartesian IK jump; nothing executed");
        double duration=rclcpp::Duration(points.back().time_from_start).seconds();
        if(duration<=0) throw std::runtime_error("Cartesian trajectory has no valid timing");
        double factor=std::max(1.0,length/(q->speed*duration));
        for(auto &pt:points){
          pt.time_from_start=rclcpp::Duration::from_seconds(rclcpp::Duration(pt.time_from_start).seconds()*factor);
          for(auto &v:pt.velocities) v/=factor;
          for(auto &a:pt.accelerations) a/=(factor*factor);
        }
        return ok(arm_.execute(traj));
      });
    },rmw_qos_profile_services_default,group_);
    RCLCPP_INFO(n->get_logger(),"Panda control services ready");
  }
};
int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  auto node=rclcpp::Node::make_shared("panda_arm_control",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),4);
  executor.add_node(node);
  std::thread spin([&]{executor.spin();});
  int result=0;
  try { ArmControl control(node); spin.join(); }
  catch(const std::exception &e){RCLCPP_ERROR(node->get_logger(),"%s",e.what()); result=1; executor.cancel(); if(spin.joinable()) spin.join();}
  rclcpp::shutdown(); return result;
}

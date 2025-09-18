#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include <moveit_visual_tools/moveit_visual_tools.h>


static const rclcpp::Logger LOGGER = rclcpp::get_logger("move_group_tutorial");

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("move_group_tutorial", node_options);


    // BEGIN_TUTORIAL
    // Single thread executor, to get current state of the robot 

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread([&executor]() { executor.spin(); }).detach();

    //In moveit2, operates on set of joints called "planning group" and
    //stores them in an object called "JointModelGroup"

    static const std::string PLANNING_GROUP = "panda_arm";  

    //The MoveGroupInterface class, is setup for the planning group which we are planning to control
    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);

    //PlanningSceneInterface class, is used to add or remove virtual
    //objects in the world surrounding the robot

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface; 

    //We use pointers to refer to the planning group for improved performance

    const moveit::core::JointModelGroup* joint_model_group =
        move_group.getCurrentState()->getJointModelGroup(PLANNING_GROUP);


    //VISUALIZATION

    namespace rvt = rviz_visual_tools; 
    moveit_visual_tools::MoveItVisualTools visual_tools(node, "panda_link0", "move_group_tutorial",
                                                    move_group.getRobotModel());

    visual_tools.deleteAllMarkers(); //clear all old markers
    visual_tools.loadRemoteControl(); //load remote control
    
    Eigen::Isometry3d text_pose=Eigen::Isometry3d::Identity();
    text_pose.translation().z()=1.0;

    visual_tools.publishText(text_pose,"MoveGroupInterface showcase",rvt::WHITE,rvt::XLARGE);

    visual_tools.trigger(); //send commands to RViz


    RCLCPP_INFO(LOGGER, "Reference frame: %s", move_group.getPlanningFrame().c_str());
    RCLCPP_INFO(LOGGER, "End effector link: %s", move_group.getEndEffectorLink().c_str());

    RCLCPP_INFO(LOGGER,"Available Planning Groups:");
    std::copy(move_group.getJointModelGroupNames().begin(),
                move_group.getJointModelGroupNames().end(),
                std::ostream_iterator<std::string>(std::cout, ", "));
    

    visual_tools.prompt("Press 'next in Rviz window to start the showcase");
    

    //Planning to a Pose goal

    geometry_msgs::msg::Pose target_pose1;
    target_pose1.orientation.w=1.0;
    target_pose1.position.x=0.28;
    target_pose1.position.y=-0.2;
    target_pose1.position.z=0.5;
    move_group.setPoseTarget(target_pose1);

    //planner to only plan the trajectory and not execute it

    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success= (move_group.plan(my_plan)== moveit::core::MoveItErrorCode::SUCCESS);

    RCLCPP_INFO(LOGGER,"Visualizing plan 1 (pose goal) %s",success?"":"FAILED");

    //Visualizing the plan 

    RCLCPP_INFO(LOGGER," Visualizing plan 1 as trajectory line");
    visual_tools.publishAxisLabeled(target_pose1,"pose1");
    visual_tools.publishText(text_pose,"Pose Goal",rvt::WHITE,rvt::XLARGE);
    visual_tools.publishTrajectoryLine(my_plan.trajectory_,joint_model_group);
    visual_tools.trigger();
    visual_tools.prompt("Press 'next' in the Rviz window to continue the demo");


    // to move the robot

    move_group.move();  //this is not being used as it requires a controller or a real robot. 

    //===============================================//
    //Planning to a joint space goal 

    //Creating a pointer to reference current robot state
    //RobotState obj contains all current p/v/a of the robot 


    moveit::core::RobotStatePtr current_state=move_group.getCurrentState(10);

    //Getting current joint values for the group
    std::vector<double> joint_group_positions;
    current_state->copyJointGroupPositions(joint_model_group,joint_group_positions);
    
    joint_group_positions[0]=-1.0; //radians
    joint_group_positions[1]=0.5;

    bool within_bounds=move_group.setJointValueTarget(joint_group_positions);
    RCLCPP_INFO(LOGGER,"Joint space goal is %s",within_bounds?"within bounds":"out of bounds"); 
    if (!within_bounds){
        RCLCPP_ERROR(LOGGER,"The specified joint values are out of bounds");
        return 0;
    }

    // We will increase the robot speed

    move_group.setMaxVelocityScalingFactor(0.6);
    move_group.setMaxAccelerationScalingFactor(0.3);

    success=(move_group.plan(my_plan)== moveit::core::MoveItErrorCode::SUCCESS);
    RCLCPP_INFO(LOGGER,"Visualizing plan 2 (joint space goal) %s",success?"":"FAILED");

    visual_tools.deleteAllMarkers();
    visual_tools.publishText(text_pose,"Joint Space Goal",rvt::WHITE,rvt::XLARGE);
    visual_tools.publishTrajectoryLine(my_plan.trajectory_,joint_model_group);
    visual_tools.trigger();
    visual_tools.prompt("Press 'next' in the Rviz window to continue the demo");

    move_group.move();
    //===============================================//



}

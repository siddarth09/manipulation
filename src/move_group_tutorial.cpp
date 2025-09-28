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

    visual_tools.publishText(text_pose,"MoveGroupInterface showcase",rvt::WHITE,rvt::LARGE);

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

    // move_group.move();  //this is not being used as it requires a controller or a real robot. 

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

    // move_group.execute(my_plan);
    //===============================================//


    // Planning on Cartesian Path 

    // We will be giving a set of waypoints as compared to the above joint space usage
    // By defining a set of waypoints, we are defining the path that we want the end effector to move through

    std::vector<geometry_msgs::msg::Pose> waypoints;

    waypoints.push_back(target_pose1); //starting point

    geometry_msgs::msg::Pose target_pose3 = target_pose1;
    target_pose3.position.z -= 0.3;
    target_pose3.position.y += 0.2;
    waypoints.push_back(target_pose3); //down   

    target_pose3.position.y -= 0.4;
    waypoints.push_back(target_pose3); //left

    target_pose3.position.x -= 0.2;
    target_pose3.position.y += 0.2;
    target_pose3.position.z += 0.2;
    waypoints.push_back(target_pose3); //up and back

    // Resolution of the waypoints make the trajectory the robot takes more precise 

    const double eef_step_size=0.01; //1cm
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group.computeCartesianPath(waypoints, eef_step_size,0.0, trajectory);

    RCLCPP_INFO(LOGGER,"Visualizing plan 3 (cartesian path) (%.2f%% acheived)",fraction*100.0);

    visual_tools.deleteAllMarkers(); // Clearing old markers
    visual_tools.publishText(text_pose,"Cartesian Path",rvt::WHITE,rvt::XLARGE);
    visual_tools.publishPath(waypoints,rvt::LIME_GREEN,rvt::SMALL);
    for (std::size_t i=0;i<waypoints.size();i++){
        visual_tools.publishAxisLabeled(waypoints[i],"pt"+std::to_string(i),rvt::SMALL);
    }
    visual_tools.trigger();
    visual_tools.prompt("Press 'next' in the Rviz window to continue the demo");

    

    //Cartesian motion should be slow, when approaching the object.

    move_group.setMaxVelocityScalingFactor(0.1);
    move_group.setMaxAccelerationScalingFactor(0.1);
    // move_group.execute(trajectory);

    // ===============================================//

    
    // Adding Objects and planning around them

    move_group.setStartState (*move_group.getCurrentState());
 

    geometry_msgs::msg::Pose another_pose;
    another_pose.orientation.w=0.0;
    another_pose.orientation.x=-1.0;
    another_pose.position.x=0.7;
    another_pose.position.y=0.0;
    another_pose.position.z=0.59;

    move_group.setPoseTarget(another_pose);

    success=(move_group.plan(my_plan)==moveit::core::MoveItErrorCode::SUCCESS);
    RCLCPP_INFO(LOGGER,"Visualizing plan 4 (pose goal) %s",success?"":"FAILED");

    visual_tools.deleteAllMarkers();
    visual_tools.publishText(text_pose,"Clear Goal",rvt::WHITE, rvt::XLARGE);
    visual_tools.publishTrajectoryLine(my_plan.trajectory_,joint_model_group);
    visual_tools.publishAxisLabeled(another_pose,"goal");
    visual_tools.trigger();

    visual_tools.prompt("Press 'next' in the Rviz window to add an object and plan around it");

    // Defining a collision object 

    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id=move_group.getPlanningFrame();
    collision_object.id="box1";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type=shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X]=0.1;
    primitive.dimensions[primitive.BOX_Y]=1.5;
    primitive.dimensions[primitive.BOX_Z]=0.5;


    geometry_msgs::msg::Pose box_pose;
    box_pose.orientation.w=1.0;
    box_pose.position.x=0.5;
    box_pose.position.y=0.0;
    box_pose.position.z=0.25;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(box_pose);
    collision_object.operation=moveit_msgs::msg::CollisionObject::ADD;
    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    RCLCPP_INFO(LOGGER,"Add an object into the world");
    planning_scene_interface.addCollisionObjects(collision_objects);
    


    visual_tools.publishText(text_pose,"Object added",rvt::WHITE,rvt::XLARGE);
    visual_tools.trigger();
    visual_tools.prompt("Press 'next' in the Rviz window to plan to the goal with the obstacle");

    success=(move_group.plan(my_plan)==moveit::core::MoveItErrorCode::SUCCESS);
    RCLCPP_INFO(LOGGER,"Visualizing plan 5 (pose goal with obstacle) %s",success?"":"FAILED");
    visual_tools.deleteAllMarkers();
    visual_tools.publishText(text_pose,"Goal with Obstacle",rvt::WHITE,rvt::XLARGE);
    visual_tools.publishTrajectoryLine(my_plan.trajectory_,joint_model_group);
    visual_tools.publishAxisLabeled(another_pose,"goal");
    visual_tools.trigger();
    visual_tools.prompt("Press 'next' in the Rviz window to continue the demo");

    move_group.execute(my_plan);


}

#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/kinematic_constraints/utils.h>
#include <rclcpp/rclcpp.hpp>

// Setting up a user defined constraints 

bool stateFeasibilityTestExample(const moveit::core::RobotState& robot_state, bool /*verbose*/)
{
  // Define your custom constraints here
  const double* joint_values=robot_state.getJointPositions("panda_joint1");
  return (joint_values[0]>0.0);

}

//NOTE: planning scene can be setup using RobotModel class but 
// it is not the recommended way to instantiate a planning scene. 

int main(int argc,char **argv){
    rclcpp::init(argc,argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("planning_scene_tutorial",node_options);
    const auto& logger=node->get_logger();

    robot_model_loader::RobotModelLoader robot_model_loader(node,"robot_description");
    const moveit::core::RobotModelPtr& kinematic_model=robot_model_loader.getModel();
    planning_scene::PlanningScene planning_scene(kinematic_model);


    // When planning, first thing we do is check if the robot
    // is in self collision with itself, We willl use service server by creating 
    // a CollisionRequest and CollisionResult object 

    collision_detection::CollisionRequest collision_request;
    collision_detection::CollisionResult collision_result;

    planning_scene.checkSelfCollision(collision_request,collision_result);

    RCLCPP_INFO_STREAM(logger,"Test 1: Current state is "<<(collision_result.collision ? "in" : "not in")<<" self collision"); 
    
    //This checks the urdf directly for collision with no extra padding added 

    moveit::core::RobotState& current_state=planning_scene.getCurrentStateNonConst();
    current_state.setRandomPositions();
    collision_result.clear();
    planning_scene.checkSelfCollision(collision_request,collision_result);
    RCLCPP_INFO_STREAM(logger,"Test 2: Current state is "<<(collision_result.collision ? "in" : "not in")<<" self collision");


    // Getting Contact information for collision with the arm 

    std::vector<double> joint_values={0.0,-1.0,0.0,-2.5,0.0,1.0,0.5};
    const moveit::core::JointModelGroup* joint_model_group=current_state.getJointModelGroup("panda_arm");
    current_state.setGroupPositions(joint_model_group,joint_values);
    RCLCPP_INFO_STREAM(logger,"Test 3: Current state is "<<(current_state.satisfiesBounds() ? "valid" : "not valid")<<" in terms of bounds");

    collision_request.contacts=true;
    collision_request.max_contacts=1000;
    collision_result.clear();
    planning_scene.checkSelfCollision(collision_request,collision_result);
    collision_detection::CollisionResult::ContactMap::const_iterator it;
    for(it=collision_result.contacts.begin(); it!=collision_result.contacts.end(); ++it)
    {
        RCLCPP_INFO_STREAM(logger,"Contact between "<<it->first<<" and "<<it->second);
    }

}
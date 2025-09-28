#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_model/robot_model.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>


int main(int argc,char **argv){
    rclcpp::init(argc,argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("robot_state_node",node_options);
    const auto& LOGGER = node->get_logger();

    //Loading the robot model 
    //The RobotModelLoader class, is used to load the robot model from the
    //robot_description parameter on the ROS2 parameter server.
    //===================================
    // joint_model_group is a pointer to the group of joints from RobotModel Class 
    // robot_state is an instance of RobotState class
    //===================================
    robot_model_loader::RobotModelLoader robot_model_loader(node);
    const moveit::core::RobotModelPtr& kinematic_model=robot_model_loader.getModel();
    RCLCPP_INFO(LOGGER,"Model frame: %s",kinematic_model->getModelFrame().c_str());

    moveit::core::RobotStatePtr robot_state(new moveit::core::RobotState(kinematic_model));
    robot_state->setToDefaultValues(); //setting all joint values to default values
    const moveit::core::JointModelGroup* joint_model_group=kinematic_model->getJointModelGroup("panda_arm");

    const std::vector<std::string>& joint_names=joint_model_group->getVariableNames();


    //Getting joint values 

    std::vector<double> joint_values;
    robot_state->copyJointGroupPositions(joint_model_group,joint_values);
    for(std::size_t i=0 ; i <joint_names.size(); ++i)
    {
        RCLCPP_INFO(LOGGER,"Joint %s: %f",joint_names[i].c_str(),joint_values[i]);

    }

    //Joint Limits 

    joint_values[0]=5.57; //outside limits
    robot_state->setJointGroupPositions(joint_model_group,joint_values);

    RCLCPP_INFO_STREAM(LOGGER,"current state is "<< (robot_state->satisfiesBounds()? "valid":"not valid"));
    robot_state->enforceBounds();
    RCLCPP_INFO_STREAM(LOGGER,"[ENFORCED] current state is "<< (robot_state->satisfiesBounds()? "valid":"not valid"));


    //FORWARD KINEMATICS 

    robot_state->setToRandomPositions(joint_model_group);
    const Eigen::Isometry3d& end_effector_state=robot_state->getGlobalLinkTransform("panda_link8");
    RCLCPP_INFO_STREAM(LOGGER,"End Effector Position: \n"<<end_effector_state.translation()<<"\n");
    RCLCPP_INFO_STREAM(LOGGER,"End Effector Orientation: \n"<<end_effector_state.rotation()<<"\n");
    

    //INVERSE KINEMATICS
    // We will need to know the desired position of end effector
    geometry_msgs::msg::Pose desired_pose;
    desired_pose.position.x= 0.4;
    desired_pose.position.y= 0.2;
    desired_pose.position.z= 0.4;
    desired_pose.orientation.w= 1.0;
    desired_pose.orientation.x= 0.0;
    desired_pose.orientation.y= 0.0;
    desired_pose.orientation.z= 0.0;
    RCLCPP_INFO_STREAM(LOGGER,
        "Desired Position: ["
        << desired_pose.position.x << ", "
        << desired_pose.position.y << ", "
        << desired_pose.position.z << "]");

    RCLCPP_INFO_STREAM(LOGGER,
        "Desired Orientation: ["
        << desired_pose.orientation.x << ", "
        << desired_pose.orientation.y << ", "
        << desired_pose.orientation.z << ", "
        << desired_pose.orientation.w << "]");


    double timeout=0.1;
    bool found_ik=robot_state->setFromIK(joint_model_group,desired_pose,"panda_link8",timeout);
    if (found_ik){
        robot_state->copyJointGroupPositions(joint_model_group,joint_values);
        for (std::size_t i=0;i<joint_names.size();++i){
            RCLCPP_INFO(LOGGER,"Joint %s: %f",joint_names[i].c_str(),joint_values[i]);
        }
    }
    else{
        RCLCPP_ERROR(LOGGER,"Did not find IK solution");
        robot_state->setToDefaultValues();
    }


    //Jacobian Matrix 

    Eigen::Vector3d reference_point_position(0.0,0.0,0.0);
    Eigen::MatrixXd jacobian;
    robot_state->getJacobian(joint_model_group,robot_state->getLinkModel(joint_model_group->getLinkModelNames().back()),
                            reference_point_position,jacobian);
    RCLCPP_INFO_STREAM(LOGGER,"Jacobian: \n"<<jacobian<<"\n");

}
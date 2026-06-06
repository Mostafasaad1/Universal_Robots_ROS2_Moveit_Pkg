#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <memory>
#include <thread>
#include <vector>

void addCollisionObjects(moveit::planning_interface::PlanningSceneInterface& planning_scene_interface, const std::string& planning_frame)
{
  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;

  // 1. Create a table
  moveit_msgs::msg::CollisionObject table;
  table.header.frame_id = planning_frame;
  table.id = "table";

  shape_msgs::msg::SolidPrimitive table_primitive;
  table_primitive.type = table_primitive.BOX;
  table_primitive.dimensions.resize(3);
  table_primitive.dimensions[table_primitive.BOX_X] = 0.6;
  table_primitive.dimensions[table_primitive.BOX_Y] = 0.6;
  table_primitive.dimensions[table_primitive.BOX_Z] = 0.1;

  geometry_msgs::msg::Pose table_pose;
  table_pose.orientation.w = 1.0;
  table_pose.position.x = 0.5;
  table_pose.position.y = 0.0;
  table_pose.position.z = -0.05;

  table.primitives.push_back(table_primitive);
  table.primitive_poses.push_back(table_pose);
  table.operation = table.ADD;
  collision_objects.push_back(table);

  // 2. Create the target box
  moveit_msgs::msg::CollisionObject target_box;
  target_box.header.frame_id = planning_frame;
  target_box.id = "target_box";

  shape_msgs::msg::SolidPrimitive box_primitive;
  box_primitive.type = box_primitive.BOX;
  box_primitive.dimensions.resize(3);
  box_primitive.dimensions[box_primitive.BOX_X] = 0.05;
  box_primitive.dimensions[box_primitive.BOX_Y] = 0.05;
  box_primitive.dimensions[box_primitive.BOX_Z] = 0.05;

  geometry_msgs::msg::Pose box_pose;
  box_pose.orientation.w = 1.0;
  box_pose.position.x = 0.5;
  box_pose.position.y = 0.2;
  box_pose.position.z = 0.025;

  target_box.primitives.push_back(box_primitive);
  target_box.primitive_poses.push_back(box_pose);
  target_box.operation = target_box.ADD;
  collision_objects.push_back(target_box);

  planning_scene_interface.applyCollisionObjects(collision_objects);
}

bool planAndExecute(moveit::planning_interface::MoveGroupInterface& move_group, const geometry_msgs::msg::Pose& target_pose, rclcpp::Logger logger)
{
  move_group.setPoseTarget(target_pose);
  moveit::planning_interface::MoveGroupInterface::Plan my_plan;
  bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  if (success) {
    RCLCPP_INFO(logger, "Planning succeeded. Executing...");
    move_group.execute(my_plan);
    return true;
  }
  RCLCPP_ERROR(logger, "Planning failed!");
  return false;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  
  auto node = std::make_shared<rclcpp::Node>("pick_place_demo", node_options);
  
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  RCLCPP_INFO(node->get_logger(), "Initializing MoveGroupInterface and PlanningSceneInterface...");
  moveit::planning_interface::MoveGroupInterface move_group(node, "ur_manipulator");
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

  // Wait a short time for planning scene to sync
  std::this_thread::sleep_for(std::chrono::seconds(2));

  std::string planning_frame = move_group.getPlanningFrame();
  RCLCPP_INFO(node->get_logger(), "Adding target box and table to planning scene...");
  addCollisionObjects(planning_scene_interface, planning_frame);
  
  // Wait for the objects to be visible
  std::this_thread::sleep_for(std::chrono::seconds(1));

  // --- PICK SEQUENCE ---
  RCLCPP_INFO(node->get_logger(), "Starting Pick Sequence...");

  // 1. Move to Pre-Grasp Pose (12cm above the target box)
  RCLCPP_INFO(node->get_logger(), "Step 1: Moving to Pre-Grasp Pose...");
  geometry_msgs::msg::Pose pre_grasp_pose;
  pre_grasp_pose.orientation.x = 1.0; // Pointing straight down (roll = pi)
  pre_grasp_pose.orientation.y = 0.0;
  pre_grasp_pose.orientation.z = 0.0;
  pre_grasp_pose.orientation.w = 0.0;
  pre_grasp_pose.position.x = 0.5;
  pre_grasp_pose.position.y = 0.2;
  pre_grasp_pose.position.z = 0.15;
  
  if (!planAndExecute(move_group, pre_grasp_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to reach Pre-Grasp Pose!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // 2. Move to Grasp Pose (touching the box)
  RCLCPP_INFO(node->get_logger(), "Step 2: Moving to Grasp Pose...");
  geometry_msgs::msg::Pose grasp_pose = pre_grasp_pose;
  grasp_pose.position.z = 0.05; // exact center of the box

  if (!planAndExecute(move_group, grasp_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to reach Grasp Pose!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // 3. Close Gripper (Attach object)
  RCLCPP_INFO(node->get_logger(), "Step 3: Closing generic gripper (attaching object)...");
  move_group.attachObject("target_box", move_group.getEndEffectorLink());
  std::this_thread::sleep_for(std::chrono::seconds(1));

  // 4. Lift (Post-Grasp Pose)
  RCLCPP_INFO(node->get_logger(), "Step 4: Lifting object...");
  geometry_msgs::msg::Pose lift_pose = grasp_pose;
  lift_pose.position.z = 0.2; // 20cm above the table

  if (!planAndExecute(move_group, lift_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to lift object!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Pick Sequence completed successfully.");

  // Clean shutdown
  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  return 0;
}

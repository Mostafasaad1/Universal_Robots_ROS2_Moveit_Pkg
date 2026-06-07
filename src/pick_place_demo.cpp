#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <memory>
#include <thread>
#include <vector>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit/robot_state/robot_state.hpp>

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
  box_primitive.dimensions[box_primitive.BOX_X] = 0.02;
  box_primitive.dimensions[box_primitive.BOX_Y] = 0.02;
  box_primitive.dimensions[box_primitive.BOX_Z] = 0.04;

  geometry_msgs::msg::Pose box_pose;
  box_pose.orientation.w = 1.0;
  box_pose.position.x = 0.5;
  box_pose.position.y = 0.0;
  // Add 1mm clearance (0.021 instead of 0.020) so it doesn't perfectly intersect the table
  box_pose.position.z = 0.021; 

  target_box.primitives.push_back(box_primitive);
  target_box.primitive_poses.push_back(box_pose);
  target_box.operation = target_box.ADD;
  collision_objects.push_back(target_box);

  // 3. Create a floor to prevent the robot from planning paths under the ground
  moveit_msgs::msg::CollisionObject floor;
  floor.header.frame_id = planning_frame;
  floor.id = "floor";

  shape_msgs::msg::SolidPrimitive floor_primitive;
  floor_primitive.type = floor_primitive.BOX;
  floor_primitive.dimensions.resize(3);
  floor_primitive.dimensions[floor_primitive.BOX_X] = 3.0;
  floor_primitive.dimensions[floor_primitive.BOX_Y] = 3.0;
  floor_primitive.dimensions[floor_primitive.BOX_Z] = 0.05;

  geometry_msgs::msg::Pose floor_pose;
  floor_pose.orientation.w = 1.0;
  floor_pose.position.x = 0.0;
  floor_pose.position.y = 0.0;
  // Lower the floor 5mm so its top surface (z=-0.005) clears the robot
  // base_link_inertia collision mesh which extends slightly below z=0
  floor_pose.position.z = -0.030; // top of floor is at z = -0.030 + 0.025 = -0.005

  floor.primitives.push_back(floor_primitive);
  floor.primitive_poses.push_back(floor_pose);
  floor.operation = floor.ADD;
  collision_objects.push_back(floor);

  planning_scene_interface.applyCollisionObjects(collision_objects);
}

void addObstacle(moveit::planning_interface::PlanningSceneInterface& planning_scene_interface, const std::string& planning_frame)
{
  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;

  moveit_msgs::msg::CollisionObject obstacle;
  obstacle.header.frame_id = planning_frame;
  obstacle.id = "obstacle_cylinder";

  shape_msgs::msg::SolidPrimitive cylinder_primitive;
  cylinder_primitive.type = cylinder_primitive.CYLINDER;
  cylinder_primitive.dimensions.resize(2);
  cylinder_primitive.dimensions[cylinder_primitive.CYLINDER_HEIGHT] = 0.2;
  cylinder_primitive.dimensions[cylinder_primitive.CYLINDER_RADIUS] = 0.04;

  geometry_msgs::msg::Pose cylinder_pose;
  cylinder_pose.orientation.w = 1.0;
  cylinder_pose.position.x = 0.5;
  cylinder_pose.position.y = -0.15; // placed exactly between pick (y=0) and place (y=-0.3)
  cylinder_pose.position.z = 0.1; // resting on the table (center at z=0.1)

  obstacle.primitives.push_back(cylinder_primitive);
  obstacle.primitive_poses.push_back(cylinder_pose);
  obstacle.operation = obstacle.ADD;
  collision_objects.push_back(obstacle);

  planning_scene_interface.applyCollisionObjects(collision_objects);
}

bool planAndExecute(moveit::planning_interface::MoveGroupInterface& move_group, const geometry_msgs::msg::Pose& target_pose, rclcpp::Logger logger)
{
  move_group.setPoseTarget(target_pose);
  moveit::planning_interface::MoveGroupInterface::Plan my_plan;
  
  auto plan_result = move_group.plan(my_plan);
  if (plan_result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Planning failed! Error code value: %d", plan_result.val);
    return false;
  }
  
  RCLCPP_INFO(logger, "Planning succeeded. Executing trajectory...");
  auto exec_result = move_group.execute(my_plan);
  if (exec_result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Trajectory execution failed! Error code value: %d", exec_result.val);
    return false;
  }

  RCLCPP_INFO(logger, "Trajectory execution completed successfully.");
  return true;
}

bool planAndExecuteCartesian(moveit::planning_interface::MoveGroupInterface& move_group, const geometry_msgs::msg::Pose& target_pose, rclcpp::Logger logger)
{
  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(target_pose);

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double jump_threshold = 0.0;
  const double eef_step = 0.01;
  
  double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
  RCLCPP_INFO(logger, "Cartesian path computed (%.2f%% achieved)", fraction * 100.0);
  
  if (fraction < 0.9) {
    RCLCPP_ERROR(logger, "Cartesian planning failed! (fraction < 0.9)");
    return false;
  }

  // Use the TimeOptimalParameterization to add velocity/acceleration timestamps
  moveit::core::RobotModelConstPtr robot_model = move_group.getRobotModel();
  moveit::core::RobotState robot_state(robot_model);
  robot_state.setToDefaultValues();
  robot_trajectory::RobotTrajectory rt(robot_model, move_group.getName());
  rt.setRobotTrajectoryMsg(robot_state, trajectory);
  
  trajectory_processing::TimeOptimalTrajectoryGeneration totg;
  bool success = totg.computeTimeStamps(rt, 1.0, 1.0);
  if (!success) {
    RCLCPP_ERROR(logger, "Failed to compute timestamps for Cartesian trajectory.");
    return false;
  }
  
  rt.getRobotTrajectoryMsg(trajectory);

  RCLCPP_INFO(logger, "Executing Cartesian trajectory...");
  auto exec_result = move_group.execute(trajectory);
  if (exec_result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Cartesian execution failed! Error code: %d", exec_result.val);
    return false;
  }
  
  RCLCPP_INFO(logger, "Cartesian trajectory execution completed successfully.");
  return true;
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

  // Set planning parameters for reliability
  move_group.setPlanningTime(10.0);
  move_group.setNumPlanningAttempts(10);

  // Wait a short time for planning scene to sync
  std::this_thread::sleep_for(std::chrono::seconds(2));

  std::string planning_frame = move_group.getPlanningFrame();
  std::string end_effector = move_group.getEndEffectorLink();
  RCLCPP_INFO(node->get_logger(), "Planning Group: %s", move_group.getName().c_str());
  RCLCPP_INFO(node->get_logger(), "Planning Frame: %s", planning_frame.c_str());
  RCLCPP_INFO(node->get_logger(), "End Effector Link: %s", end_effector.c_str());
  
  std::vector<std::string> joint_names = move_group.getJoints();
  RCLCPP_INFO(node->get_logger(), "Active Joints:");
  for (const auto& joint : joint_names) {
    RCLCPP_INFO(node->get_logger(), "  - %s", joint.c_str());
  }

  RCLCPP_INFO(node->get_logger(), "Adding target box and table to planning scene...");
  addCollisionObjects(planning_scene_interface, planning_frame);
  
  // Wait for the objects to be visible
  std::this_thread::sleep_for(std::chrono::seconds(1));

  // --- INITIALIZATION ---
  RCLCPP_INFO(node->get_logger(), "Step 0: Moving to Ready Pose (Elbow Up) to ensure a clear starting state...");
  // Ready pose: Shoulder Lift -90 (up), Elbow +90 (forward), Wrist1 -90 (down), Wrist2 -90 (orient)
  std::vector<double> ready_joints = {0.0, -1.57, 1.57, -1.57, -1.57, 0.0};
  move_group.setJointValueTarget(ready_joints);
  if (move_group.move() == moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_INFO(node->get_logger(), "Reached Home Pose.");
  } else {
    RCLCPP_WARN(node->get_logger(), "Failed to reach Home Pose! Planning may be degraded.");
  }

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
  pre_grasp_pose.position.y = 0.0;
  pre_grasp_pose.position.z = 0.25; // Safe distance above (tool0 at 25cm, fingertips at 16cm)
  
  if (!planAndExecute(move_group, pre_grasp_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to reach Pre-Grasp Pose!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // 2. Move to Grasp Pose (touching the box) -> Use Cartesian straight line
  RCLCPP_INFO(node->get_logger(), "Step 2: Moving to Grasp Pose (Cartesian approach)...");
  geometry_msgs::msg::Pose grasp_pose = pre_grasp_pose;
  // Box center is at z=0.021. Gripper is 0.09 long.
  // tool0 must be at 0.021 + 0.09 = 0.111 to grasp the box center.
  grasp_pose.position.z = 0.111;

  if (!planAndExecuteCartesian(move_group, grasp_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to reach Grasp Pose!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // 3. Close Gripper (Attach object)
  // touch_links: robot links that are explicitly allowed to remain in contact
  // with the attached object (prevents false collision detections at grasp height)
  RCLCPP_INFO(node->get_logger(), "Step 3: Closing generic gripper (attaching object)...");
  std::vector<std::string> touch_links = {
    "wrist_3_link", "flange", "tool0",
    "gripper_base_link", "gripper_left_finger", "gripper_right_finger"
  };
  move_group.attachObject("target_box", move_group.getEndEffectorLink(), touch_links);
  std::this_thread::sleep_for(std::chrono::seconds(1));

  // 4. Lift (Post-Grasp Pose) -> Use Cartesian straight line
  RCLCPP_INFO(node->get_logger(), "Step 4: Lifting object (Cartesian retreat)...");
  geometry_msgs::msg::Pose lift_pose = grasp_pose;
  lift_pose.position.z = 0.25; // 25cm above the table

  if (!planAndExecuteCartesian(move_group, lift_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to lift object!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Pick Sequence completed successfully.");

  // --- INJECT OBSTACLE ---
  RCLCPP_INFO(node->get_logger(), "Dynamically injecting obstacle cylinder in the path...");
  addObstacle(planning_scene_interface, planning_frame);
  std::this_thread::sleep_for(std::chrono::seconds(1));

  // --- PLACE SEQUENCE ---
  RCLCPP_INFO(node->get_logger(), "Starting Place Sequence...");

  // 5. Move to Pre-Place Pose (12cm above the place location)
  RCLCPP_INFO(node->get_logger(), "Step 5: Moving to Pre-Place Pose...");
  geometry_msgs::msg::Pose pre_place_pose = pre_grasp_pose;
  pre_place_pose.position.y = -0.3; // Move to the right of the table

  if (!planAndExecute(move_group, pre_place_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to reach Pre-Place Pose!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // 6. Move to Place Pose -> Use Cartesian straight line
  // Use the same z as the grasp (0.111) so the tool0 is at grasp height;
  // after detach the planning scene box will rest at the same height it was picked from.
  RCLCPP_INFO(node->get_logger(), "Step 6: Moving to Place Pose (Cartesian approach)...");
  geometry_msgs::msg::Pose place_pose = pre_place_pose;
  place_pose.position.z = 0.111; // tool0 at grasp height — box rests just above table

  if (!planAndExecuteCartesian(move_group, place_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to reach Place Pose!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // 7. Open Gripper (Detach object)
  RCLCPP_INFO(node->get_logger(), "Step 7: Opening generic gripper (detaching object)...");
  move_group.detachObject("target_box");
  std::this_thread::sleep_for(std::chrono::seconds(1));

  // 8. Retreat (Post-Place Pose / Lift) -> Use Cartesian straight line
  RCLCPP_INFO(node->get_logger(), "Step 8: Retreating (Cartesian retreat)...");
  geometry_msgs::msg::Pose retreat_pose = place_pose;
  retreat_pose.position.z = 0.25; // Lift back up to 25cm

  if (!planAndExecuteCartesian(move_group, retreat_pose, node->get_logger())) {
    RCLCPP_ERROR(node->get_logger(), "Failed to retreat!");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // 9. Move back to Ready pose
  RCLCPP_INFO(node->get_logger(), "Step 9: Returning to Ready Pose...");
  // ready_joints is already defined in Step 0
  move_group.setJointValueTarget(ready_joints);
  if (move_group.move() == moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_INFO(node->get_logger(), "Returned to Ready Pose.");
  } else {
    RCLCPP_WARN(node->get_logger(), "Failed to return to Ready Pose!");
  }

  RCLCPP_INFO(node->get_logger(), "Place Sequence completed successfully.");

  // Clean shutdown
  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  return 0;
}

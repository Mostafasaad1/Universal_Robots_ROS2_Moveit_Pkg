#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <atomic>
#include <thread>
#include <mutex>

class PickPlaceDemoInteractive : public rclcpp::Node
{
public:
  enum class State { IDLE, RUNNING, STOPPED };

  PickPlaceDemoInteractive(const rclcpp::NodeOptions& options)
    : Node("pick_place_demo_interactive", options), current_state_(State::IDLE), step_index_(0)
  {
    RCLCPP_INFO(this->get_logger(), "Interactive Pick and Place Demo initializing...");

    play_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/demo/play", std::bind(&PickPlaceDemoInteractive::playCallback, this, std::placeholders::_1, std::placeholders::_2));
    
    stop_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/demo/stop", std::bind(&PickPlaceDemoInteractive::stopCallback, this, std::placeholders::_1, std::placeholders::_2));
    
    restart_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/demo/restart", std::bind(&PickPlaceDemoInteractive::restartCallback, this, std::placeholders::_1, std::placeholders::_2));
  }

  ~PickPlaceDemoInteractive()
  {
    if (execution_thread_.joinable()) {
      execution_thread_.join();
    }
  }

  void initializeMoveGroup()
  {
    // Initialize MoveGroup interface after executor is spinning
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "ur_manipulator");
    planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

    move_group_->setPlanningTime(10.0);
    move_group_->setNumPlanningAttempts(5);
    move_group_->setMaxVelocityScalingFactor(0.1);
    move_group_->setMaxAccelerationScalingFactor(0.1);

    planning_frame_ = move_group_->getPlanningFrame();

    // Start background execution thread
    execution_thread_ = std::thread(&PickPlaceDemoInteractive::executionLoop, this);
  }

private:
  void playCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (current_state_ == State::RUNNING) {
      res->success = false;
      res->message = "Already running!";
      return;
    }
    
    RCLCPP_INFO(this->get_logger(), "Play Triggered!");
    current_state_ = State::RUNNING;
    res->success = true;
    res->message = "Started execution.";
  }

  void stopCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (current_state_ == State::STOPPED || current_state_ == State::IDLE) {
      res->success = false;
      res->message = "Already stopped/idle.";
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Stop Triggered! Halting trajectory...");
    current_state_ = State::STOPPED;
    if (move_group_) {
      move_group_->stop();
    }
    res->success = true;
    res->message = "Execution stopped.";
  }

  void restartCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    RCLCPP_INFO(this->get_logger(), "Restart Triggered! Resetting sequence...");
    current_state_ = State::STOPPED;
    if (move_group_) {
      move_group_->stop();
    }
    
    step_index_ = 0;
    setupScene();
    
    current_state_ = State::RUNNING;
    res->success = true;
    res->message = "Sequence restarted.";
  }

  bool checkPreemption()
  {
    return current_state_ != State::RUNNING;
  }

  void setupScene()
  {
    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;

    // Table
    moveit_msgs::msg::CollisionObject table;
    table.header.frame_id = planning_frame_;
    table.id = "table";
    shape_msgs::msg::SolidPrimitive table_primitive;
    table_primitive.type = table_primitive.BOX;
    table_primitive.dimensions = {3.0, 3.0, 0.05};
    geometry_msgs::msg::Pose table_pose;
    table_pose.orientation.w = 1.0;
    table_pose.position.z = -0.025 - 0.005; // 5mm lower
    table.primitives.push_back(table_primitive);
    table.primitive_poses.push_back(table_pose);
    table.operation = table.ADD;
    collision_objects.push_back(table);

    // Target Box
    moveit_msgs::msg::CollisionObject target_box;
    target_box.header.frame_id = planning_frame_;
    target_box.id = "target_box";
    shape_msgs::msg::SolidPrimitive box_primitive;
    box_primitive.type = box_primitive.BOX;
    box_primitive.dimensions = {0.02, 0.02, 0.04};
    geometry_msgs::msg::Pose box_pose;
    box_pose.orientation.w = 1.0;
    box_pose.position.x = 0.5;
    box_pose.position.y = 0.0;
    box_pose.position.z = 0.021; 
    target_box.primitives.push_back(box_primitive);
    target_box.primitive_poses.push_back(box_pose);
    target_box.operation = target_box.ADD;
    collision_objects.push_back(target_box);

    // Remove old obstacle if any
    moveit_msgs::msg::CollisionObject old_obstacle;
    old_obstacle.header.frame_id = planning_frame_;
    old_obstacle.id = "obstacle_cylinder";
    old_obstacle.operation = old_obstacle.REMOVE;
    collision_objects.push_back(old_obstacle);

    planning_scene_interface_->applyCollisionObjects(collision_objects);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  void addObstacle()
  {
    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    moveit_msgs::msg::CollisionObject obstacle;
    obstacle.header.frame_id = planning_frame_;
    obstacle.id = "obstacle_cylinder";
    shape_msgs::msg::SolidPrimitive cylinder_primitive;
    cylinder_primitive.type = cylinder_primitive.CYLINDER;
    cylinder_primitive.dimensions = {0.2, 0.04}; // height, radius
    geometry_msgs::msg::Pose cylinder_pose;
    cylinder_pose.orientation.w = 1.0;
    cylinder_pose.position.x = 0.5;
    cylinder_pose.position.y = -0.15;
    cylinder_pose.position.z = 0.1; 
    obstacle.primitives.push_back(cylinder_primitive);
    obstacle.primitive_poses.push_back(cylinder_pose);
    obstacle.operation = obstacle.ADD;
    collision_objects.push_back(obstacle);
    planning_scene_interface_->applyCollisionObjects(collision_objects);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  bool planAndExecute(const geometry_msgs::msg::Pose& target_pose)
  {
    if (checkPreemption()) return false;
    move_group_->setPoseTarget(target_pose);
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    if (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      if (checkPreemption()) return false;
      return move_group_->execute(my_plan) == moveit::core::MoveItErrorCode::SUCCESS;
    }
    return false;
  }

  bool planAndExecuteJoints(const std::vector<double>& joint_values)
  {
    if (checkPreemption()) return false;
    move_group_->setJointValueTarget(joint_values);
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    if (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      if (checkPreemption()) return false;
      return move_group_->execute(my_plan) == moveit::core::MoveItErrorCode::SUCCESS;
    }
    return false;
  }

  bool planAndExecuteCartesian(const geometry_msgs::msg::Pose& target_pose)
  {
    if (checkPreemption()) return false;
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(target_pose);

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.01;
    double fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    if (fraction < 0.9) {
      RCLCPP_ERROR(this->get_logger(), "Cartesian planning failed! (fraction < 0.9)");
      return false;
    }

    trajectory_processing::TimeOptimalTrajectoryGeneration totg;
    robot_trajectory::RobotTrajectory rt(move_group_->getRobotModel(), "ur_manipulator");
    rt.setRobotTrajectoryMsg(*move_group_->getCurrentState(), trajectory);
    bool success = totg.computeTimeStamps(rt, 0.1, 0.1);
    if (!success) return false;
    rt.getRobotTrajectoryMsg(trajectory);

    if (checkPreemption()) return false;
    return move_group_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  void executionLoop()
  {
    setupScene();
    std::vector<double> ready_joints = {0.0, -1.57, 1.57, -1.57, -1.57, 0.0};

    while (rclcpp::ok()) {
      if (current_state_ != State::RUNNING) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }

      switch (step_index_) {
        case 0:
          RCLCPP_INFO(this->get_logger(), "Step 0: Moving to Ready Pose...");
          if (planAndExecuteJoints(ready_joints)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        case 1: {
          RCLCPP_INFO(this->get_logger(), "Step 1: Moving to Pre-Grasp Pose...");
          geometry_msgs::msg::Pose pose;
          pose.orientation.x = 1.0; pose.orientation.w = 0.0;
          pose.position.x = 0.5; pose.position.y = 0.0; pose.position.z = 0.25;
          if (planAndExecute(pose)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        }
        case 2: {
          RCLCPP_INFO(this->get_logger(), "Step 2: Moving to Grasp Pose...");
          geometry_msgs::msg::Pose pose;
          pose.orientation.x = 1.0; pose.orientation.w = 0.0;
          pose.position.x = 0.5; pose.position.y = 0.0; pose.position.z = 0.111;
          if (planAndExecuteCartesian(pose)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        }
        case 3:
          RCLCPP_INFO(this->get_logger(), "Step 3: Attaching object...");
          move_group_->attachObject("target_box", "tool0");
          std::this_thread::sleep_for(std::chrono::seconds(1));
          step_index_++;
          break;
        case 4: {
          RCLCPP_INFO(this->get_logger(), "Step 4: Lifting object...");
          geometry_msgs::msg::Pose pose;
          pose.orientation.x = 1.0; pose.orientation.w = 0.0;
          pose.position.x = 0.5; pose.position.y = 0.0; pose.position.z = 0.3;
          if (planAndExecuteCartesian(pose)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        }
        case 5:
          RCLCPP_INFO(this->get_logger(), "Step 4.5: Spawning Obstacle...");
          addObstacle();
          step_index_++;
          break;
        case 6: {
          RCLCPP_INFO(this->get_logger(), "Step 5: Moving to Pre-Place Pose...");
          geometry_msgs::msg::Pose pose;
          pose.orientation.x = 1.0; pose.orientation.w = 0.0;
          pose.position.x = 0.5; pose.position.y = -0.3; pose.position.z = 0.3;
          if (planAndExecute(pose)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        }
        case 7: {
          RCLCPP_INFO(this->get_logger(), "Step 6: Moving to Place Pose...");
          geometry_msgs::msg::Pose pose;
          pose.orientation.x = 1.0; pose.orientation.w = 0.0;
          pose.position.x = 0.5; pose.position.y = -0.3; pose.position.z = 0.111;
          if (planAndExecuteCartesian(pose)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        }
        case 8:
          RCLCPP_INFO(this->get_logger(), "Step 7: Detaching object...");
          move_group_->detachObject("target_box");
          std::this_thread::sleep_for(std::chrono::seconds(1));
          step_index_++;
          break;
        case 9: {
          RCLCPP_INFO(this->get_logger(), "Step 8: Retreating...");
          geometry_msgs::msg::Pose pose;
          pose.orientation.x = 1.0; pose.orientation.w = 0.0;
          pose.position.x = 0.5; pose.position.y = -0.3; pose.position.z = 0.3;
          if (planAndExecuteCartesian(pose)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        }
        case 10:
          RCLCPP_INFO(this->get_logger(), "Step 9: Returning to Ready Pose...");
          if (planAndExecuteJoints(ready_joints)) step_index_++;
          else current_state_ = State::STOPPED;
          break;
        default:
          RCLCPP_INFO(this->get_logger(), "Sequence Complete!");
          current_state_ = State::IDLE;
          break;
      }
    }
  }

  std::atomic<State> current_state_;
  int step_index_;
  std::thread execution_thread_;

  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;
  std::string planning_frame_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr play_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr restart_srv_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<PickPlaceDemoInteractive>(node_options);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner = std::thread([&executor]() { executor.spin(); });

  node->initializeMoveGroup();

  spinner.join();
  rclcpp::shutdown();
  return 0;
}

#ifndef WHOLE_BODY_POSTURE_OPTIMIZATION_ARM_OPTIMIZATION_H
#define WHOLE_BODY_POSTURE_OPTIMIZATION_ARM_OPTIMIZATION_H

#include <limits>

#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>

#include <nlopt.hpp>

#include <ceres_nlopt_wrapper/ceres_nlopt_wrapper.h>
#include <ceres_nlopt_wrapper/nlopt_parameter_server.h>
#include <moveit/collision_detection/collision_matrix.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <sdf_contact_estimation/sdf/sdf_model.h>
#include <whole_body_posture_optimization/arm/stability_cost.h>

namespace whole_body_posture_optimization
{

struct ArmOptimizationResult {
  std::vector<double> joint_angles;
  Eigen::Vector3d center_of_mass = Eigen::Vector3d::Zero(); // In the base frame
  double stability = std::numeric_limits<double>::quiet_NaN();
  int iterations = 0;
  double optimization_time = 0.0;
  double final_cost = std::numeric_limits<double>::quiet_NaN();
};

class ArmOptimization
{
public:
  ArmOptimization( const rclcpp::Node::SharedPtr &node,
                   const std::shared_ptr<RobotModel> &robot_model,
                   const sdf_contact_estimation::SdfModelPtr &sdf_model );
  ArmOptimizationResult optimize( const std::vector<double> &initial_angles,
                                  const std::vector<Eigen::Vector3d> &contact_hull_points,
                                  const Eigen::Isometry3d &robot_pose,
                                  const std::vector<double> &previous_joint_angles );
  bool getEnabled() const;
  void setEnabled( bool enabled );

private:
  bool loadParameters( rclcpp::Node &node );
  void loadAdditionalACMEntries( rclcpp::Node &node );
  double getJointPadding( std::string joint_name, CollisionType collision_type );
  double getDefaultJointPadding( CollisionType collision_type );
  bool loadLimits();
  std::vector<double> jointVectorToParamVector( const std::vector<double> &joint_vec );

  rclcpp::Node::SharedPtr node_;
  std::string param_prefix_;

  std::shared_ptr<ceres_nlopt_wrapper::NloptParameterServer> opt_server_;
  std::shared_ptr<ceres_nlopt_wrapper::NloptParameterServer> local_opt_server_;

  std::shared_ptr<RobotModel> robot_model_;
  std::vector<std::size_t> param_idx_to_jnt_idx_;
  sdf_contact_estimation::SdfModelPtr sdf_model_;

  std::vector<std::string> free_joints_;
  std::vector<double> lower_bounds_;
  std::vector<double> upper_bounds_;

  bool enabled_;
  std::string algorithm_;
  StabilityCostParameters stability_cost_params_;

  std::shared_ptr<voxblox::TsdfMap> partial_robot_tsdf_;
  std::vector<std::string> semi_static_link_names_;
  std::vector<std::string> static_link_names_;

  std::vector<std::string> collision_link_names_;
  std::vector<std::string> self_collision_tsdf_link_names_;

  std::vector<std::string> self_collision_tsdf_allowed_links_;
  double environment_collision_default_padding_;
  std::map<std::string, double> environment_collision_padding_map_;
  double self_collision_default_padding_;
  std::map<std::string, double> self_collision_padding_map_;
  double self_collision_tsdf_default_padding_;
  std::map<std::string, double> self_collision_tsdf_padding_map_;

  double self_collision_tsdf_truncation_distance_;
  double self_collision_tsdf_voxel_size_;
  collision_detection::AllowedCollisionMatrix acm_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr robot_tsdf_pub_;
};

} // namespace whole_body_posture_optimization

#endif

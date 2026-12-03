#ifndef WHOLE_BODY_POSTURE_OPTIMIZATION_OPTIMIZATION_PARAMETERS_BASE_H
#define WHOLE_BODY_POSTURE_OPTIMIZATION_OPTIMIZATION_PARAMETERS_BASE_H

#include <rclcpp/rclcpp.hpp>

#include <map>
#include <string>

namespace whole_body_posture_optimization
{

/// Parameter set declared under the (sub-)node's prefix and updated at runtime through the ROS 2 parameters
class OptimizationParametersBase
{
public:
  OptimizationParametersBase();
  virtual ~OptimizationParametersBase() = default;
  bool loadParametersFromNamespace( const rclcpp::Node::SharedPtr &node );
  std::string toString() const;

  bool verbose;

protected:
  virtual bool loadParametersFromNamespaceImpl( const rclcpp::Node::SharedPtr &node ) = 0;
  void registerParameter( const rclcpp::Node::SharedPtr &node, const std::string &name,
                          double &value, double default_value, const std::string &description,
                          double min, double max );

private:
  bool loadBaseParametersFromNamespace( const rclcpp::Node::SharedPtr &node );
  rcl_interfaces::msg::SetParametersResult
  parametersCallback( const std::vector<rclcpp::Parameter> &parameters );

  std::string prefix_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_handle_;
  std::map<std::string, double *> config_;
  bool *verbose_ptr_ = nullptr;
  std::string verbose_param_name_;
};

} // namespace whole_body_posture_optimization

#endif // WHOLE_BODY_POSTURE_OPTIMIZATION_OPTIMIZATION_PARAMETERS_BASE_H

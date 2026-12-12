// 파라미터로 받은 속도로 가상의 로봇 자세를 적분해 1 Hz로 발행하는 노드
#include <chrono>
#include <memory>
#include <string>

#include "hello_cpp/unicycle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class UnicycleNode : public rclcpp::Node
{
public:
  UnicycleNode()
  : Node("unicycle")
  {
    v_ = declare_parameter("v", 0.2);
    w_ = declare_parameter("w", 0.1);
    pub_ = create_publisher<std_msgs::msg::String>("pose_text", 10);
    timer_ = create_wall_timer(100ms, [this]() {on_timer();});
  }

private:
  void on_timer()
  {
    pose_ = hello_cpp::integrate(pose_, v_, w_, 0.1);
    if (++ticks_ % 10 != 0) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = "x=" + std::to_string(pose_.x) + " y=" + std::to_string(pose_.y) +
      " theta=" + std::to_string(pose_.theta);
    RCLCPP_INFO(get_logger(), "%s", msg.data.c_str());
    pub_->publish(msg);
  }

  double v_;
  double w_;
  int ticks_{0};
  hello_cpp::Pose2D pose_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UnicycleNode>());
  rclcpp::shutdown();
  return 0;
}

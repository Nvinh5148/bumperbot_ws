#include <math.h>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"


enum State
{
    FREE = 0, 
    WARNING = 1, 
    DANGER = 2
};

// Lớp SafetyStop kế thừa từ rclcpp::Node
class SafetyStop : public rclcpp::Node
{
public:
    // Constructor: khởi tạo node
    SafetyStop() : Node("safety_stop_node"), state_{State::FREE}
    {
        // Khai báo tham số ROS2 (có thể chỉnh bằng file YAML hoặc CLI)
        declare_parameter<double>("danger_distance", 0.2);// khoảng cách nguy hiểm (m)
        declare_parameter<std::string>("scan_topic", "scan");// topic đầu vào (LaserScan)
        declare_parameter<std::string>("safety_stop_topic", "safety_stop");// topic đầu ra (Bool)
        // Lấy giá trị thực tế từ tham số
        danger_distance_ = get_parameter("danger_distance").as_double();
        std::string scan_topic = get_parameter("scan_topic").as_string();
        std::string safety_stop_topic = get_parameter("safety_stop_topic").as_string();
        // Tạo subscriber để nhận dữ liệu LaserScan
        laser_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic, 10 ,
            std::bind(&SafetyStop::laserCallback, this, std::placeholders::_1));// khi có dữ liệu thì gọi hàm laserCallback
        safety_stop_pub_ = create_publisher<std_msgs::msg::Bool>(safety_stop_topic, 10); // Tạo publisher để phát ra tín hiệu dừng robot (Bool)
    }

private:
    // Biến thành viên
    double danger_distance_;// khoảng cách nguy hiểm (m)
    State state_;// trạng thái hiện tại của robot
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;// subscriber cho Lidar
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr safety_stop_pub_ ; // publisher cho safety_stop
    // Callback xử lý dữ liệu LaserScan
    void laserCallback(const sensor_msgs::msg::LaserScan & msg)
    {
        state_ = State::FREE;// Mặc định trạng thái là an toàn
        // Duyệt qua tất cả các giá trị khoảng cách trong msg.ranges
        for(const auto & range : msg.ranges){
            // Nếu có vật cản không phải vô cực và nằm trong khoảng cách nguy hiểm
            if(!std::isinf(range)&& range <= danger_distance_){
                state_ = State::DANGER;// chuyển sang trạng thái nguy hiểm
                break; // thoát vòng lặp ngay
            }
        }

        // Tạo message Bool để gửi ra
        std_msgs::msg::Bool is_safety_stop;
        if(state_ == State::DANGER){
            is_safety_stop.data = true;// Nếu nguy hiểm → phát tín hiệu dừng (true)
        }else if(state_ == State::FREE){
            is_safety_stop.data = false;// Nếu an toàn → không cần dừng (false)
        }

        safety_stop_pub_->publish(is_safety_stop);// Xuất message ra topic safety_stop
    }

};


int main(int argc, char *argv[]){
    rclcpp::init(argc, argv);// Khởi tạo ROS2
    auto node = std::make_shared<SafetyStop>();// Tạo node SafetyStop
    rclcpp::spin(node);// Giữ node chạy (lắng nghe & xử lý callback)
    rclcpp::shutdown();// Tắt ROS2 khi node kết thúc
    return(0);
}
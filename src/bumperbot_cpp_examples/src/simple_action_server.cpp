#include <thread>// thu vien chuan c++ de tao va quan li thread
#include "rclcpp_components/register_node_macro.hpp"// macro dung de dang ki Node C++ voi ROS2 component
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"// thu vien tao action
#include "bumperbot_msgs/action/fibonacci.hpp"// thu vien tu dinh nghia


using namespace std::placeholders;//dung de viet bind callback cho action server


namespace bumperbot_cpp_examples
{
class SimpleActionServer : public rclcpp::Node// dinh nghia Node C++ trien khai Action Server
{
public:// constructor cua Node , co the nhan Node Options
    explicit SimpleActionServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("simple_action_server", options)// khoi tao node base voi ten " simple_action_server"
    {   // tao action server voi interface Fibonacci, dang ki 3 callback
        action_server_ = rclcpp_action::create_server<bumperbot_msgs::action::Fibonacci>(this, "fibonacci",
            std::bind(&SimpleActionServer::goalCallback, this, _1,_2), // callback nhan goal
            std::bind(&SimpleActionServer::cancelCallback, this, _1),// callback nhan cancel
            std::bind(&SimpleActionServer::acceptedCallback, this, _1)// callback nhan duoc goal khi chap nhan
        );  
        RCLCPP_INFO(get_logger(), "Starting the Action Server");// thong bao Node da duoc khoi tao
    }
private:
    // con tro shared pointer toi Action serVer
    rclcpp_action::Server<bumperbot_msgs::action::Fibonacci>::SharedPtr action_server_;
    // callback khi co goal moi
    rclcpp_action::GoalResponse goalCallback(const rclcpp_action::GoalUUID & uuid, 
        std::shared_ptr<const bumperbot_msgs::action::Fibonacci::Goal> goal)// goal message
    {
        RCLCPP_INFO(get_logger(),"Received goal request with order %d", goal->order);
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;// chap nhan va thuc thi goal

    }
    // callback khi goal duoc chap nhan, khoi chay thread de thuc hien goal
    void acceptedCallback(const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>> goal_handle)
    {   // khoi chay ham execute() tren ham thread rieng, tranh block main thread
        std::thread{std::bind(&SimpleActionServer::execute, this, _1), goal_handle}.detach();
    }
    // thuc thi goal(tinh toan Fibonaci)
    void execute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>> goal_handle)
    {
        RCLCPP_INFO(get_logger(), "Executing goal");// Log thong bao bat dau tinh toan
        rclcpp::Rate loop_rate(1);// toc do vong lap 1 Hz ( moi buoc delay 1s)
        const auto goal = goal_handle->get_goal();// lay thong tin goal
        auto feedback = std::make_shared<bumperbot_msgs::action::Fibonacci::Feedback>();// tao feedback message
        auto & sequence = feedback->partial_sequence;// tham chieu den partial_sequence de de thao tac
        sequence.push_back(0);// so dau tien cua Fibonacci
        sequence.push_back(1);// the so thu 2
        auto result = std::make_shared<bumperbot_msgs::action::Fibonacci::Result>();// tao result 
        // vong lap tinh toan sequence theo order cua goal
        for(int i = 0 ; (i< goal->order) && rclcpp::ok(); i++ ){
            if(goal_handle->is_canceling()){// kiem tra co request cancel khong
                result->sequence = sequence;// goi sequence hien tai
                goal_handle->canceled(result);//// bao goal bi cancel
                RCLCPP_INFO(get_logger(), "Goal Canceled");
                return;// thoat execute
            }
            // tinh phan tu Fibonacci tiep theo
            sequence.push_back(sequence[i] + sequence[i-1]);
            goal_handle->publish_feedback(feedback);// goi feedback cho client
            RCLCPP_INFO(get_logger(), "Publishing feedback");
            loop_rate.sleep(); // delay 1 s
        
        }
        if(rclcpp::ok()){
            result->sequence = sequence; // gan ket qua cuoi cung
            goal_handle->succeed(result);
            RCLCPP_INFO(get_logger(), "Goal succeeded");
        }
    }
    // call back khi client gui yeu cau cancel
    rclcpp_action::CancelResponse cancelCallback(const std::shared_ptr<rclcpp_action::ServerGoalHandle<bumperbot_msgs::action::Fibonacci>>)
    {
        RCLCPP_INFO(get_logger(), "Received request to cancel goal");
        return rclcpp_action::CancelResponse::ACCEPT;// chap nhan cancel
    }

};
}
// Macro dang ki Node voi ROS2 de launch hoac dynamicaly
RCLCPP_COMPONENTS_REGISTER_NODE(bumperbot_cpp_examples::SimpleActionServer)
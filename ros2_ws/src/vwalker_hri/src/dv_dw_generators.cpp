#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include <cmath>

#define DVmax 400
#define DDmax 390
#define LambdaDv 0.3
#define Diw 30
#define Gdw 29
#define Pdw 0.2

class ParamGenerator : public rclcpp::Node {

    public:
        ParamGenerator() : Node("param_generator") {

            dv_Pub = this->create_publisher<std_msgs::msg::Float32>(
            "admittance_modulator/dv_admittance", 100);

            dw_Pub = this->create_publisher<std_msgs::msg::Float32>(
            "admittance_modulator/dw_admittance", 100);

            sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
            "orientation_correction", 10, std::bind(&ParamGenerator::orientation_callback, this, std::placeholders::_1));

            force_filter_subscriber = this->create_subscription<geometry_msgs::msg::WrenchStamped>("force/decomposed", 10, std::bind(&ParamGenerator::force_filter_callback, this, std::placeholders::_1));
            
            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(500), std::bind(&ParamGenerator::timer_callback, this));
        }

    private:
        
        void orientation_callback(const geometry_msgs::msg::Vector3::SharedPtr msg) {
            this->theta_erro = msg->z;
            this->has_obstacle = msg->x;
        }
        
        void force_filter_callback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
            torque = msg->wrench.torque.z;
        }
        
        void timer_callback() {
            RCLCPP_INFO(this->get_logger(), "Recebi theta erro: %f", theta_erro);
            RCLCPP_INFO(this->get_logger(), "Recebi torque: %f", torque);

            if(this->has_obstacle == 1.0){
                this->dv = DVmax - (DDmax * exp(-pow(theta_erro / LambdaDv, 2)));
                this->dw = Diw + (Gdw * tanh((1/Pdw) * torque * theta_erro));
            } else if(this->has_obstacle == 0.0){
                this->dv = 20;
                this->dw = 10;
            }
            
            RCLCPP_INFO(this->get_logger(), "dv: %f", this->dv);

            auto message_dv = std_msgs::msg::Float32();
            message_dv.data = this->dv;
            dv_Pub->publish(message_dv);

            auto message_dw = std_msgs::msg::Float32();
            message_dw.data = this->dw;
            dw_Pub->publish(message_dw);       


        }

        double theta_erro;
        double has_obstacle;
        double dv;
        double dw;
        double torque;
        
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr dv_Pub;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr dw_Pub;
        rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_;
        rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr force_filter_subscriber;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ParamGenerator>());
    rclcpp::shutdown();
    return 0;
}